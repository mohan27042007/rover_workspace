"""Travel autonomy for the CAT arena: start zone -> excavation zone -> construction zone.

Real rover (brain Pi; the camera Pi runs the D435i and depth_obstacles as usual):
    ros2 launch rover_autonomy travel.launch.py start_pose:=1.0,4.0,0.0
    ros2 launch rover_autonomy travel.launch.py autostart:=false    # then give the
        start pose with RViz "2D Pose Estimate" and, hands off, call
        ros2 service call /travel_mission/start std_srvs/srv/Trigger

Simulation: ros2 launch rover_sim sim.launch.py autonomy:=true   (includes this file)

What runs:
    bringup        esp32_bridge (wheel odometry, NO odom TF), lidar, robot_state_publisher
    gyro_bias      D435i gyro with its bias measured (while still) and removed
    tip_guard      D435i accel + gyro: rover tipping onto a rock / into a crater, or
                   turning its wheels without turning -> stop event + hazard mark
    ekf            odom -> base_link from wheel speed + that gyro (config/ekf.yaml)
    arena_frame    map -> odom from the start pose, arena outline on /map
    arena_filter   sensors -> *_arena topics with everything at/outside the edge removed
    Nav2           config/nav2_travel.yaml + config/travel_bt.xml
    travel_mission the mission (config/arena.yaml)
No SLAM and nothing from the walls: localisation = start pose + odometry.
"""
import os
import tempfile

import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context).strip()

    pkg = get_package_share_directory('rover_autonomy')
    cfg = lambda name: os.path.join(pkg, 'config', name)
    sim = arg('use_sim_time').lower() == 'true'
    sim_time = {'use_sim_time': sim}

    with open(cfg('nav2_travel.yaml')) as f:
        nav = f.read().replace('USE_SIM_TIME', 'true' if sim else 'false')
    nav = nav.replace('TRAVEL_BT_XML', cfg('travel_bt.xml'))
    nav_params = os.path.join(tempfile.gettempdir(), 'rover_nav2_travel.yaml')
    with open(nav_params, 'w') as f:
        f.write(nav)

    frame_params = [cfg('arena.yaml'), sim_time]
    if arg('start_pose'):
        start = [float(v) for v in arg('start_pose').split(',')]
        if len(start) != 3:
            raise RuntimeError('start_pose:= needs x,y,heading (metres, metres, radians)')
        frame_params.append({'start_pose': start})

    actions = []
    if arg('bringup').lower() == 'true':
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(pkg, 'launch', 'bringup.launch.py')),
            launch_arguments={'esp_port': arg('esp_port'), 'lidar_port': arg('lidar_port'),
                              'odom_tf': 'false'}.items()))
    # On the real rover gyro_bias runs on the camera Pi, next to the IMU (rover_camera
    # camera.launch.py): the brain is short of CPU. Here only in the sim, or if asked.
    gb = arg('gyro_bias').lower()
    if gb == 'true' or (gb == '' and arg('bringup').lower() != 'true'):
        actions.append(Node(package='rover_autonomy', executable='gyro_bias', name='gyro_bias',
                            output='screen', parameters=[sim_time]))
    actions += [
        Node(package='rover_autonomy', executable='tip_guard', name='tip_guard',
             output='screen', parameters=[sim_time]),
        # camera_speed:=false: the EKF ignores the camera ground speed (wheels + gyro
        # only). For shiny indoor floors: on the lab's white tiles it read 63 % of the
        # real speed (light reflections, faint texture), 2027-01-02. Keep it on on sand.
        Node(package='robot_localization', executable='ekf_node', name='ekf_filter_node',
             output='log', parameters=[cfg('ekf.yaml'), sim_time] + (
                 [] if arg('camera_speed').lower() == 'true'
                 else [{'twist0': '/camera/ground_flow_ignored'}])),
        Node(package='rover_autonomy', executable='arena_frame', name='arena_frame',
             output='screen', parameters=frame_params),
        Node(package='rover_autonomy', executable='arena_filter', name='arena_filter',
             output='screen', parameters=[cfg('arena.yaml'), sim_time]),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(pkg, 'launch', 'nav2.launch.py')),
            launch_arguments={'params_file': nav_params,
                              'use_sim_time': 'true' if sim else 'false'}.items()),
    ]
    if arg('mission').lower() == 'true':
        actions.append(Node(
            package='rover_autonomy', executable='travel_mission', name='travel_mission',
            output='screen',
            parameters=[cfg('arena.yaml'), sim_time,
                        {'autostart': arg('autostart').lower() == 'true',
                         'operator_dig': arg('operator_dig').lower() == 'true',
                         # the planner's (global costmap) padding, so free_start checks
                         # the start as the planner does
                         'footprint_padding': float(yaml.safe_load(nav)['global_costmap']['global_costmap']
                                                    ['ros__parameters']['footprint_padding'])}]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('start_pose', default_value='',
                              description="x,y,heading in the arena frame; '' = wait for "
                                          "RViz 2D Pose Estimate (/initialpose)"),
        DeclareLaunchArgument('autostart', default_value='true',
                              description='false = wait for /travel_mission/start'),
        DeclareLaunchArgument('camera_speed', default_value='true',
                              description='false = the EKF ignores the camera ground speed '
                                          '(shiny indoor floors; keep true on sand)'),
        DeclareLaunchArgument('operator_dig', default_value='false',
                              description='true = at the excavation zone wait for the operator to dig '
                                          'by hand (Rover Control) and press CONTINUE (travel.sh: true)'),
        DeclareLaunchArgument('mission', default_value='true',
                              description='false = everything but the mission (click goals in RViz)'),
        DeclareLaunchArgument('bringup', default_value='true',
                              description='start esp32_bridge + lidar (false in the simulation)'),
        DeclareLaunchArgument('gyro_bias', default_value='',
                              description="'' = only when bringup:=false (the camera Pi runs it "
                                          "on the real rover); true/false to force"),
        DeclareLaunchArgument('esp_port', default_value='/dev/esp32'),
        DeclareLaunchArgument('lidar_port', default_value='/dev/lidar'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        OpaqueFunction(function=setup),
    ])
