"""The CAT arena simulation: one command, same topics as the real rover.

    ros2 launch rover_sim sim.launch.py                      # new random field + random start
    ros2 launch rover_sim sim.launch.py seed:=42             # repeat a field exactly
    ros2 launch rover_sim sim.launch.py layout:=pdf          # the field drawn in the PDF
    ros2 launch rover_sim sim.launch.py start:=1.0,4.0,0.0   # start at x, y (m), heading (rad)
    ros2 launch rover_sim sim.launch.py gui:=false rviz:=false   # headless (tests)
    ros2 launch rover_sim sim.launch.py autonomy:=true       # TRAVEL AUTONOMY + judge

Drive it by hand (another terminal):
    ros2 run teleop_twist_keyboard teleop_twist_keyboard

What runs:
    Gazebo (arena + rover)  ->  ros_gz_bridge  ->  the real topic names
    robot_state_publisher   the real rover URDF (base_link -> laser, wheels)
    camera TF               base_link -> camera_link -> optical frames (from depth_obstacles.yaml)
    depth_obstacles         the real node: depth -> /camera/{points_lite,obstacles,drops}
    map -> odom             fixed at the start pose = "localisation locked in" (known_start:=true)
    arena_markers, RViz
"""
import math
import os
import time

import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess, IncludeLaunchDescription,
                            LogInfo, OpaqueFunction, RegisterEventHandler)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from rover_sim import arena_spec as A
from rover_sim import make_world, rover_sdf


def setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context).strip()

    layout = arg('layout').lower()
    seed = int(arg('seed'))
    if seed < 0:
        seed = int(time.time()) % 100000
    gui = arg('gui').lower() == 'true'
    out = os.path.expanduser(arg('out_dir'))

    if layout == 'pdf':
        rocks, craters = A.PDF_ROCKS, A.PDF_CRATERS
    elif layout == 'random':
        rocks, craters = A.random_layout(seed)
    else:
        raise RuntimeError(f"layout:= must be 'random' or 'pdf', not {layout!r}")
    if arg('start').lower() == 'random':
        start = A.random_start(seed)
    else:
        start = tuple(float(v) for v in arg('start').split(','))
        if len(start) != 3:
            raise RuntimeError('start:= needs x,y,yaw (metres, metres, radians)')

    urdf = os.path.join(get_package_share_directory('rover_autonomy'), 'urdf', 'rover.urdf.xacro')
    cam_yaml = os.path.join(get_package_share_directory('rover_camera'), 'config', 'depth_obstacles.yaml')
    pkg = get_package_share_directory('rover_sim')
    props = rover_sdf.xacro_properties(urdf)
    cam = rover_sdf.camera_mount(cam_yaml)
    world = make_world.build(out, rocks, craters, rover_sdf.model(props, cam, start), seed, layout, start)

    sx, sy, syaw = start
    summary = (f'CAT arena sim: layout={layout} seed={seed}  {len(rocks)} rocks, {len(craters)} craters; '
               f'rover starts at x={sx:.2f} y={sy:.2f} heading {math.degrees(syaw):.0f} deg. '
               f'World and layout.yaml in {out}')
    sim_time = {'use_sim_time': True}

    gz_cmd = ['gz', 'sim', '-r', '-v', '2', world]
    if not gui:
        gz_cmd[2:2] = ['-s', '--headless-rendering']
    gz = ExecuteProcess(cmd=gz_cmd, output='screen', name='gazebo')

    pitch = math.radians(cam['cam_pitch_deg'])

    def tf(name, parent, child, x=0.0, y=0.0, z=0.0, roll=0.0, p=0.0, yaw=0.0):
        return Node(package='tf2_ros', executable='static_transform_publisher', name=name, output='log',
                    parameters=[sim_time],
                    arguments=['--x', str(x), '--y', str(y), '--z', str(z), '--roll', str(roll),
                               '--pitch', str(p), '--yaw', str(yaw),
                               '--frame-id', parent, '--child-frame-id', child])
    optical = dict(roll=-math.pi / 2, yaw=-math.pi / 2)

    bridge_cfg = os.path.join(pkg, 'config', 'bridge.yaml')
    clock_hz = arg('clock_hz')
    if clock_hz:
        # Gazebo's clock to /clock_gz, thinned to /clock by clock_relay (see there)
        with open(bridge_cfg) as f:
            entries = yaml.safe_load(f)
        for e in entries:
            if e['ros_topic_name'] == '/clock':
                e['ros_topic_name'] = '/clock_gz'
        bridge_cfg = os.path.join(out, 'bridge.yaml')
        with open(bridge_cfg, 'w') as f:
            yaml.safe_dump(entries, f)

    actions = [
        LogInfo(msg=summary),
        gz,
        RegisterEventHandler(OnProcessExit(target_action=gz, on_exit=[EmitEvent(event=Shutdown())])),
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='gz_bridge', output='log',
             parameters=[{'config_file': bridge_cfg, **sim_time}]),
        Node(package='robot_state_publisher', executable='robot_state_publisher', output='log',
             parameters=[{'robot_description': ParameterValue(Command(['xacro ', urdf]), value_type=str),
                          **sim_time}]),
        # same transform as camera_mount_tf on the camera Pi, plus the driver's optical frames
        tf('camera_mount_tf', 'base_link', 'camera_link', cam['cam_x'], cam['cam_y'], cam['cam_z'], p=pitch),
        tf('camera_depth_optical_tf', 'camera_link', 'camera_depth_optical_frame', **optical),
        tf('camera_color_optical_tf', 'camera_link', 'camera_color_optical_frame', **optical),
        tf('camera_gyro_optical_tf', 'camera_link', 'camera_gyro_optical_frame', **optical),
        Node(package='rover_camera', executable='depth_obstacles', name='depth_obstacles',
             namespace='camera', output='screen',
             parameters=[cam_yaml, sim_time] + ([{'drop_z': float(arg('drop_z'))}] if arg('drop_z') else [])),
        # ground speed from the colour camera (runs on the camera Pi on the real rover)
        Node(package='rover_camera', executable='ground_flow', name='ground_flow',
             namespace='camera', output='screen', parameters=[sim_time]),
        Node(package='rover_sim', executable='arena_markers', output='log',
             parameters=[{'layout_file': os.path.join(out, 'layout.yaml') if arg('show_truth') == 'true' else '',
                          **sim_time}]),
    ]
    if arg('autonomy').lower() == 'true':
        # The real travel stack, unchanged: EKF (odom -> base_link), arena frame locked in at
        # the start pose (on the real rover you give this pose after the RC lock-in), arena
        # filter, Nav2, mission. Plus a judge that scores the run against the true layout.
        # start_error:=dx,dy,dheading_deg gives the stack a wrong start pose on purpose: the
        # rover then believes it is somewhere it is not, as after drift (tests tip_guard)
        ex, ey, eyaw = ([float(v) for v in arg('start_error').split(',')]
                        if arg('start_error') else (0.0, 0.0, 0.0))
        given = f'{sx + ex},{sy + ey},{syaw + math.radians(eyaw)}'
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('rover_autonomy'), 'launch', 'travel.launch.py')),
            launch_arguments={'use_sim_time': 'true', 'bringup': 'false',
                              'start_pose': given,
                              'mission': arg('mission'), 'autostart': 'true',
                              'operator_dig': arg('operator_dig')}.items()))
        actions.append(Node(package='rover_sim', executable='mission_judge', output='screen',
                            parameters=[{'layout_file': os.path.join(out, 'layout.yaml'), **sim_time}]))
    else:
        # plain driving: wheel odometry is odom -> base_link
        actions.append(Node(package='ros_gz_bridge', executable='parameter_bridge',
                            name='gz_bridge_wheel_tf', output='log',
                            parameters=[{'config_file': os.path.join(pkg, 'config', 'bridge_wheel_tf.yaml'),
                                         **sim_time}]))
        if arg('known_start').lower() == 'true':
            actions.append(tf('map_to_odom_start', 'map', 'odom', sx, sy, 0.0, yaw=syaw))
    if arg('rviz').lower() == 'true':
        actions.append(Node(package='rviz2', executable='rviz2', output='log',
                            arguments=['-d', os.path.join(pkg, 'rviz', 'sim.rviz')], parameters=[sim_time]))
    if clock_hz:
        actions.append(Node(package='rover_sim', executable='clock_relay', output='log',
                            parameters=[{'rate': float(clock_hz)}]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('layout', default_value='random', description="'random' or 'pdf'"),
        DeclareLaunchArgument('seed', default_value='-1', description='-1 = new field each launch'),
        DeclareLaunchArgument('start', default_value='random',
                              description="'random' (inside the starting zone) or x,y,yaw"),
        DeclareLaunchArgument('gui', default_value='true', description='Gazebo window'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('autonomy', default_value='false',
                              description='true = run the travel autonomy (rover_autonomy travel.launch.py) + judge'),
        DeclareLaunchArgument('mission', default_value='true',
                              description="with autonomy:=true: false = no mission, click goals in RViz"),
        DeclareLaunchArgument('operator_dig', default_value='false',
                              description='true = the mission waits at the excavation zone for '
                                          '/travel_mission/continue (as on the real rover)'),
        DeclareLaunchArgument('known_start', default_value='true',
                              description='publish map->odom at the true start pose'),
        DeclareLaunchArgument('drop_z', default_value='',
                              description='override the camera crater threshold (m, e.g. -0.06); '
                                          'empty = rover_camera/config/depth_obstacles.yaml'),
        DeclareLaunchArgument('start_error', default_value='',
                              description='with autonomy:=true: dx,dy,dheading_deg added to the '
                                          'start pose the stack is given (a deliberate position '
                                          'error, e.g. 0.5,0,0); empty = exact'),
        DeclareLaunchArgument('show_truth', default_value='true',
                              description='draw the true rocks/craters in RViz (checking only)'),
        DeclareLaunchArgument('clock_hz', default_value='',
                              description='publish the sim clock at this rate (e.g. 100) instead '
                                          'of every physics step (~500 Hz): lighter, closer to the '
                                          "real rover's load; empty = every step"),
        DeclareLaunchArgument('out_dir', default_value='~/.ros/rover_sim/run'),
        OpaqueFunction(function=setup),
    ])
