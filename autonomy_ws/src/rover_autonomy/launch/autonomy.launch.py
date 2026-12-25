"""
ONE command for full autonomy on the Raspberry Pi.

Live mapping + autonomous exploration (the rover maps the place by itself):
  ros2 launch rover_autonomy autonomy.launch.py explore:=true \
      esp_port:=/dev/serial/by-id/<esp32> lidar_port:=/dev/serial/by-id/<rplidar>

Live mapping, you click goals in RViz ("2D Goal Pose"):
  ros2 launch rover_autonomy autonomy.launch.py explore:=false ...

Navigate in an already-saved map:
  ros2 launch rover_autonomy autonomy.launch.py mode:=localization map:=~/maps/explored_map ...
"""
import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            OpaqueFunction, TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _write_tmp(text, name):
    path = os.path.join(tempfile.gettempdir(), f'rover_{name}')
    with open(path, 'w') as f:
        f.write(text)
    return path


def launch_setup(context, *args, **kwargs):
    pkg = get_package_share_directory('rover_autonomy')
    slam_pkg = get_package_share_directory('slam_toolbox')

    mode = LaunchConfiguration('mode').perform(context).strip().lower()
    explore = LaunchConfiguration('explore').perform(context).strip().lower() == 'true'
    map_arg = LaunchConfiguration('map').perform(context).strip()
    distro = os.environ.get('ROS_DISTRO', 'jazzy')

    # --- Nav2 params: file uses Jazzy names; Humble needs '/' in two plugin names ---
    with open(os.path.join(pkg, 'config', 'nav2_params.yaml')) as f:
        nav_txt = f.read()
    if distro == 'humble':
        nav_txt = (nav_txt
                   .replace('nav2_navfn_planner::NavfnPlanner', 'nav2_navfn_planner/NavfnPlanner')
                   .replace('nav2_behaviors::', 'nav2_behaviors/'))
    nav_params = _write_tmp(nav_txt, 'nav2_params.yaml')

    # --- slam_toolbox params ---------------------------------------------------
    if mode == 'localization':
        if not map_arg:
            raise RuntimeError("mode:=localization needs map:=/path/to/map (no extension)")
        map_path = os.path.expanduser(map_arg)
        for ext in ('.posegraph', '.data'):
            if not os.path.exists(map_path + ext):
                raise RuntimeError(f"Missing {map_path + ext}. Save it with serialize_map first.")
        with open(os.path.join(pkg, 'config', 'slam_localization.yaml')) as f:
            slam_txt = f.read().replace('MAP_FILE_PLACEHOLDER', map_path)
        slam_launch = 'localization_launch.py'
        explore = False
    else:
        with open(os.path.join(pkg, 'config', 'slam_mapping.yaml')) as f:
            slam_txt = f.read()
        slam_launch = 'online_async_launch.py'
    slam_params = _write_tmp(slam_txt, 'slam_params.yaml')

    actions = [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(pkg, 'launch', 'bringup.launch.py')),
            launch_arguments={
                'esp_port': LaunchConfiguration('esp_port'),
                'lidar_port': LaunchConfiguration('lidar_port'),
                'lidar_baud': LaunchConfiguration('lidar_baud'),
                'odom_source': LaunchConfiguration('odom_source'),
            }.items(),
        ),
        # give lidar + odometry time to start before SLAM
        TimerAction(period=4.0, actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(slam_pkg, 'launch', slam_launch)),
                launch_arguments={'slam_params_file': slam_params,
                                  'use_sim_time': 'false'}.items(),
            ),
        ]),
        # Nav2 after SLAM has published the first map->odom transform
        TimerAction(period=10.0, actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(pkg, 'launch', 'nav2.launch.py')),
                launch_arguments={'params_file': nav_params}.items(),
            ),
        ]),
    ]

    if explore:
        actions.append(TimerAction(period=25.0, actions=[
            Node(package='rover_autonomy', executable='frontier_explorer',
                 name='frontier_explorer', output='screen',
                 parameters=[os.path.join(pkg, 'config', 'robot.yaml')]),
        ]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='mapping', description='mapping | localization'),
        DeclareLaunchArgument('explore', default_value='false',
                              description='true = rover explores and maps on its own'),
        DeclareLaunchArgument('map', default_value='',
                              description='saved map path WITHOUT extension (localization mode)'),
        DeclareLaunchArgument('odom_source', default_value='encoders', description='laser | encoders'),
        DeclareLaunchArgument('esp_port', default_value='/dev/ttyUSB0'),
        DeclareLaunchArgument('lidar_port', default_value='/dev/ttyUSB1'),
        DeclareLaunchArgument('lidar_baud', default_value='115200'),
        OpaqueFunction(function=launch_setup),
    ])
