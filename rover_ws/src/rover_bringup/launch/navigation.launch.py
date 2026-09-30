import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    # Directories
    nav2_bringup_dir = get_package_share_directory('nav2_bringup')
    
    # Files
    # WE USE THE 'PERFECT' MAP YOU SAVED
    map_file = os.path.expanduser('~/rover_ws/maps/perfect_moon_map_2.yaml')
    params_file = os.path.expanduser('~/rover_ws/config/nav2_params.yaml')

    # 4. Create Configurations
    # CRITICAL FIX: Set default_value='true' here!
    use_sim_time = LaunchConfiguration('use_sim_time')
    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation (Gazebo) clock if true')

    map_yaml_cmd = DeclareLaunchArgument(
        'map',
        default_value=map_file,
        description='Full path to map yaml file to load')

    params_file_cmd = DeclareLaunchArgument(
        'params_file',
        default_value=params_file,
        description='Full path to the ROS2 parameters file to use for all launched nodes')

    # 5. Launch Nav2 Bringup
    # This calls the standard Nav2 launch file but passes OUR variables
    nav2_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_bringup_dir, 'launch', 'bringup_launch.py')
        ),
        launch_arguments={
            'map': LaunchConfiguration('map'),
            'use_sim_time': use_sim_time,   # <--- Passing the 'true' value here
            'params_file': LaunchConfiguration('params_file'),
            'autostart': 'true'
        }.items()
    )

    return LaunchDescription([
        declare_use_sim_time,
        map_yaml_cmd,
        params_file_cmd,
        nav2_launch
    ])