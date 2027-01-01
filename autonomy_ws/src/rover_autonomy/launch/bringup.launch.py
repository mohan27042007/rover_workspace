"""
Hardware bring-up: robot model (TF), RPLidar, ESP32 bridge, odometry source.

  ros2 launch rover_autonomy bringup.launch.py \
      esp_port:=/dev/serial/by-id/usb-...ESP32... \
      lidar_port:=/dev/serial/by-id/usb-...RPLidar... \
      odom_source:=laser        # or encoders
"""
import os

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _rplidar_executable():
    """Newer rplidar_ros has 'rplidar_node', older builds only 'rplidar_composition'."""
    try:
        libdir = os.path.join(get_package_prefix('rplidar_ros'), 'lib', 'rplidar_ros')
        for name in ('rplidar_node', 'rplidar_composition'):
            if os.path.exists(os.path.join(libdir, name)):
                return name
    except Exception:
        pass
    return 'rplidar_node'


def generate_launch_description():
    pkg = get_package_share_directory('rover_autonomy')
    urdf = os.path.join(pkg, 'urdf', 'rover.urdf.xacro')
    robot_yaml = os.path.join(pkg, 'config', 'robot.yaml')

    odom_source = LaunchConfiguration('odom_source')
    use_encoders = PythonExpression(["'", odom_source, "' == 'encoders'"])
    use_laser_odom = PythonExpression(["'", odom_source, "' == 'laser'"])

    return LaunchDescription([
        DeclareLaunchArgument('esp_port', default_value='/dev/ttyUSB0'),
        DeclareLaunchArgument('lidar_port', default_value='/dev/ttyUSB1'),
        DeclareLaunchArgument('lidar_baud', default_value='115200',
                              description='A1/A2M8: 115200, A2M12/A3/C1: 256000/460800 (check your model)'),
        DeclareLaunchArgument('odom_source', default_value='encoders',
                              description="'encoders' (wheel encoders on ESP32) or 'laser' (rf2o)"),
        DeclareLaunchArgument('odom_tf', default_value='true',
                              description="false = esp32_bridge publishes /odom but not the "
                                          "odom->base_link TF (the EKF does; travel.launch.py)"),

        Node(
            package='robot_state_publisher', executable='robot_state_publisher',
            parameters=[{'robot_description':
                         ParameterValue(Command(['xacro ', urdf]), value_type=str)}],
        ),

        Node(
            package='rplidar_ros', executable=_rplidar_executable(), name='rplidar_node',
            output='screen',
            parameters=[{
                'serial_port': LaunchConfiguration('lidar_port'),
                'serial_baudrate': ParameterValue(LaunchConfiguration('lidar_baud'), value_type=int),
                'frame_id': 'laser',
                'inverted': False,
                'angle_compensate': True,
            }],
            # it sometimes times out at start and then hangs (alive, no /scan; the real
            # rover 2027-01-01): travel.sh kills it then, and it comes back by itself
            respawn=True, respawn_delay=2.0,
        ),

        Node(
            package='rover_autonomy', executable='esp32_bridge', name='esp32_bridge',
            output='screen',
            parameters=[robot_yaml, {
                'port': LaunchConfiguration('esp_port'),
                'use_encoders': ParameterValue(use_encoders, value_type=bool),
                'publish_tf': ParameterValue(LaunchConfiguration('odom_tf'), value_type=bool),
            }],
        ),

        # Laser odometry (only when you have no wheel encoders)
        Node(
            package='rf2o_laser_odometry', executable='rf2o_laser_odometry_node',
            name='rf2o_laser_odometry', output='screen',
            parameters=[robot_yaml],
            condition=IfCondition(use_laser_odom),
        ),
    ])
