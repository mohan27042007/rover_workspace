import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

"""Dry-run launch WITHOUT any sensors: robot description + control-chain nodes + EKF.
Use when testing away from the robot (no lidar plugged in). The wifi_bridge keeps
retrying /dev/esp32 every 1 s, which is the expected behaviour with no ESP32.
"""

def generate_launch_description():
    pkg_rover_bringup = get_package_share_directory('rover_bringup')

    twist_mux_config = os.path.join(pkg_rover_bringup, 'config', 'twist_mux.yaml')
    ekf_config = os.path.join(pkg_rover_bringup, 'config', 'ekf.yaml')

    return LaunchDescription([
        DeclareLaunchArgument(
            'esp32_transport',
            default_value='serial',
            description="ESP32 link: 'serial' (USB) or 'udp' (WiFi)"
        ),
        DeclareLaunchArgument('esp32_port', default_value='/dev/esp32'),
        # Empirical value for this rover: 0.5 m/s maps to PWM 255 (100 %).
        # Below ~0.3 m/s the motors only whine, so the teleop keeps a floor there.
        # Re-measure and update after the speed calibration in report.md.
        DeclareLaunchArgument('max_wheel_speed', default_value='0.5'),
        DeclareLaunchArgument('turn_gain', default_value='4.0'),

        # 1. Robot description (URDF + TF) — no lidar needed for this
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_rover_bringup, 'launch', 'description.launch.py')
            )
        ),

        # 2. Wifi bridge (telemetry in: /odom, /imu/data, /joint_states)
        Node(
            package='wifi_bridge',
            executable='wifi_bridge_node',
            name='wifi_bridge',
            output='screen',
            parameters=[{'transport': LaunchConfiguration('esp32_transport'),
                         'serial_port': LaunchConfiguration('esp32_port'),
                         'max_wheel_speed': ParameterValue(LaunchConfiguration('max_wheel_speed'), value_type=float),
                         'turn_gain': ParameterValue(LaunchConfiguration('turn_gain'), value_type=float)}],
            remappings=[('/cmd_vel', '/cmd_vel_safe')]
        ),

        # 3. Twist mux
        Node(
            package='twist_mux',
            executable='twist_mux',
            output='screen',
            parameters=[twist_mux_config],
            remappings=[('/cmd_vel_out', '/cmd_vel_raw')]
        ),

        # 4. Perception guard (stop-on-timeout safety layer)
        Node(
            package='perception_guard',
            executable='perception_guard_node',
            name='perception_guard',
            output='screen',
            remappings=[('/cmd_vel', '/cmd_vel_safe')]
        ),

        # 5. EKF (publishes odom -> base_footprint TF)
        Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_filter_node',
            output='screen',
            parameters=[ekf_config],
        ),
    ])
