"""Camera Pi: RealSense D435i driver + depth_obstacles + rear Pi camera (+ colour for the front view).

    ros2 launch rover_camera camera.launch.py
    ros2 launch rover_camera camera.launch.py enable_color:=false  # no colour, no front view
    ros2 launch rover_camera camera.launch.py link_ip:=''   # don't pin to the cable

By default all ROS traffic of these nodes is pinned to the Ethernet cable
(link_ip, default 10.10.0.2) plus shared memory inside this Pi, so depth data
never goes out over Wi-Fi.
"""
import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node

FASTDDS_TEMPLATE = """<?xml version="1.0" encoding="UTF-8"?>
<dds xmlns="http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles">
  <profiles>
    <transport_descriptors>
      <transport_descriptor>
        <transport_id>link_udp</transport_id>
        <type>UDPv4</type>
        <sendBufferSize>4194304</sendBufferSize>
        <receiveBufferSize>4194304</receiveBufferSize>
        <!-- Only use the cable, and only send to addresses on the cable's
             subnet. Without the netmask filter the camera Pi also sends to
             the main Pi's Wi-Fi address, and the slow path holds back
             everything (measured: 1 Hz instead of 15). -->
        <netmask_filter>ON</netmask_filter>
        <interfaces>
          <allowlist>
            <interface name="{ip}" netmask_filter="ON"/>
          </allowlist>
        </interfaces>
        <!-- Never let one slow receiver block the camera. -->
        <non_blocking_send>true</non_blocking_send>
      </transport_descriptor>
      <transport_descriptor>
        <transport_id>local_shm</transport_id>
        <type>SHM</type>
      </transport_descriptor>
    </transport_descriptors>
    <participant profile_name="rover_camera_link" is_default_profile="true">
      <rtps>
        <netmask_filter>ON</netmask_filter>
        <userTransports>
          <transport_id>local_shm</transport_id>
          <transport_id>link_udp</transport_id>
        </userTransports>
        <useBuiltinTransports>false</useBuiltinTransports>
      </rtps>
    </participant>
  </profiles>
</dds>
"""


def pin_to_link(context):
    ip = LaunchConfiguration('link_ip').perform(context).strip()
    if not ip:
        return []
    path = os.path.join(tempfile.gettempdir(), f'rover_camera_fastdds_{ip}.xml')
    with open(path, 'w') as f:
        f.write(FASTDDS_TEMPLATE.format(ip=ip))
    return [SetEnvironmentVariable('FASTRTPS_DEFAULT_PROFILES_FILE', path),
            SetEnvironmentVariable('FASTDDS_DEFAULT_PROFILES_FILE', path)]


def mount_tf(context):
    """base_link -> camera_link, from the SAME pose depth_obstacles uses.

    One source of truth (config/depth_obstacles.yaml, set by calibrate_floor),
    so the clouds and TF can never disagree. realsense2_camera then publishes
    camera_link -> depth/IMU optical frames, so RViz and a future IMU fusion
    get the gyro/accel axes right. camera_link = the depth camera's origin.
    """
    import math
    import yaml
    cfg = os.path.join(get_package_share_directory('rover_camera'), 'config', 'depth_obstacles.yaml')
    with open(cfg) as f:
        p = yaml.safe_load(f)['/camera/depth_obstacles']['ros__parameters']
    return [Node(
        package='tf2_ros', executable='static_transform_publisher',
        name='camera_mount_tf', output='log',
        arguments=['--x', str(p.get('cam_x', 0.0)), '--y', str(p.get('cam_y', 0.0)),
                   '--z', str(p.get('cam_z', 0.0)),
                   '--pitch', str(math.radians(float(p.get('cam_pitch_deg', 0.0)))),
                   '--frame-id', 'base_link', '--child-frame-id', 'camera_link'],
    )]


def generate_launch_description():
    share = get_package_share_directory('rover_camera')
    try:                                  # rover_autonomy's gyro_bias, if installed here
        get_package_share_directory('rover_autonomy')
        has_gyro_bias = 'true'
    except Exception:
        has_gyro_bias = 'false'
    return LaunchDescription([
        DeclareLaunchArgument('gyro_bias', default_value=has_gyro_bias,
                              description='gyro_bias here (D435i gyro minus its bias -> /imu/gyro, '
                                          'accel -> /imu/accel at 25 Hz), next to the camera'),
        DeclareLaunchArgument('link_ip', default_value='10.10.0.2',
                              description="This Pi's address on the Ethernet cable; '' = no pinning"),
        DeclareLaunchArgument('enable_color', default_value='true',
                              description='D435i colour stream (front view for the Rover Control app)'),
        DeclareLaunchArgument('obstacles', default_value='true',
                              description='also run depth_obstacles'),
        DeclareLaunchArgument('ground_flow', default_value='true',
                              description='ground speed from the colour image (needs enable_color)'),
        DeclareLaunchArgument('rear_camera', default_value='true',
                              description='also run the Pi camera node (only captures while watched)'),
        OpaqueFunction(function=pin_to_link),
        OpaqueFunction(function=mount_tf),
        Node(
            package='realsense2_camera', executable='realsense2_camera_node',
            namespace='camera', name='camera', output='screen',
            parameters=[os.path.join(share, 'config', 'realsense.yaml'),
                        {'enable_color': LaunchConfiguration('enable_color')}],
            respawn=True, respawn_delay=3.0,
        ),
        Node(
            package='rover_camera', executable='depth_obstacles',
            namespace='camera', name='depth_obstacles', output='screen',
            parameters=[os.path.join(share, 'config', 'depth_obstacles.yaml')],
            condition=IfCondition(LaunchConfiguration('obstacles')),
            respawn=True, respawn_delay=3.0,
        ),
        # ground speed from the colour image (optical mouse on the sand): tip_guard and the
        # EKF on the main Pi use it. numpy only, a few % of one core.
        Node(
            package='rover_camera', executable='ground_flow',
            namespace='camera', name='ground_flow', output='screen',
            condition=IfCondition(PythonExpression([
                "'", LaunchConfiguration('ground_flow'), "' == 'true' and '",
                LaunchConfiguration('enable_color'), "' == 'true'"])),
            respawn=True, respawn_delay=3.0,
        ),
        Node(
            package='rover_camera', executable='rear_camera',
            namespace='rear_camera', name='rear_camera', output='screen',
            parameters=[os.path.join(share, 'config', 'rear_camera.yaml')],
            condition=IfCondition(LaunchConfiguration('rear_camera')),
            respawn=True, respawn_delay=3.0,
        ),
        # The IMU comes out of the camera at 200 + 100 Hz: reading it here (this Pi is
        # ~90 % idle) saves the brain ~70 % of a core and the cable the raw stream.
        # travel.launch.py on the brain does not start it (bringup:=true).
        Node(
            package='rover_autonomy', executable='gyro_bias', name='gyro_bias',
            output='screen', condition=IfCondition(LaunchConfiguration('gyro_bias')),
            parameters=[{'camera_watchdog': 5.0}],   # no raw gyro for 5 s: restart the D435i node
            respawn=True, respawn_delay=3.0,
        ),
    ])
