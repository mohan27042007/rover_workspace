"""The rover as a Gazebo model, built from the SAME numbers the real rover uses:

    sizes, wheels, lidar position   <- rover_autonomy/urdf/rover.urdf.xacro (properties)
    D435i position and tilt         <- rover_camera/config/depth_obstacles.yaml

so changing a measurement there changes the simulation too.

Sensors and topics match the real rover:
    /scan                                   lidar, frame "laser", 7 Hz, 0.15-12 m (RPLIDAR A1)
    /camera/camera/depth/image_rect_raw     depth 480x270 @ 15 Hz (32FC1, metres)
    /camera/camera/depth/camera_info
    /camera/camera/color/image_raw          colour 424x240 @ 15 Hz
    /camera/camera/gyro/sample, accel/sample   the D435i IMU, optical axes like the real one
    /odom + TF odom->base_link              from the wheel joints (like the encoders)
    /cmd_vel                                in
    /ground_truth/odom                      true pose in the arena frame (checking only)
"""
import math
import re

import numpy as np
import yaml

SENSOR_MASK = 1      # sensors do not see visuals with flag 2 (the zone markings)


def xacro_properties(path):
    with open(path) as f:
        text = f.read()
    props = {}
    for name, value in re.findall(r'<xacro:property\s+name="([^"]+)"\s+value="([^"]+)"', text):
        try:
            props[name] = float(value)
        except ValueError:
            pass
    return props


def camera_mount(path):
    with open(path) as f:
        p = yaml.safe_load(f)['/camera/depth_obstacles']['ros__parameters']
    return {k: float(p[k]) for k in ('cam_x', 'cam_y', 'cam_z', 'cam_pitch_deg')}


def _rpy(R):
    """rotation matrix -> roll, pitch, yaw (ROS / SDF convention)."""
    pitch = math.asin(-max(-1.0, min(1.0, R[2, 0])))
    roll = math.atan2(R[2, 1], R[2, 2])
    yaw = math.atan2(R[1, 0], R[0, 0])
    return roll, pitch, yaw


def _box_inertia(m, x, y, z):
    return m * (y * y + z * z) / 12, m * (x * x + z * z) / 12, m * (x * x + y * y) / 12


def model(urdf_props, cam, start, name='rover'):
    P = urdf_props
    L, W = P['body_length'], P['body_width']
    r, w = P['wheel_radius'], P['wheel_width']
    base, track = P['wheel_base'], P['track']
    lx, ly, lz, lyaw = P['laser_x'], P['laser_y'], P['laser_z'], P.get('laser_yaw', 0.0)
    cx, cy, cz = cam['cam_x'], cam['cam_y'], cam['cam_z']
    pitch = math.radians(cam['cam_pitch_deg'])

    # chassis: bottom 10 cm above the sand, top just under the lidar
    body_bottom, body_top = 0.10, min(0.35, lz - 0.02)
    bh = body_top - body_bottom
    bz = body_bottom + bh / 2
    # what the cameras SEE of the body: kept under their lowest view ray at the body's
    # front edge. The real deck is below it (the D435i sees open floor at the bottom of
    # its view); a full-height box filled the bottom third of the image with the
    # calibrated camera (0.432 m, 23.7 deg) and the ground speed read 12 % short.
    # Collision and mass keep the full box.
    def lowest_ray(hfov, w, h):                # degrees below the optical axis
        return math.degrees(math.atan(math.tan(hfov / 2) * h / w))
    dip = math.radians(cam['cam_pitch_deg'] + max(lowest_ray(1.2043, 424, 240),
                                                 lowest_ray(1.5184, 480, 270)))
    vis_top = max(body_bottom + 0.03, min(body_top, cz - max(L / 2 - cx, 0.0) * math.tan(dip) - 0.01))
    vh = vis_top - body_bottom
    vz = body_bottom + vh / 2
    m_body = 30.0
    ixx, iyy, izz = _box_inertia(m_body, L, W, bh)

    # IMU in the D435i's optical axes (z forward, x right, y down), tilted with the camera
    Ry = np.array([[math.cos(pitch), 0, math.sin(pitch)], [0, 1, 0], [-math.sin(pitch), 0, math.cos(pitch)]])
    R_opt = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]])          # optical axes in body axes
    ir, ip, iy = _rpy(Ry @ R_opt)

    wheels = ''
    for wname, x, y in (('front_left', base / 2, track / 2), ('front_right', base / 2, -track / 2),
                        ('rear_left', -base / 2, track / 2), ('rear_right', -base / 2, -track / 2)):
        m = 1.5
        iw = m * (3 * r * r + w * w) / 12
        wheels += f"""
      <link name="{wname}_wheel">
        <pose>{x} {y} {r} {-math.pi / 2} 0 0</pose>
        <inertial><mass>{m}</mass>
          <inertia><ixx>{iw:.5f}</ixx><iyy>{iw:.5f}</iyy><izz>{m * r * r / 2:.5f}</izz>
                   <ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial>
        <collision name="collision">
          <geometry><cylinder><radius>{r}</radius><length>{w}</length></cylinder></geometry>
          <surface><friction><ode><mu>0.9</mu><mu2>0.9</mu2></ode></friction></surface>
        </collision>
        <visual name="visual">
          <geometry><cylinder><radius>{r}</radius><length>{w}</length></cylinder></geometry>
          <material><ambient>0.05 0.05 0.05 1</ambient><diffuse>0.08 0.08 0.08 1</diffuse></material>
        </visual>
      </link>
      <joint name="{wname}_wheel_joint" type="revolute">
        <parent>base_link</parent><child>{wname}_wheel</child>
        <axis><xyz expressed_in="__model__">0 1 0</xyz>
          <limit><lower>-1e16</lower><upper>1e16</upper></limit></axis>
      </joint>"""

    sx, sy, syaw = start
    return f"""
    <model name="{name}">
      <pose>{sx:.4f} {sy:.4f} 0.02 0 0 {syaw:.4f}</pose>
      <link name="base_link">
        <inertial><pose>0 0 {bz:.3f} 0 0 0</pose><mass>{m_body}</mass>
          <inertia><ixx>{ixx:.4f}</ixx><iyy>{iyy:.4f}</iyy><izz>{izz:.4f}</izz>
                   <ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial>
        <collision name="chassis">
          <pose>0 0 {bz:.3f} 0 0 0</pose>
          <geometry><box><size>{L} {W} {bh:.3f}</size></box></geometry>
        </collision>
        <visual name="chassis">
          <pose>0 0 {vz:.3f} 0 0 0</pose>
          <geometry><box><size>{L} {W} {vh:.3f}</size></box></geometry>
          <material><ambient>0.85 0.65 0.1 1</ambient><diffuse>0.95 0.75 0.15 1</diffuse></material>
        </visual>
        <visual name="lidar_visual">
          <pose>{lx} {ly} {lz} 0 0 0</pose>
          <geometry><cylinder><radius>0.035</radius><length>0.04</length></cylinder></geometry>
          <material><ambient>0.6 0.1 0.1 1</ambient><diffuse>0.8 0.1 0.1 1</diffuse></material>
          <visibility_flags>2</visibility_flags>
        </visual>
        <visual name="d435i_visual">
          <pose>{cx} {cy} {cz} 0 {pitch:.4f} 0</pose>
          <geometry><box><size>0.025 0.09 0.025</size></box></geometry>
          <material><ambient>0.2 0.2 0.2 1</ambient><diffuse>0.3 0.3 0.3 1</diffuse></material>
          <visibility_flags>2</visibility_flags>
        </visual>

        <sensor name="lidar" type="gpu_lidar">
          <pose>{lx} {ly} {lz} 0 0 {lyaw}</pose>
          <topic>scan</topic>
          <gz_frame_id>laser</gz_frame_id>
          <update_rate>7</update_rate>
          <always_on>true</always_on>
          <visualize>true</visualize>
          <lidar>
            <scan><horizontal><samples>720</samples><resolution>1</resolution>
              <min_angle>{-math.pi:.6f}</min_angle><max_angle>{math.pi:.6f}</max_angle></horizontal>
              <vertical><samples>1</samples><resolution>1</resolution><min_angle>0</min_angle><max_angle>0</max_angle></vertical></scan>
            <range><min>0.15</min><max>12.0</max><resolution>0.01</resolution></range>
            <noise><type>gaussian</type><mean>0</mean><stddev>0.01</stddev></noise>
            <visibility_mask>{SENSOR_MASK}</visibility_mask>
          </lidar>
        </sensor>

        <sensor name="depth" type="depth_camera">
          <pose>{cx} {cy} {cz} 0 {pitch:.4f} 0</pose>
          <topic>camera/depth/image</topic>
          <gz_frame_id>camera_depth_optical_frame</gz_frame_id>
          <update_rate>15</update_rate>
          <always_on>true</always_on>
          <camera>
            <horizontal_fov>1.5184</horizontal_fov>
            <image><width>480</width><height>270</height><format>R_FLOAT32</format></image>
            <clip><near>0.2</near><far>8.0</far></clip>
            <noise><type>gaussian</type><mean>0</mean><stddev>0.005</stddev></noise>
            <visibility_mask>{SENSOR_MASK}</visibility_mask>
          </camera>
        </sensor>

        <sensor name="color" type="camera">
          <pose>{cx} {cy} {cz} 0 {pitch:.4f} 0</pose>
          <topic>camera/color/image</topic>
          <gz_frame_id>camera_color_optical_frame</gz_frame_id>
          <update_rate>15</update_rate>
          <always_on>true</always_on>
          <camera>
            <horizontal_fov>1.2043</horizontal_fov>
            <image><width>424</width><height>240</height><format>R8G8B8</format></image>
            <clip><near>0.1</near><far>30</far></clip>
            <visibility_mask>{SENSOR_MASK}</visibility_mask>
          </camera>
        </sensor>

        <!-- gyro at 200 Hz and accel at 100 Hz, as rover_camera/config/realsense.yaml
             runs the real D435i (gyro_fps 200, accel_fps 100) -->
        <sensor name="accel" type="imu">
          <pose>{cx} {cy} {cz} {ir:.5f} {ip:.5f} {iy:.5f}</pose>
          <topic>camera/accel</topic>
          <gz_frame_id>camera_gyro_optical_frame</gz_frame_id>
          <update_rate>100</update_rate>
          <always_on>true</always_on>
          <imu>
            <linear_acceleration>
              <x><noise type="gaussian"><mean>0</mean><stddev>0.05</stddev></noise></x>
              <y><noise type="gaussian"><mean>0</mean><stddev>0.05</stddev></noise></y>
              <z><noise type="gaussian"><mean>0</mean><stddev>0.05</stddev></noise></z>
            </linear_acceleration>
          </imu>
        </sensor>

        <sensor name="imu" type="imu">
          <pose>{cx} {cy} {cz} {ir:.5f} {ip:.5f} {iy:.5f}</pose>
          <topic>camera/imu</topic>
          <gz_frame_id>camera_gyro_optical_frame</gz_frame_id>
          <update_rate>200</update_rate>
          <always_on>true</always_on>
          <imu>
            <angular_velocity>
              <x><noise type="gaussian"><mean>0</mean><stddev>0.003</stddev><bias_mean>0.002</bias_mean></noise></x>
              <y><noise type="gaussian"><mean>0</mean><stddev>0.003</stddev><bias_mean>0.002</bias_mean></noise></y>
              <z><noise type="gaussian"><mean>0</mean><stddev>0.003</stddev><bias_mean>0.002</bias_mean></noise></z>
            </angular_velocity>
            <linear_acceleration>
              <x><noise type="gaussian"><mean>0</mean><stddev>0.05</stddev></noise></x>
              <y><noise type="gaussian"><mean>0</mean><stddev>0.05</stddev></noise></y>
              <z><noise type="gaussian"><mean>0</mean><stddev>0.05</stddev></noise></z>
            </linear_acceleration>
          </imu>
        </sensor>
      </link>
{wheels}

      <plugin filename="gz-sim-diff-drive-system" name="gz::sim::systems::DiffDrive">
        <left_joint>front_left_wheel_joint</left_joint>
        <left_joint>rear_left_wheel_joint</left_joint>
        <right_joint>front_right_wheel_joint</right_joint>
        <right_joint>rear_right_wheel_joint</right_joint>
        <wheel_separation>{track}</wheel_separation>
        <wheel_radius>{r}</wheel_radius>
        <odom_publish_frequency>50</odom_publish_frequency>
        <topic>/cmd_vel</topic>
        <odom_topic>/odom</odom_topic>
        <tf_topic>/tf_gz</tf_topic>
        <frame_id>odom</frame_id>
        <child_frame_id>base_link</child_frame_id>
        <max_linear_velocity>0.6</max_linear_velocity>
        <min_linear_velocity>-0.6</min_linear_velocity>
        <max_angular_velocity>2.0</max_angular_velocity>
        <min_angular_velocity>-2.0</min_angular_velocity>
        <max_linear_acceleration>1.0</max_linear_acceleration>
        <min_linear_acceleration>-1.0</min_linear_acceleration>
        <max_angular_acceleration>3.0</max_angular_acceleration>
        <min_angular_acceleration>-3.0</min_angular_acceleration>
      </plugin>
      <plugin filename="gz-sim-odometry-publisher-system" name="gz::sim::systems::OdometryPublisher">
        <odom_frame>map</odom_frame>
        <robot_base_frame>base_link_true</robot_base_frame>
        <odom_topic>/ground_truth/odom</odom_topic>
        <tf_topic>/ground_truth/tf_unused</tf_topic>
        <odom_publish_frequency>20</odom_publish_frequency>
        <dimensions>3</dimensions>
      </plugin>
    </model>"""
