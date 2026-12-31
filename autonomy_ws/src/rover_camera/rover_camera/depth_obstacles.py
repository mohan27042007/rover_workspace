"""Turn the D435i depth image into small point clouds in the rover's frame.

Runs on the camera Pi, next to the RealSense driver, so only small clouds
need to cross the Ethernet cable to the main Pi.

Input : depth image (16UC1, millimetres) + its camera_info.
Output (all in `target_frame`, default base_link = ground under rover centre):
  /camera/points_lite  every valid point, decimated by `stride` (for RViz and
                       for costmap clearing)
  /camera/obstacles    points between obstacle_min_z and obstacle_max_z above
                       the ground (boulders, people, walls)
  /camera/drops        points below drop_z (ground falls away: crater, edge)

The camera pose on the rover (cam_x, cam_y, cam_z, cam_pitch_deg) is a
PLACEHOLDER until the camera is mounted and measured. Wrong values tilt the
ground, which shows up as false obstacles or false drops.
"""
import array
import math
import time

import numpy as np
import rclpy
from rclpy._rclpy_pybind11 import RCLError
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, PointCloud2, PointField

FIELDS = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
          for i, n in enumerate('xyz')]


def make_cloud(stamp, frame_id, pts):
    """pts: (N, 3) float32 array -> PointCloud2 (x, y, z float32)."""
    msg = PointCloud2()
    msg.header.stamp = stamp
    msg.header.frame_id = frame_id
    msg.height = 1
    msg.width = int(pts.shape[0])
    msg.fields = FIELDS
    msg.is_bigendian = False
    msg.point_step = 12
    msg.row_step = 12 * msg.width
    msg.is_dense = True
    # array.array is assigned without a per-byte Python check (bytes would be slow).
    msg.data = array.array('B', np.ascontiguousarray(pts, dtype=np.float32).tobytes())
    return msg


class DepthObstacles(Node):
    def __init__(self):
        super().__init__('depth_obstacles')
        p = self.declare_parameter
        self.depth_topic = p('depth_topic', '/camera/camera/depth/image_rect_raw').value
        self.info_topic = p('info_topic', '/camera/camera/depth/camera_info').value
        self.frame = p('target_frame', 'base_link').value
        self.stride = max(1, int(p('stride', 4).value))
        self.depth_scale = float(p('depth_scale', 0.001).value)   # D435: 1 unit = 1 mm
        self.min_range = float(p('min_range', 0.25).value)
        self.max_range = float(p('max_range', 3.0).value)
        # Camera pose on the rover (placeholders until mounted and measured).
        self.cam_x = float(p('cam_x', 0.30).value)       # forward of rover centre, m
        self.cam_y = float(p('cam_y', 0.0).value)        # left of rover centre, m
        self.cam_z = float(p('cam_z', 0.55).value)       # height of lens above ground, m
        pitch = math.radians(float(p('cam_pitch_deg', 20.0).value))  # tilted down = positive
        self.cp, self.sp = math.cos(pitch), math.sin(pitch)
        self.obstacle_min_z = float(p('obstacle_min_z', 0.10).value)
        self.obstacle_max_z = float(p('obstacle_max_z', 0.70).value)
        self.drop_z = float(p('drop_z', -0.10).value)
        self.publish_all = bool(p('publish_points_lite', True).value)

        self.rays = None          # (rx, ry) per decimated pixel, from camera_info
        self.info_key = None
        self.n_frames = 0
        self.proc_time = 0.0
        self.t_report = time.monotonic()

        self.pub_all = self.create_publisher(PointCloud2, '/camera/points_lite', qos_profile_sensor_data)
        self.pub_obs = self.create_publisher(PointCloud2, '/camera/obstacles', qos_profile_sensor_data)
        self.pub_drop = self.create_publisher(PointCloud2, '/camera/drops', qos_profile_sensor_data)
        self.create_subscription(CameraInfo, self.info_topic, self.on_info, qos_profile_sensor_data)
        self.create_subscription(Image, self.depth_topic, self.on_depth, qos_profile_sensor_data)
        self.get_logger().info(
            f'{self.depth_topic} -> /camera/{{points_lite,obstacles,drops}} in {self.frame}; '
            f'stride {self.stride}; camera at x={self.cam_x} z={self.cam_z} '
            f'pitch={math.degrees(pitch):.1f} deg (placeholder until mounted)')

    def on_info(self, msg):
        key = (msg.width, msg.height, msg.k[0], msg.k[4], msg.k[2], msg.k[5])
        if key == self.info_key:
            return
        fx, fy, cx, cy = msg.k[0], msg.k[4], msg.k[2], msg.k[5]
        if fx <= 0 or fy <= 0:
            return
        s = self.stride
        u = np.arange(0, msg.width, s, dtype=np.float32)
        v = np.arange(0, msg.height, s, dtype=np.float32)
        uu, vv = np.meshgrid(u, v)
        self.rays = ((uu - cx) / fx, (vv - cy) / fy)
        self.info_key = key
        self.get_logger().info(f'camera_info {msg.width}x{msg.height}: {uu.size} points per frame after stride')

    def on_depth(self, msg):
        if self.rays is None:
            return
        if msg.encoding in ('16UC1', 'mono16'):        # D435i: millimetres
            dtype, size, scale = '<u2', 2, self.depth_scale
        elif msg.encoding == '32FC1':                   # Gazebo depth camera: metres
            dtype, size, scale = '<f4', 4, 1.0
        else:
            self.get_logger().warn(f'unexpected depth encoding {msg.encoding}', throttle_duration_sec=10.0)
            return
        t0 = time.perf_counter()
        s = self.stride
        depth = np.frombuffer(msg.data, dtype=dtype).reshape(msg.height, msg.step // size)[:, :msg.width]
        z = depth[::s, ::s].astype(np.float32) * scale
        rx, ry = self.rays
        if z.shape != rx.shape:          # camera_info and image disagree; wait for a fresh info
            self.info_key = None
            self.rays = None
            return
        valid = (z > self.min_range) & (z < self.max_range)
        z = z[valid]
        # Optical frame (x right, y down, z forward) -> camera body (forward, left, up).
        fwd = z
        left = -rx[valid] * z
        up = -ry[valid] * z
        # Camera tilted down by pitch, then moved to its spot on the rover.
        X = fwd * self.cp + up * self.sp + self.cam_x
        Y = left + self.cam_y
        Z = -fwd * self.sp + up * self.cp + self.cam_z
        pts = np.stack((X, Y, Z), axis=1)

        stamp = msg.header.stamp
        if self.publish_all:
            self.pub_all.publish(make_cloud(stamp, self.frame, pts))
        obs = (Z > self.obstacle_min_z) & (Z < self.obstacle_max_z)
        self.pub_obs.publish(make_cloud(stamp, self.frame, pts[obs]))
        self.pub_drop.publish(make_cloud(stamp, self.frame, pts[Z < self.drop_z]))

        self.n_frames += 1
        self.proc_time += time.perf_counter() - t0
        now = time.monotonic()
        if now - self.t_report >= 30.0:
            self.get_logger().info(
                f'{self.n_frames / (now - self.t_report):.1f} frames/s, '
                f'{1000 * self.proc_time / max(1, self.n_frames):.1f} ms per frame, '
                f'last frame {pts.shape[0]} points ({int(obs.sum())} obstacle)')
            self.n_frames, self.proc_time, self.t_report = 0, 0.0, now


def main():
    rclpy.init()
    node = DepthObstacles()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RCLError:
        if rclpy.ok():      # a stop during Ctrl-C is normal; anything else is not
            raise
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
