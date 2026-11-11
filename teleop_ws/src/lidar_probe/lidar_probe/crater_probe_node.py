#!/usr/bin/env python3
"""
SANDBOX TEST - can a lidar tilted DOWN see craters (dips) and low boulders (bumps)?

1. Calibrate on FLAT sand (prints the real tilt from the measured ground distance):
       ros2 run lidar_probe crater_probe --ros-args -p mount_height:=0.40 -p calibrate:=true
   Put the printed tilt into tilt_deg.
2. Dig a hole / place a rock 1-2 m in front and run:
       ros2 run lidar_probe crater_probe --ros-args -p mount_height:=0.40 -p tilt_deg:=15.0

Publishes /lidar_probe/ground_points (PointCloud2, fields x y z resid label: 0 ground, -1 crater,
+1 obstacle) in `output_frame` so you can colour it by `label` or `resid` in RViz.
"""
import math

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, PointCloud2, PointField
from sensor_msgs_py import point_cloud2

from lidar_probe.scan_geometry import (find_ground_anomalies, ground_fit,
                                       tilt_from_flat_ground, tilted_points)

FIELDS = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
          for i, n in enumerate(('x', 'y', 'z', 'resid', 'label'))]


class CraterProbe(Node):
    def __init__(self):
        super().__init__('crater_probe')
        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('mount_height', 0.40)     # m, lidar centre above the sand
        self.declare_parameter('mount_x', 0.0)           # m, lidar ahead of the robot centre
        self.declare_parameter('tilt_deg', 15.0)         # deg, downward tilt of the scan plane
        self.declare_parameter('sector_deg', 60.0)       # deg, use beams within +-sector of straight ahead
        self.declare_parameter('crater_depth', 0.04)     # m below the ground line = crater
        self.declare_parameter('obstacle_height', 0.05)  # m above the ground line = obstacle
        self.declare_parameter('min_points', 3)          # neighbouring beams needed for a detection
        self.declare_parameter('use_ground_fit', True)   # remove robot pitch/roll every scan
        self.declare_parameter('calibrate', False)       # print the measured tilt instead of detecting
        self.declare_parameter('output_frame', 'base_footprint')

        p = lambda n: self.get_parameter(n).value
        self.h = p('mount_height')
        self.mount_x = p('mount_x')
        self.tilt = math.radians(p('tilt_deg'))
        self.sector = math.radians(p('sector_deg'))
        self.crater_depth = p('crater_depth')
        self.obstacle_height = p('obstacle_height')
        self.min_points = p('min_points')
        self.use_fit = p('use_ground_fit')
        self.calibrate = p('calibrate')
        self.frame = p('output_frame')

        self.pub = self.create_publisher(PointCloud2, '/lidar_probe/ground_points', 10)
        self.create_subscription(LaserScan, p('scan_topic'), self.scan_cb, qos_profile_sensor_data)
        self.scans = 0
        self.tilts = []
        look_ahead = self.h / math.tan(self.tilt) if self.tilt > 0 else float('inf')
        self.get_logger().info(
            f"mount {self.h:.2f} m, tilt {math.degrees(self.tilt):.1f} deg -> scan line "
            f"{look_ahead:.2f} m ahead on flat ground" + ("  [CALIBRATION MODE]" if self.calibrate else ""))

    def scan_cb(self, msg):
        self.scans += 1
        if self.calibrate:
            t = tilt_from_flat_ground(msg.ranges, msg.angle_min, msg.angle_increment, self.h,
                                      range_min=msg.range_min, range_max=msg.range_max)
            if t is not None:
                self.tilts.append(math.degrees(t))
            if self.scans % 20 == 0 and self.tilts:
                self.get_logger().info(
                    f"measured tilt on flat ground: {np.median(self.tilts):.2f} deg "
                    f"(std {np.std(self.tilts):.2f}, {len(self.tilts)} scans) -> use -p tilt_deg:=...")
                self.tilts = []
            return

        idx, x, y, z = tilted_points(msg.ranges, msg.angle_min, msg.angle_increment, self.h, self.tilt,
                                     sector=self.sector, range_min=msg.range_min,
                                     range_max=msg.range_max, mount_x=self.mount_x)
        if len(z) < 10:
            self.get_logger().warn("fewer than 10 ground returns - check tilt / mounting / sector",
                                   throttle_duration_sec=2.0)
            return
        if self.use_fit:
            a, c, resid = ground_fit(y, z)
        else:
            a, c, resid = 0.0, 0.0, z
        found = find_ground_anomalies(idx, x, y, resid, self.crater_depth, self.obstacle_height,
                                      self.min_points)

        label = np.zeros(len(z))
        label[resid < -self.crater_depth] = -1.0
        label[resid > self.obstacle_height] = 1.0
        cloud = point_cloud2.create_cloud(msg.header, FIELDS,
                                          np.stack([x, y, z, resid, label], axis=1).astype(np.float32))
        cloud.header.frame_id = self.frame
        self.pub.publish(cloud)

        for f in found:
            what = f"{-f['extreme'] * 100:.0f} cm deep" if f['kind'] == 'CRATER' \
                else f"{f['extreme'] * 100:.0f} cm high"
            self.get_logger().info(
                f"{f['kind']}: {what}, {f['width'] * 100:.0f} cm wide, {f['x']:.2f} m ahead, "
                f"{f['y']:+.2f} m left ({f['n']} pts) | ground offset {a * 100:+.1f} cm "
                f"(pitch/height error), slope {c * 100:+.1f} cm/m (roll)",
                throttle_duration_sec=0.5)


def main(args=None):
    rclpy.init(args=args)
    node = CraterProbe()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
