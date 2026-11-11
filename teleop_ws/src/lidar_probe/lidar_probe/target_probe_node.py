#!/usr/bin/env python3
"""
HALLWAY TEST - can the horizontal lidar see a localization target cleanly?

Put a post / panel straight in front of the lidar (e.g. 8 m away, >= 0.5 m in front of any wall),
then run:
    ros2 run lidar_probe target_probe --ros-args -p expect_range:=8.0 -p target_width:=0.30

Every `report_every` scans it prints, for the cluster nearest the expected position:
points per scan, measured width, range noise, how often it was seen, and a verdict.
"""
import math

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

from lidar_probe.scan_geometry import cluster_scan, find_target


class TargetProbe(Node):
    def __init__(self):
        super().__init__('target_probe')
        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('expect_range', 8.0)       # m, where you placed the target
        self.declare_parameter('expect_bearing_deg', 0.0)  # deg, 0 = straight ahead of the lidar, + = left
        self.declare_parameter('window', 0.7)             # m, search radius around the expected spot
        self.declare_parameter('target_width', 0.30)      # m, real width / diameter of the target
        self.declare_parameter('min_points', 3)           # points per scan needed to call it "seen"
        self.declare_parameter('rel_noise', 0.01)         # expected range noise (fraction of range)
        self.declare_parameter('report_every', 20)        # scans per printed report

        p = lambda n: self.get_parameter(n).value
        self.expect_range = p('expect_range')
        self.expect_bearing = math.radians(p('expect_bearing_deg'))
        self.window = p('window')
        self.target_width = p('target_width')
        self.min_points = p('min_points')
        self.rel_noise = p('rel_noise')
        self.report_every = p('report_every')

        self.reset_stats()
        self.create_subscription(LaserScan, p('scan_topic'), self.scan_cb, qos_profile_sensor_data)
        self.get_logger().info(
            f"Looking for a {self.target_width:.2f} m target at {self.expect_range:.1f} m, "
            f"bearing {math.degrees(self.expect_bearing):.0f} deg on {p('scan_topic')}")

    def reset_stats(self):
        self.scans = 0
        self.points, self.widths, self.ranges = [], [], []
        self.last_scan_info = None

    def scan_cb(self, msg):
        clusters = cluster_scan(msg.ranges, msg.angle_min, msg.angle_increment,
                                range_min=msg.range_min, range_max=msg.range_max,
                                rel_noise=self.rel_noise)
        t = find_target(clusters, self.expect_range, self.expect_bearing, self.window)
        self.scans += 1
        self.last_scan_info = (msg.angle_increment, clusters)
        if t is not None:
            self.points.append(t['n'])
            self.widths.append(t['width'])
            self.ranges.append(t['range'])
        if self.scans >= self.report_every:
            self.report()
            self.reset_stats()

    def report(self):
        inc, clusters = self.last_scan_info
        spacing = self.expect_range * abs(inc)
        log = self.get_logger()
        log.info(f"--- {self.scans} scans | beam spacing at {self.expect_range:.1f} m = "
                 f"{spacing * 100:.1f} cm ({math.degrees(abs(inc)):.2f} deg/beam) ---")
        if not self.points:
            near = sorted(clusters, key=lambda c: abs(c['range'] - self.expect_range))[:5]
            log.warn("Target NOT found. Nearest clusters by range: " + ", ".join(
                f"[{c['range']:.2f} m @ {math.degrees(c['bearing']):.1f} deg, {c['n']} pts, "
                f"{c['width']:.2f} m wide]" for c in near))
            log.warn("VERDICT: FAIL (not visible / merged with the wall - move it further from the wall "
                     "or check expect_range/expect_bearing_deg)")
            return
        pts = np.array(self.points)
        seen = int(np.sum(pts >= self.min_points))
        width = float(np.median(self.widths))
        noise = float(np.std(self.ranges)) if len(self.ranges) > 1 else 0.0
        log.info(f"points/scan: mean {pts.mean():.1f}  min {pts.min()}  max {pts.max()}")
        log.info(f"width: measured {width:.2f} m vs real {self.target_width:.2f} m "
                 f"(resolution limit +-{spacing:.2f} m)")
        log.info(f"range: {np.mean(self.ranges):.3f} m, noise (std) {noise * 100:.1f} cm")
        log.info(f"seen with >= {self.min_points} points in {seen}/{self.scans} scans")
        width_ok = abs(width - self.target_width) <= max(0.35 * self.target_width, spacing)
        if seen >= 0.9 * self.scans and width_ok:
            log.info("VERDICT: PASS - usable as a localization target at this distance")
        else:
            log.warn("VERDICT: MARGINAL/FAIL - use a wider target, a slower lidar spin "
                     "(more points per turn) or keep this target for shorter ranges")


def main(args=None):
    rclpy.init(args=args)
    node = TargetProbe()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
