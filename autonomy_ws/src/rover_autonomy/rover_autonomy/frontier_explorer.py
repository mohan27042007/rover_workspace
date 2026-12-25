#!/usr/bin/env python3
"""
frontier_explorer  -  fully autonomous exploration on top of slam_toolbox + Nav2.

Loop:
  1. Read /map, find "frontiers" (free cells next to unknown space), cluster them.
  2. Pick the best cluster (close + large), send it to Nav2 (NavigateToPose).
  3. While driving, if that frontier has already been revealed -> cancel and pick the next.
  4. Failed / unreachable / stuck goals are blacklisted.
  5. When no frontiers remain: save the map (optional) and drive back to the start.

Frontiers are published as markers on /explore/frontiers for RViz.
"""
import math
import os

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from rcl_interfaces.msg import ParameterDescriptor
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, Point
from nav_msgs.msg import OccupancyGrid
from nav2_msgs.action import NavigateToPose
from visualization_msgs.msg import Marker, MarkerArray
import tf2_ros

try:
    from slam_toolbox.srv import SerializePoseGraph, SaveMap
    from std_msgs.msg import String
    HAVE_SLAM_SRV = True
except ImportError:
    HAVE_SLAM_SRV = False


class FrontierExplorer(Node):
    def __init__(self):
        super().__init__('frontier_explorer')
        dyn = ParameterDescriptor(dynamic_typing=True)

        def p(name, default):
            return self.declare_parameter(name, default, dyn).value

        self.global_frame = str(p('global_frame', 'map'))
        self.robot_frame = str(p('robot_base_frame', 'base_link'))
        self.min_frontier_size = int(p('min_frontier_size', 8))      # cells
        self.min_goal_dist = float(p('min_goal_distance', 0.4))      # m
        self.size_weight = float(p('size_weight', 0.5))              # bigger frontier = better
        self.blacklist_radius = float(p('blacklist_radius', 0.5))    # m
        self.stuck_timeout = float(p('stuck_timeout', 25.0))         # s without progress
        self.goal_timeout = float(p('goal_timeout', 120.0))          # s per goal max
        self.free_thresh = int(p('free_threshold', 25))
        self.return_to_start = bool(p('return_to_start', True))
        self.save_map_path = str(p('save_map_path', '~/maps/explored_map'))
        self.empty_checks_to_finish = int(p('empty_checks_to_finish', 4))

        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, 'map', self.map_cb, qos)
        self.marker_pub = self.create_publisher(MarkerArray, 'explore/frontiers', 1)

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')

        self.map = None
        self.grid = None
        self.start_pose = None
        self.blacklist = []
        self.navigating = False
        self.goal_handle = None
        self.goal_xy = None
        self.goal_seq = 0
        self.goal_start = None
        self.progress_pose = None
        self.progress_time = None
        self.cancel_reason = None
        self.empty_checks = 0
        self.finished = False
        self.returning = False

        self.create_timer(1.0, self.tick)
        self.get_logger().info("Frontier explorer started, waiting for map + Nav2...")

    # ------------------------------------------------------------------ inputs
    def map_cb(self, msg):
        self.map = msg
        self.grid = np.array(msg.data, dtype=np.int16).reshape(msg.info.height, msg.info.width)

    def robot_pose(self):
        try:
            t = self.tf_buffer.lookup_transform(self.global_frame, self.robot_frame,
                                                rclpy.time.Time(),
                                                timeout=Duration(seconds=0.2))
            return t.transform.translation.x, t.transform.translation.y
        except Exception:
            return None

    # ------------------------------------------------------------------ frontiers
    def cell_to_world(self, row, col):
        info = self.map.info
        return (info.origin.position.x + (col + 0.5) * info.resolution,
                info.origin.position.y + (row + 0.5) * info.resolution)

    def world_to_cell(self, x, y):
        info = self.map.info
        col = int((x - info.origin.position.x) / info.resolution)
        row = int((y - info.origin.position.y) / info.resolution)
        return row, col

    def find_frontiers(self):
        g = self.grid
        free = (g >= 0) & (g <= self.free_thresh)
        unknown = g == -1
        near_unknown = np.zeros_like(unknown)
        near_unknown[1:, :] |= unknown[:-1, :]
        near_unknown[:-1, :] |= unknown[1:, :]
        near_unknown[:, 1:] |= unknown[:, :-1]
        near_unknown[:, :-1] |= unknown[:, 1:]
        frontier = free & near_unknown

        rows, cols = np.nonzero(frontier)
        cells = set(zip(rows.tolist(), cols.tolist()))
        clusters = []
        while cells:
            seed = cells.pop()
            stack, cluster = [seed], [seed]
            while stack:
                r, c = stack.pop()
                for dr in (-1, 0, 1):
                    for dc in (-1, 0, 1):
                        n = (r + dr, c + dc)
                        if n in cells:
                            cells.remove(n)
                            stack.append(n)
                            cluster.append(n)
            if len(cluster) >= self.min_frontier_size:
                clusters.append(cluster)

        result = []
        for cl in clusters:
            arr = np.array(cl, dtype=np.float64)
            centroid = arr.mean(axis=0)
            idx = int(np.argmin(((arr - centroid) ** 2).sum(axis=1)))
            r, c = int(arr[idx][0]), int(arr[idx][1])
            x, y = self.cell_to_world(r, c)
            result.append((x, y, len(cl)))
        return result

    def frontier_still_open(self, x, y, radius_cells=4):
        """True if unknown cells still exist around the goal point."""
        if self.grid is None:
            return True
        r, c = self.world_to_cell(x, y)
        h, w = self.grid.shape
        r0, r1 = max(0, r - radius_cells), min(h, r + radius_cells + 1)
        c0, c1 = max(0, c - radius_cells), min(w, c + radius_cells + 1)
        if r0 >= r1 or c0 >= c1:
            return True
        return bool((self.grid[r0:r1, c0:c1] == -1).any())

    def blacklisted(self, x, y):
        return any(math.hypot(x - bx, y - by) < self.blacklist_radius for bx, by in self.blacklist)

    def choose(self, frontiers, rx, ry):
        best, best_cost = None, float('inf')
        res = self.map.info.resolution
        for x, y, size in frontiers:
            if self.blacklisted(x, y):
                continue
            d = math.hypot(x - rx, y - ry)
            if d < self.min_goal_dist:
                continue
            cost = d - self.size_weight * size * res
            if cost < best_cost:
                best, best_cost = (x, y), cost
        return best

    def publish_markers(self, frontiers, chosen):
        arr = MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL
        arr.markers.append(clear)
        m = Marker()
        m.header.frame_id = self.global_frame
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns, m.id, m.type, m.action = 'frontiers', 0, Marker.SPHERE_LIST, Marker.ADD
        m.scale.x = m.scale.y = m.scale.z = 0.12
        m.color.r, m.color.g, m.color.b, m.color.a = 0.1, 0.6, 1.0, 0.9
        m.pose.orientation.w = 1.0
        for x, y, _ in frontiers:
            m.points.append(Point(x=x, y=y, z=0.05))
        arr.markers.append(m)
        if chosen:
            g = Marker()
            g.header = m.header
            g.ns, g.id, g.type, g.action = 'goal', 1, Marker.SPHERE, Marker.ADD
            g.pose.position.x, g.pose.position.y, g.pose.position.z = chosen[0], chosen[1], 0.1
            g.pose.orientation.w = 1.0
            g.scale.x = g.scale.y = g.scale.z = 0.25
            g.color.r, g.color.g, g.color.b, g.color.a = 0.1, 1.0, 0.2, 1.0
            arr.markers.append(g)
        self.marker_pub.publish(arr)

    # ------------------------------------------------------------------ main loop
    def tick(self):
        if self.finished or self.map is None:
            return
        if not self.nav.server_is_ready():
            self.get_logger().info("Waiting for Nav2 'navigate_to_pose'...", throttle_duration_sec=10.0)
            return
        pose = self.robot_pose()
        if pose is None:
            self.get_logger().warn("No map->base_link TF yet", throttle_duration_sec=10.0)
            return
        rx, ry = pose
        if self.start_pose is None:
            self.start_pose = (rx, ry)
        now = self.get_clock().now()

        if self.navigating:
            if self.returning:
                return
            if self.goal_handle is None:
                return  # waiting for accept/reject
            # progress watchdog
            if math.hypot(rx - self.progress_pose[0], ry - self.progress_pose[1]) > 0.2:
                self.progress_pose, self.progress_time = (rx, ry), now
            stuck = (now - self.progress_time).nanoseconds * 1e-9 > self.stuck_timeout
            too_long = (now - self.goal_start).nanoseconds * 1e-9 > self.goal_timeout
            if stuck or too_long:
                self.get_logger().warn("No progress -> blacklisting goal and moving on")
                self.blacklist.append(self.goal_xy)
                self.cancel('stuck')
            elif not self.frontier_still_open(*self.goal_xy):
                self.get_logger().info("Frontier revealed before arrival -> next one")
                self.cancel('explored')
            return

        frontiers = self.find_frontiers()
        target = self.choose(frontiers, rx, ry)
        self.publish_markers(frontiers, target)
        if target is None:
            self.empty_checks += 1
            self.get_logger().info(
                f"No reachable frontiers ({self.empty_checks}/{self.empty_checks_to_finish})")
            if self.empty_checks >= self.empty_checks_to_finish:
                self.finish()
            return
        self.empty_checks = 0
        self.send_goal(target, rx, ry)

    # ------------------------------------------------------------------ nav2 actions
    def send_goal(self, target, rx, ry, returning=False):
        x, y = target
        yaw = math.atan2(y - ry, x - rx)
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = self.global_frame
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = x
        goal.pose.pose.position.y = y
        goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(yaw / 2.0)

        self.goal_seq += 1
        seq = self.goal_seq
        self.navigating = True
        self.returning = returning
        self.goal_handle = None
        self.goal_xy = (x, y)
        self.cancel_reason = None
        self.goal_start = self.progress_time = self.get_clock().now()
        self.progress_pose = (rx, ry)
        self.get_logger().info(f"{'Returning to start' if returning else 'Exploring'} -> ({x:.2f}, {y:.2f})")
        fut = self.nav.send_goal_async(goal)
        fut.add_done_callback(lambda f: self.goal_response(f, seq))

    def goal_response(self, fut, seq):
        if seq != self.goal_seq:
            return
        gh = fut.result()
        if not gh.accepted:
            self.get_logger().warn("Goal rejected")
            self.blacklist.append(self.goal_xy)
            self.navigating = False
            return
        self.goal_handle = gh
        gh.get_result_async().add_done_callback(lambda f: self.goal_result(f, seq))

    def goal_result(self, fut, seq):
        if seq != self.goal_seq:
            return
        status = fut.result().status
        was_returning = self.returning
        self.navigating = False
        self.returning = False
        self.goal_handle = None
        if was_returning:
            self.get_logger().info("Back at start. Exploration finished.")
            return
        if status == GoalStatus.STATUS_SUCCEEDED:
            self.blacklist.append(self.goal_xy)  # don't come back to the same spot
        elif status == GoalStatus.STATUS_CANCELED:
            pass  # reason already handled
        else:
            self.get_logger().warn(f"Goal failed (status {status}) -> blacklisted")
            self.blacklist.append(self.goal_xy)

    def cancel(self, reason):
        self.cancel_reason = reason
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()

    # ------------------------------------------------------------------ done
    def finish(self):
        self.finished = True
        self.get_logger().info("=== Exploration complete ===")
        self.save_map()
        if self.return_to_start and self.start_pose is not None:
            pose = self.robot_pose()
            if pose:
                self.send_goal(self.start_pose, pose[0], pose[1], returning=True)

    def save_map(self):
        if not self.save_map_path:
            return
        if not HAVE_SLAM_SRV:
            self.get_logger().warn("slam_toolbox srv not importable, save the map manually")
            return
        path = os.path.expanduser(self.save_map_path)
        os.makedirs(os.path.dirname(path) or '.', exist_ok=True)
        ser = self.create_client(SerializePoseGraph, 'slam_toolbox/serialize_map')
        png = self.create_client(SaveMap, 'slam_toolbox/save_map')
        if ser.wait_for_service(timeout_sec=2.0):
            req = SerializePoseGraph.Request()
            req.filename = path
            ser.call_async(req)
            self.get_logger().info(f"Serialized pose-graph -> {path}.posegraph/.data")
        if png.wait_for_service(timeout_sec=2.0):
            req = SaveMap.Request()
            req.name = String(data=path)
            png.call_async(req)
            self.get_logger().info(f"Saved occupancy map -> {path}.pgm/.yaml")


def main():
    rclpy.init()
    node = FrontierExplorer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
