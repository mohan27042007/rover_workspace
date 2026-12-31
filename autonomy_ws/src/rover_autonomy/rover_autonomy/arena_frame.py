"""Arena frame for travel autonomy: "locks in" where the rover is in the arena.

Publishes
  TF  map -> odom       so that base_link sits at the start pose in the arena frame
                        (map = arena frame: origin bottom-left corner as the PDF draws
                        it, x along the 9 m side, y along the 5 m side)
  /map                  (latched) the arena outline for Nav2's global costmap: no-go
                        outside and in a thin band at the edge, then a cost falling to
                        0 at edge_soft_band from the edge, free in the middle.
                        Only the outline: no rocks or craters (the rover finds those).
  /arena/locked         (latched Bool) true once the start pose is set

The start pose comes from
  - the start_pose parameter [x, y, heading] (travel.launch.py start_pose:=x,y,yaw), or
  - RViz "2D Pose Estimate" (/initialpose), any time: this also corrects it later.

Odometry (EKF, odom -> base_link) carries on from there; map -> odom stays fixed.
"""
import math

import numpy as np
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from std_msgs.msg import Bool
from tf2_ros import Buffer, StaticTransformBroadcaster, TransformListener

OUTSIDE = 0.5      # metres of no-go map drawn around the arena


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class ArenaFrame(Node):
    def __init__(self):
        super().__init__('arena_frame')
        self.length = float(self.declare_parameter('length', 9.0).value)
        self.width = float(self.declare_parameter('width', 5.0).value)
        self.keepout = float(self.declare_parameter('edge_keepout', 0.10).value)
        self.res = float(self.declare_parameter('resolution', 0.05).value)
        self.hard_band = float(self.declare_parameter('edge_hard_band', 0.75).value)
        self.soft_band = float(self.declare_parameter('edge_soft_band', 1.2).value)
        self.soft_max = int(self.declare_parameter('edge_soft_max', 95).value)
        start = list(self.declare_parameter('start_pose', [0.0]).value)

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.map_pub = self.create_publisher(OccupancyGrid, '/map', latched)
        self.locked_pub = self.create_publisher(Bool, '/arena/locked', latched)
        self.tf_static = StaticTransformBroadcaster(self)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(PoseWithCovarianceStamped, '/initialpose', self.on_initialpose, 10)

        self.publish_map()
        self.locked_pub.publish(Bool(data=False))
        self.pending = None
        if len(start) == 3:
            self.pending = tuple(float(v) for v in start)
            self.get_logger().info('start pose x=%.2f y=%.2f heading %.0f deg: locking in as soon '
                                   'as odometry runs' % (start[0], start[1], math.degrees(start[2])))
        else:
            self.get_logger().info('no start pose yet: give one with RViz "2D Pose Estimate" '
                                   '(/initialpose) or start_pose:=x,y,yaw')
        self.create_timer(0.2, self.try_lock)

    def publish_map(self):
        m = OccupancyGrid()
        m.header.frame_id = 'map'
        m.header.stamp = self.get_clock().now().to_msg()
        m.info.resolution = self.res
        nx = int(round((self.length + 2 * OUTSIDE) / self.res))
        ny = int(round((self.width + 2 * OUTSIDE) / self.res))
        m.info.width, m.info.height = nx, ny
        m.info.origin.position.x = m.info.origin.position.y = -OUTSIDE
        m.info.origin.orientation.w = 1.0
        # distance of every cell centre to the nearest arena edge (negative = outside)
        xs = -OUTSIDE + (np.arange(nx) + 0.5) * self.res
        ys = -OUTSIDE + (np.arange(ny) + 0.5) * self.res
        X, Y = np.meshgrid(xs, ys)
        d = np.minimum(np.minimum(X, self.length - X), np.minimum(Y, self.width - Y))
        # no-go within edge_keepout; near-no-go (not lethal) to hard_band; then a cost that
        # falls off to 0 at soft_band: the planner keeps away from the walls but can always
        # plan out of the band
        soft = np.clip((self.soft_band - d) / (self.soft_band - self.hard_band), 0.0, 1.0)
        grid = np.round(self.soft_max * soft).astype(np.int8)
        grid[d < self.keepout] = 100
        m.data = grid.ravel().tolist()
        self.map_pub.publish(m)
        self.get_logger().info(f'arena map {self.length} x {self.width} m on /map (edge no-go '
                               f'{self.keepout:.2f} m, kept away from up to {self.soft_band:.2f} m)')

    def on_initialpose(self, msg):
        p = msg.pose.pose
        if msg.header.frame_id not in ('map', ''):
            self.get_logger().warn(f'/initialpose in frame {msg.header.frame_id!r}: give it in map')
            return
        self.pending = (p.position.x, p.position.y, yaw_of(p.orientation))
        self.get_logger().info('new start pose from /initialpose: x=%.2f y=%.2f heading %.0f deg'
                               % (self.pending[0], self.pending[1], math.degrees(self.pending[2])))
        self.try_lock()

    def try_lock(self):
        if self.pending is None:
            return
        try:
            t = self.tf_buffer.lookup_transform('odom', 'base_link', Time())
        except Exception:
            return                      # odometry (EKF) not running yet
        ox, oy = t.transform.translation.x, t.transform.translation.y
        oyaw = yaw_of(t.transform.rotation)
        x, y, yaw = self.pending
        # map->odom = (map->base_link) * inverse(odom->base_link), in 2D
        a = yaw - oyaw
        tx = x - (math.cos(a) * ox - math.sin(a) * oy)
        ty = y - (math.sin(a) * ox + math.cos(a) * oy)
        out = TransformStamped()
        out.header.stamp = t.header.stamp
        out.header.frame_id = 'map'
        out.child_frame_id = 'odom'
        out.transform.translation.x, out.transform.translation.y = tx, ty
        out.transform.rotation.z, out.transform.rotation.w = math.sin(a / 2), math.cos(a / 2)
        self.tf_static.sendTransform(out)
        self.locked_pub.publish(Bool(data=True))
        self.get_logger().info('LOCKED IN: rover at x=%.2f y=%.2f heading %.0f deg in the arena'
                               % (x, y, math.degrees(yaw)))
        self.pending = None


def main():
    rclpy.init()
    node = ArenaFrame()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        try:
            node.destroy_node()
            rclpy.try_shutdown()
        except KeyboardInterrupt:
            pass


if __name__ == '__main__':
    main()
