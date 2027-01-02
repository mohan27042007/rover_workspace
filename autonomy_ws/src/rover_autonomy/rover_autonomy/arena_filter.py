"""Keeps the walls out of navigation (competition rule): sensor data -> inside the arena only.

  /scan              -> /scan_arena               lidar: beams ending outside the arena,
                                                  or within inside_margin of its edge,
                                                  become "no return" (inf)
  /camera/obstacles  -> /camera/obstacles_arena   depth-camera points outside / at the
  /camera/drops      -> /camera/drops_arena       edge are dropped

Nav2's costmaps read only the *_arena topics, so the walls (and people, tables,
anything beyond them) can never become obstacles: you can show the judges this node.
Until the start pose is locked in (no map -> odom yet) everything passes unchanged.
"""
import math

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan, PointCloud2
from tf2_ros import Buffer, TransformListener


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class ArenaFilter(Node):
    def __init__(self):
        super().__init__('arena_filter')
        self.length = float(self.declare_parameter('length', 9.0).value)
        self.width = float(self.declare_parameter('width', 5.0).value)
        self.margin = float(self.declare_parameter('inside_margin', 0.15).value)
        # lidar beams ending on the rover itself (camera mount, frame: 0.14-0.29 m from the
        # real lidar, 2027-01-01) would mark the rover's own cells as obstacles
        self.body_x = float(self.declare_parameter('body_half_length', 0.37).value)
        self.body_y = float(self.declare_parameter('body_half_width', 0.39).value)
        self.body_rear = float(self.declare_parameter('body_rear_length', 0.65).value)  # bucket end
        self.body_rear_y = float(self.declare_parameter('body_rear_half_width', 0.22).value)
        self.body_x += float(self.declare_parameter('self_margin', 0.03).value)
        self.body_rear += float(self.get_parameter('self_margin').value)
        self.body_y += float(self.get_parameter('self_margin').value)
        self.body_rear_y += float(self.get_parameter('self_margin').value)
        self.self_removed = 0
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.scan_pub = self.create_publisher(LaserScan, '/scan_arena', qos_profile_sensor_data)
        self.cloud_pubs = {}
        for name in ('obstacles', 'drops'):
            pub = self.create_publisher(PointCloud2, f'/camera/{name}_arena', qos_profile_sensor_data)
            self.cloud_pubs[name] = pub
            self.create_subscription(PointCloud2, f'/camera/{name}',
                                     lambda m, p=pub: self.on_cloud(m, p), qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.removed = 0
        self.create_timer(30.0, self.report)
        self.get_logger().info(f'arena filter: keeping sensor points at least {self.margin:.2f} m '
                               f'inside the {self.length} x {self.width} m arena')

    def to_map(self, frame):
        """(cos, sin, tx, ty) of frame -> map, or None before the arena is locked in."""
        return self.to_frame('map', frame)

    def to_frame(self, target, frame):
        try:
            t = self.tf_buffer.lookup_transform(target, frame, Time())
        except Exception:
            return None
        a = yaw_of(t.transform.rotation)
        return math.cos(a), math.sin(a), t.transform.translation.x, t.transform.translation.y

    def inside(self, x, y):
        m = self.margin
        return (x >= m) & (x <= self.length - m) & (y >= m) & (y <= self.width - m)

    def on_scan(self, msg):
        r = np.asarray(msg.ranges, dtype=np.float32)
        a = msg.angle_min + msg.angle_increment * np.arange(len(r), dtype=np.float32)
        ok = np.isfinite(r)
        rr = np.where(ok, r, 0.0)
        lx, ly = rr * np.cos(a), rr * np.sin(a)
        body = self.to_frame('base_link', msg.header.frame_id)
        if body is not None:
            c, s, tx, ty = body
            bx, by = tx + c * lx - s * ly, ty + s * lx + c * ly
            own = ok & (((np.abs(bx) < self.body_x) & (np.abs(by) < self.body_y)) |
                    ((bx < 0) & (bx > -self.body_rear) & (np.abs(by) < self.body_rear_y)))
            self.self_removed += int(own.sum())
            r[own] = np.inf
            ok &= ~own
        tf = self.to_map(msg.header.frame_id)
        if tf is not None:
            c, s, tx, ty = tf
            mx, my = tx + c * lx - s * ly, ty + s * lx + c * ly
            bad = ok & ~self.inside(mx, my)
            self.removed += int(bad.sum())
            r[bad] = np.inf
        msg.ranges = r.tolist()
        self.scan_pub.publish(msg)

    def on_cloud(self, msg, pub):
        tf = self.to_map(msg.header.frame_id)
        n = msg.width * msg.height
        if tf is None or n == 0:
            pub.publish(msg)
            return
        off = {f.name: f.offset for f in msg.fields}
        raw = np.frombuffer(msg.data, dtype=np.uint8).reshape(n, msg.point_step)
        x = raw[:, off['x']:off['x'] + 4].copy().view('<f4').ravel()
        y = raw[:, off['y']:off['y'] + 4].copy().view('<f4').ravel()
        c, s, tx, ty = tf
        keep = self.inside(tx + c * x - s * y, ty + s * x + c * y)
        self.removed += int(n - keep.sum())
        kept = raw[keep]
        if pub is self.cloud_pubs['drops'] and len(kept) and msg.header.frame_id == 'base_link':
            kept = self.fill_craters(kept, off)
        msg.data = kept.tobytes()
        msg.height, msg.width = 1, int(kept.shape[0])
        msg.row_step = msg.point_step * msg.width
        pub.publish(msg)

    GROW_M = 0.08

    def fill_craters(self, pts, off):
        """The camera flags only ground more than drop_z (10 cm) below the floor: of a
        bowl-shaped crater just the deep middle. Grow every crater point GROW_M in six
        directions so the shallow outer ring of the crater is marked too. (The part
        hidden behind a crater's near rim is filled by depth_obstacles, which knows which
        ground the camera could not see; its fill points have z = -0.6 and are not grown:
        they reach the rim already. The copy of every point 30 cm back toward the rover
        that was here mapped 46 cm craters ~70 cm wide; sim 2027-01-01.)"""
        z = pts[:, off['z']:off['z'] + 4].copy().view('<f4').ravel()
        seen = pts[z > -0.5]
        x = seen[:, off['x']:off['x'] + 4].copy().view('<f4').ravel()
        y = seen[:, off['y']:off['y'] + 4].copy().view('<f4').ravel()
        grown = [pts]
        for a in np.arange(6) * (np.pi / 3):
            moved = seen.copy()
            moved[:, off['x']:off['x'] + 4] = (x + self.GROW_M * np.cos(a)).astype('<f4').view(np.uint8).reshape(-1, 4)
            moved[:, off['y']:off['y'] + 4] = (y + self.GROW_M * np.sin(a)).astype('<f4').view(np.uint8).reshape(-1, 4)
            grown.append(moved)
        return np.concatenate(grown)

    def report(self):
        if self.removed:
            self.get_logger().info(f'removed {self.removed} sensor points at/outside the arena edge '
                                   f'in the last 30 s')
        self.removed = 0
        if self.self_removed:
            self.get_logger().info(f'removed {self.self_removed} lidar points on the rover itself '
                                   f'in the last 30 s')
        self.self_removed = 0


def main():
    rclpy.init()
    node = ArenaFilter()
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
