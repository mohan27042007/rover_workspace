"""Scores a simulated travel-autonomy run like the judges would (checking only).

Watches the TRUE pose (/ground_truth/odom) against the TRUE rocks and craters of this
run (layout.yaml). Nothing here goes back to the rover.

  rock hit        the rover's body (tyres included) touches a rock         -30 each
  crater crossed  a wheel goes into a crater                               -30 each
  edge touch      the body crosses the arena edge (a wall ram for real)    -50 each
  travel          start -> excavation zone -> construction zone            +250

Prints a summary when /travel_mission/status says DONE or FAILED (and on Ctrl-C) and
writes judge.yaml next to layout.yaml.
"""
import math
import os

import rclpy
import yaml
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

from rover_sim import arena_spec as A

HALF_LEN, HALF_WID = 0.37, 0.39                    # body incl. tyres, around base_link
REAR_LEN, REAR_WID = 0.65, 0.22                     # the bucket part at the back (arm 15 deg, bucket out flat)
WHEELS = [(0.29, 0.335), (0.29, -0.335), (-0.29, 0.335), (-0.29, -0.335)]
WHEEL_IN = 0.05                                    # wheel centre this far inside = in it
REARM = 4.0                                        # s apart before a contact counts again


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class MissionJudge(Node):
    def __init__(self):
        super().__init__('mission_judge')
        path = os.path.expanduser(self.declare_parameter('layout_file', '').value)
        with open(path) as f:
            lay = yaml.safe_load(f)
        self.out = os.path.join(os.path.dirname(path), 'judge.yaml')
        self.rocks = lay.get('rocks', [])
        self.craters = lay.get('craters', [])
        self.touching = set()          # rocks/craters/edge in contact right now
        self.left_at = {}
        self.loc_err_max = 0.0
        self.loc_err = None
        self.events = []
        self.hits = self.crossed = self.edges = 0
        self.t0 = None
        self.t_exc = self.t_con = None
        self.status = 'running'
        self.finished = False
        self.last = None
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(Odometry, '/ground_truth/odom', self.on_pose, 20)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, '/travel_mission/status', self.on_status, latched)
        self.get_logger().info(f'judging {len(self.rocks)} rocks, {len(self.craters)} craters')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def event(self, text):
        t = 0.0 if self.t0 is None else self.now() - self.t0
        self.events.append(f'{t:6.1f} s  {text}')
        self.get_logger().warn(f'JUDGE: {text}')

    def contact(self, key, now_touching, text):
        """1 when a new contact starts. Leaving and touching again within REARM s (the
        rear wheel following the front one into the same crater) is the same contact."""
        t = self.now()
        if now_touching:
            if key not in self.touching:
                self.touching.add(key)
                if t - self.left_at.get(key, -1e9) > REARM:
                    self.event(text)
                    return 1
        elif key in self.touching:
            self.touching.discard(key)
            self.left_at[key] = t
        return 0

    def on_pose(self, msg):
        p = msg.pose.pose
        x, y, a = p.position.x, p.position.y, yaw_of(p.orientation)
        self.last = (x, y, a)
        try:
            e = self.tf_buffer.lookup_transform('map', 'base_link', Time()).transform
            err = math.hypot(e.translation.x - x, e.translation.y - y)
            yerr = math.degrees(math.remainder(yaw_of(e.rotation) - a, 2 * math.pi))
            self.loc_err = (err, yerr)
            self.loc_err_max = max(self.loc_err_max, err)
        except Exception:
            pass
        c, s = math.cos(a), math.sin(a)
        if self.t0 is None:
            self.t0 = self.now()
        for i, r in enumerate(self.rocks):
            dx, dy = r['x'] - x, r['y'] - y
            lx, ly = c * dx + s * dy, -s * dx + c * dy           # rock centre, rover frame
            gap = min(math.hypot(max(abs(lx) - HALF_LEN, 0.0), max(abs(ly) - HALF_WID, 0.0)),
                      math.hypot(max(lx, -REAR_LEN - lx, 0.0), max(abs(ly) - REAR_WID, 0.0)))
            self.hits += self.contact(('rock', i), gap < r['d'] / 2,
                                      f'ROCK HIT at ({r["x"]:.2f}, {r["y"]:.2f})')
        wheels = [(x + c * wx - s * wy, y + s * wx + c * wy) for wx, wy in WHEELS]
        for i, cr in enumerate(self.craters):
            inside = any(math.hypot(wx - cr['x'], wy - cr['y']) < cr['d'] / 2 - WHEEL_IN
                         for wx, wy in wheels)
            self.crossed += self.contact(('crater', i), inside,
                                         f'CRATER ENTERED at ({cr["x"]:.2f}, {cr["y"]:.2f})')
        corners = [(x + c * hx - s * hy, y + s * hx + c * hy)
                   for hx, hw in ((HALF_LEN, HALF_WID), (-HALF_LEN, HALF_WID), (-REAR_LEN, REAR_WID))
                   for hy in (hw, -hw)]
        out = any(not (0 <= cx <= A.LENGTH and 0 <= cy <= A.WIDTH) for cx, cy in corners)
        self.edges += self.contact('edge', out, f'ARENA EDGE crossed near ({x:.2f}, {y:.2f})')
        if self.t_exc is None and A.inside(A.ZONES['excavation'], x, y):
            self.t_exc = self.now() - self.t0
            self.event('reached the excavation zone')
        if self.t_exc is not None and self.t_con is None and A.inside(A.ZONES['construction'], x, y):
            self.t_con = self.now() - self.t0
            self.event('reached the construction zone')

    def on_status(self, msg):
        if msg.data.startswith(('DONE', 'FAILED')) and not self.finished:
            self.status = msg.data
            self.finish()

    def finish(self):
        self.finished = True
        travel = 250 if (self.t_exc is not None and self.t_con is not None) else 0
        score = travel - 30 * (self.hits + self.crossed) - 50 * self.edges
        result = {'status': self.status, 'rock_hits': self.hits, 'craters_crossed': self.crossed,
                  'edge_touches': self.edges,
                  'excavation_s': None if self.t_exc is None else round(self.t_exc, 1),
                  'construction_s': None if self.t_con is None else round(self.t_con, 1),
                  'score': score,
                  'final_true_pose': None if self.last is None else
                      [round(self.last[0], 3), round(self.last[1], 3), round(math.degrees(self.last[2]), 1)],
                  'localisation_error_m': {'max': round(self.loc_err_max, 3),
                                           'final': None if self.loc_err is None else round(self.loc_err[0], 3)},
                  'final_heading_error_deg': None if self.loc_err is None else round(self.loc_err[1], 1),
                  'events': self.events}
        with open(self.out, 'w') as f:
            yaml.safe_dump(result, f, sort_keys=False)
        self.get_logger().info(
            f'\n===== JUDGE =====\n  mission: {self.status}\n'
            f'  excavation zone after: {result["excavation_s"]} s, construction zone after: '
            f'{result["construction_s"]} s\n  rock hits {self.hits}, craters crossed {self.crossed}, '
            f'edge touches {self.edges}\n  travel autonomy score: {score} / 250\n'
            f'  true final pose (x, y, heading deg): {result["final_true_pose"]}\n'
            f'  rover\'s own position error: max {self.loc_err_max:.2f} m, at the end '
            f'{result["localisation_error_m"]["final"]} m / {result["final_heading_error_deg"]} deg\n'
            f'  (saved to {self.out})\n=================')


def main():
    rclpy.init()
    node = MissionJudge()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        try:
            if not node.finished:
                node.status = 'stopped before the end'
                node.finish()
            node.destroy_node()
            rclpy.try_shutdown()
        except KeyboardInterrupt:
            pass


if __name__ == '__main__':
    main()
