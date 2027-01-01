"""Travel autonomy mission: start zone -> excavation zone -> construction zone, hands-free.

Started by travel.launch.py. Waits until
  1. the arena frame is locked in (/arena/locked, from arena_frame), and
  2. Nav2 is up,
then (autostart:=true, or after "ros2 service call /travel_mission/start std_srvs/srv/Trigger")
  - turns once slowly on the spot (look_around) so the camera has seen all round
  - drives into the excavation zone, stopping facing back toward the start
    (the rear bucket points into the zone)
  - "digs" (waits dig_seconds: stand-in until excavation is automated)
  - drives to a dump pose beside the berm target in the construction zone
Rocks and craters are found by the sensors on the way (nothing is pre-programmed). Each
stopping spot is chosen from a list of candidates against the rover's own global costmap
(what it has found so far): only spots where the whole body + spot_margin is clear, the
cheapest first; the spot is re-checked while driving and swapped if it turns out blocked.

Status on /travel_mission/status (latched String): WAITING_LOCK, WAITING_GYRO, WAITING_NAV2,
WAITING_START, LOOK_AROUND, TO_EXCAVATION, DIGGING, TO_CONSTRUCTION, DONE ..., FAILED ...
Ctrl-C cancels the drive and the rover stops.
"""
import math
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def in_zone(x, y, zone, inset=0.0):
    """Rover centre inside the zone, at least `inset` from its sides."""
    return (zone[0] + inset <= x <= zone[2] - inset) and (zone[1] + inset <= y <= zone[3] - inset)


class TravelMission(BasicNavigator):
    def __init__(self):
        super().__init__(node_name='travel_mission')
        p = lambda name, default: self.declare_parameter(name, default).value
        self.start_zone = list(p('start_zone', [0.0, 3.0, 2.0, 5.0]))
        self.construction_zone = list(p('construction_zone', [0.0, 0.0, 2.0, 1.5]))
        self.excavation_zone = list(p('excavation_zone', [7.5, 0.0, 9.0, 5.0]))
        depths = list(p('excavation_depths', [0.7, 0.5]))
        y_lo, y_hi = list(p('excavation_y_range', [0.75, 4.25]))
        y_step = float(p('excavation_y_step', 0.25))
        ys = np.arange(y_lo, y_hi + 1e-6, y_step)
        self.excavation_spots = [(self.excavation_zone[0] + d, float(y), math.pi)
                                 for d in depths for y in ys]
        # arrival counts with the centre this far inside a zone (covers position error)
        self.zone_inset = float(p('zone_inset', 0.15))
        flat = list(p('dump_poses', [1.0, 1.1, 1.5708, 1.65, 0.8, 0.0]))
        self.dump_poses = [tuple(flat[i:i + 3]) for i in range(0, len(flat) - 2, 3)]
        self.spot_margin = float(p('spot_margin', 0.15))
        self.look_around = bool(p('look_around', True))
        self.look_back = float(p('look_back', 0.6))
        # the rover's body around base_link (tyres included)
        self.half_len = float(p('half_length', 0.37))
        self.half_wid = float(p('half_width', 0.39))
        self.dig_seconds = float(p('dig_seconds', 5.0))
        self.goal_timeout = float(p('goal_timeout', 200.0))
        self.run_timeout = float(p('run_timeout', 540.0))
        self.autostart = bool(p('autostart', True))

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status_pub = self.create_publisher(String, '/travel_mission/status', latched)
        self.locked = False
        self.create_subscription(Bool, '/arena/locked', self._on_locked, latched)
        self.gyro_ready = False
        self.create_subscription(Bool, '/imu/gyro_ready', self._on_gyro_ready, latched)
        self.start_asked = False
        self.create_service(Trigger, '/travel_mission/start', self._on_start)
        self.costmap = None
        self.create_subscription(OccupancyGrid, '/global_costmap/costmap', self._on_costmap,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        # tip_guard: the rover tipped (rock / crater) or stalled turning -> stop, back off
        # the way it came, then plan again (tip_guard has marked the spot in the costmaps)
        self.back_off_dist = float(p('back_off_dist', 0.35))
        self.back_off_turn = float(p('back_off_turn', 0.35))
        self.hazard_event = None
        self.hazards = 0
        self.create_subscription(String, '/tip_guard/event', self._on_hazard, 10)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.t_start = None

    # ---------- small helpers ----------
    def report(self, text):
        self.status_pub.publish(String(data=text))
        self.info(f'[mission] {text}')

    def _on_locked(self, msg):
        self.locked = msg.data

    def _on_costmap(self, msg):
        self.costmap = msg

    def _on_gyro_ready(self, msg):
        self.gyro_ready = msg.data

    def _on_hazard(self, msg):
        if self.hazard_event is None:
            self.hazard_event = msg.data

    def back_off(self, label):
        """Stop, then undo the last bit of motion the way the rover came (the ground it
        just covered is the one place it knows is clear behind it): reverse after driving
        forward, forward after reversing, turn back after turning on the spot."""
        event = self.hazard_event
        parts = event.split()
        kind, motion = (parts + ['?', 'still'])[:2]
        self.hazards += 1
        self.warn(f'[mission] {label}: {kind} while {motion} ({event}), stopping and backing off '
                  f'(hazard {self.hazards})')
        self.cancelTask()
        self.sleep(0.5)
        started = False
        if motion == 'forward':
            started = self.backup(backup_dist=self.back_off_dist, backup_speed=0.1, time_allowance=10)
        elif motion == 'backward':
            started = self.driveOnHeading(dist=self.back_off_dist, speed=0.1, time_allowance=10)
        elif motion in ('spin_left', 'spin_right'):
            turn = -self.back_off_turn if motion == 'spin_left' else self.back_off_turn
            started = self.spin(spin_dist=turn, time_allowance=10)
        if started:
            while rclpy.ok() and not self.isTaskComplete():
                pass
            if self.getResult() != TaskResult.SUCCEEDED:
                self.warn(f'[mission] {label}: the back-off stopped early ({self.getResult()})')
        self.sleep(1.0)                      # the costmaps take in the new mark
        self.hazard_event = None

    def _on_start(self, request, response):
        self.start_asked = True
        response.success, response.message = True, 'travel mission starting'
        return response

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def sleep(self, seconds):
        end = self.now() + seconds
        while rclpy.ok() and self.now() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def pose(self):
        try:
            t = self.tf_buffer.lookup_transform('map', 'base_link', Time())
        except Exception:
            return None
        return t.transform.translation.x, t.transform.translation.y, yaw_of(t.transform.rotation)

    def goal(self, x, y, yaw):
        g = PoseStamped()
        g.header.frame_id = 'map'
        g.header.stamp = self.get_clock().now().to_msg()
        g.pose.position.x, g.pose.position.y = float(x), float(y)
        g.pose.orientation.z, g.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        return g

    def run_time_left(self):
        return self.run_timeout - (self.now() - self.t_start)

    # ---------- choosing a spot from the costmap ----------
    def spot_cost(self, x, y, yaw):
        """None if the circle the rover sweeps turning on the spot at (x, y) (half the
        body's diagonal) + spot_margin touches anything the rover has found (lethal in
        the global costmap) or leaves the map, else the mean cost (0..1) under the body
        + spot_margin at heading yaw: lower = farther from rocks, craters and walls."""
        m = self.costmap
        if m is None:
            return 0.0
        info = m.info
        grid = np.asarray(m.data, dtype=np.int16).reshape(info.height, info.width)
        r = info.resolution
        hl, hw = self.half_len + self.spot_margin, self.half_wid + self.spot_margin
        u, v = np.meshgrid(np.arange(-hl, hl + 1e-6, r / 2), np.arange(-hw, hw + 1e-6, r / 2))
        c, s_ = math.cos(yaw), math.sin(yaw)
        px, py = x + c * u - s_ * v, y + s_ * u + c * v
        i = np.floor((px - info.origin.position.x) / r).astype(int)
        j = np.floor((py - info.origin.position.y) / r).astype(int)
        if i.min() < 0 or j.min() < 0 or i.max() >= info.width or j.max() >= info.height:
            return None
        # the turning circle: the rover turns on the spot when it arrives and leaves
        rad = math.hypot(self.half_len, self.half_wid) + self.spot_margin
        ii = np.arange(int((x - rad - info.origin.position.x) / r), int((x + rad - info.origin.position.x) / r) + 1)
        jj = np.arange(int((y - rad - info.origin.position.y) / r), int((y + rad - info.origin.position.y) / r) + 1)
        if ii.min() < 0 or jj.min() < 0 or ii.max() >= info.width or jj.max() >= info.height:
            return None
        I, J = np.meshgrid(ii, jj)
        cx = info.origin.position.x + (I + 0.5) * r
        cy = info.origin.position.y + (J + 0.5) * r
        disc = np.hypot(cx - x, cy - y) <= rad
        if (grid[J[disc], I[disc]] >= 100).any():
            return None
        return float(np.clip(grid[j, i], 0, 100).mean()) / 100.0

    def pick_spot(self, spots, failures):
        """The clear spot with the lowest cost + drive length + earlier failures."""
        here = self.pose()
        best, best_score = None, None
        for k, (x, y, yaw) in enumerate(spots):
            cost = self.spot_cost(x, y, yaw)
            if cost is None:
                continue
            dist = 0.0 if here is None else math.hypot(x - here[0], y - here[1])
            score = 3.0 * cost + 0.1 * dist + 1.0 * failures.get(k, 0) + 0.01 * k
            if best_score is None or score < best_score:
                best, best_score = k, score
        return best

    def drive(self, spot, label, cap=None):
        """One Nav2 goal. 'ok' when Nav2 reports success, 'blocked' when the spot turned
        out to be blocked on the way (cancelled), 'hazard' when tip_guard stopped it (the
        rover has backed off), else 'failed'."""
        x, y, yaw = spot
        limit = min(self.goal_timeout, self.run_time_left())
        if cap is not None:
            limit = min(limit, cap)
        if limit <= 0:
            return 'failed'
        self.info(f'[mission] {label}: goal x={x:.2f} y={y:.2f} heading {math.degrees(yaw):.0f} deg')
        self.hazard_event = None             # one from while standing still is stale
        if not self.goToPose(self.goal(x, y, yaw)):
            self.warn('[mission] Nav2 refused the goal')
            return 'failed'
        t0 = last_check = self.now()
        while rclpy.ok() and not self.isTaskComplete():
            if self.hazard_event is not None:
                self.back_off(label)
                return 'hazard'
            now = self.now()
            if now - t0 > limit:
                self.warn(f'[mission] {label}: no arrival in {limit:.0f} s, cancelling')
                self.cancelTask()
                return 'failed'
            if now - last_check > 1.0:
                last_check = now
                if self.spot_cost(x, y, yaw) is None:
                    self.warn(f'[mission] {label}: the spot is blocked (found on the way), '
                              'choosing another')
                    self.cancelTask()
                    return 'blocked'
        if self.hazard_event is not None:    # came in as the task ended
            self.back_off(label)
            return 'hazard'
        result = self.getResult()
        if result != TaskResult.SUCCEEDED:
            self.warn(f'[mission] {label}: Nav2 result {result}')
        return 'ok' if result == TaskResult.SUCCEEDED else 'failed'

    def go_to_one_of(self, spots, label, arrived, budget=None):
        """Drive to the best clear spot until one is reached, the rover is found to have
        arrived anyway (what scores is being in the zone, not Nav2's verdict), or the
        run time is up. Each failure counts against that spot; a spot found blocked is
        skipped by the costmap check for as long as it stays blocked."""
        failures = {}
        t_end = None if budget is None else self.now() + budget
        while rclpy.ok() and self.run_time_left() > 0 and (t_end is None or self.now() < t_end):
            rclpy.spin_once(self, timeout_sec=0.05)          # fresh costmap
            k = self.pick_spot(spots, failures)
            if k is None:
                self.warn(f'[mission] {label}: no clear spot in the costmap, waiting 2 s')
                self.sleep(2.0)
                continue
            outcome = self.drive(spots[k], label, None if t_end is None else t_end - self.now())
            p = self.pose()
            if outcome == 'ok' or (p is not None and arrived(p[0], p[1])):
                return True
            if outcome == 'failed':
                failures[k] = failures.get(k, 0) + 1
        return False

    # ---------- the mission ----------
    def run(self):
        self.report('WAITING_LOCK')
        while rclpy.ok() and not (self.locked and self.pose() is not None):
            rclpy.spin_once(self, timeout_sec=0.1)
        x, y, yaw = self.pose()
        if not in_zone(x, y, self.start_zone):
            self.warn(f'[mission] the locked-in pose ({x:.2f}, {y:.2f}) is not inside the starting zone')

        self.report('WAITING_GYRO (keep the rover still: measuring the gyro bias)')
        while rclpy.ok() and not self.gyro_ready:
            rclpy.spin_once(self, timeout_sec=0.1)

        self.report('WAITING_NAV2')
        self.waitUntilNav2Active(navigator='bt_navigator', localizer='bt_navigator')

        if not self.autostart:
            self.report('WAITING_START (ros2 service call /travel_mission/start std_srvs/srv/Trigger)')
            while rclpy.ok() and not self.start_asked:
                rclpy.spin_once(self, timeout_sec=0.1)
        self.t_start = self.now()
        wall_start = time.monotonic()

        # 0. one slow turn on the spot: the camera (front only) sees all round the start
        if self.look_around:
            self.report('LOOK_AROUND')
            if self.spin(spin_dist=2 * math.pi, time_allowance=40):
                while rclpy.ok() and not self.isTaskComplete() and self.hazard_event is None:
                    pass
                if self.hazard_event is not None:
                    self.back_off('look-around')
                elif self.getResult() != TaskResult.SUCCEEDED:
                    self.warn('[mission] the look-around turn stopped early (something close)')

        # 1. start -> excavation zone, facing back toward the start (bucket into the zone).
        # First stop look_back short of the zone facing into it, so the camera maps the
        # zone (shallow craters show only from close by) before a spot inside is chosen.
        self.report('TO_EXCAVATION')
        if self.look_back > 0:
            ys = sorted({s[1] for s in self.excavation_spots})
            edge = [(self.excavation_zone[0] - self.look_back, y, 0.0) for y in ys]
            if self.go_to_one_of(edge, 'to the excavation zone edge (looking in)',
                                 lambda px, py: False, budget=120.0):
                self.sleep(2.0)
        self.go_to_one_of(self.excavation_spots, 'to excavation',
                          lambda px, py: in_zone(px, py, self.excavation_zone, self.zone_inset))
        px, py, _ = self.pose()
        if not in_zone(px, py, self.excavation_zone, self.zone_inset):
            return self.report(f'FAILED: did not reach the excavation zone (rover at {px:.2f}, {py:.2f})')
        t_exc = self.now() - self.t_start
        self.info(f'[mission] in the excavation zone after {t_exc:.0f} s at ({px:.2f}, {py:.2f})')

        # 2. dig (stand-in)
        self.report('DIGGING')
        self.sleep(self.dig_seconds)

        # 3. excavation -> construction zone, rear to the berm
        self.report('TO_CONSTRUCTION')
        def at_berm(px, py):
            return (in_zone(px, py, self.construction_zone, self.zone_inset)
                    or min(math.hypot(px - dx, py - dy) for dx, dy, _ in self.dump_poses) < 0.3)
        self.go_to_one_of(self.dump_poses, 'to construction', at_berm)
        px, py, _ = self.pose()
        if not at_berm(px, py):
            return self.report(f'FAILED: did not reach the construction zone (rover at {px:.2f}, {py:.2f})')
        total = self.now() - self.t_start
        self.report(f'DONE: excavation zone after {t_exc:.0f} s, construction zone after {total:.0f} s '
                    f'(rover at {px:.2f}, {py:.2f}; {time.monotonic() - wall_start:.0f} s wall clock)')


def main():
    rclpy.init()
    node = TravelMission()
    try:
        node.run()
        while rclpy.ok():                      # keep the latched status alive
            rclpy.spin_once(node, timeout_sec=0.5)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        try:
            node.cancelTask()
        except Exception:
            pass
    finally:
        try:
            node.destroy_node()
            rclpy.try_shutdown()
        except KeyboardInterrupt:
            pass


if __name__ == '__main__':
    main()
