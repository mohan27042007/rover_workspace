"""Tip and stall guard: notices when the rover starts climbing a rock, drops a wheel into
a crater, or turns its wheels without turning, and marks the spot so Nav2 plans around it.

Why: localisation is start pose + wheels + gyro, so the rover's idea of where it is drifts.
When it is wrong by more than the gap to a rock, the rover drives into a rock it has
already mapped (the map is right, the rover is not where it thinks). Once the wheels are
on the rock they keep turning and the estimate keeps moving while the rover does not.
This guard stops that within a fraction of a second (the camera ground speed in the
EKF is what keeps the drift down).

  Tilt:  the D435i accelerometer's gravity direction, in base_link, compared with the one
         measured while standing still at the start. More than tilt_deg for hold_s = event.
  Stall: wheels say the rover is turning on the spot (|wz| > stall_wheel_rate) but the gyro
         says it is not (< stall_gyro_rate) for stall_s = event (a corner against a rock).
  Push:  wheels say the rover drives (|vx| > push_speed) but the camera's ground speed
         (rover_camera ground_flow) says it hardly moves, for push_s = event (pinned
         against a rock too tall to climb). Needs the camera to see sand texture; with no
         ground match this one cannot be told.

It also passes the wheel odometry on to the EKF (/odom/checked) with one fixed speed
variance (wheel_speed_variance, the ESP32 bridge's value, so the sim weighs wheels like
the real rover), and with the wheels made worthless while a push is going on, so the
spinning wheels do not carry the position estimate away.

  in:  /camera/camera/accel/sample  (sensor_msgs/Imu, any frame with a TF to base_link)
       /imu/gyro                    (bias removed, from gyro_bias)
       /odom                        (wheel odometry: motion + when the rover is still)
       /camera/ground_flow          (camera ground speed, base_link)
  out: /odom/checked       wheel odometry for the EKF (see above)
       /tip_guard/event    std_msgs/String "<tilt|stall> <forward|backward|spin_left|
                           spin_right|still> <tilt degrees>"   (travel_mission reacts)
       /tip_guard/hazards  PointCloud2 in map: every spot marked so far (hazard_layer in
                           both costmaps), re-sent at 1 Hz
       /tip_guard/ready    latched Bool: true once the level gravity direction is measured
       /tip_guard/tilt     Float32, degrees from level at 20 Hz (for tuning tilt_deg)
Where a spot is marked: ahead of the rover (driving forward), behind it (reversing), or
beside it on both sides of the tilt (turning on the spot); across the whole width, since
the IMU cannot tell a rock under the raised side from a crater under the lowered side.
"""
import math
from collections import deque

import numpy as np
import rclpy
from geometry_msgs.msg import TwistWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.serialization import deserialize_message
from rclpy.time import Time
from sensor_msgs.msg import Imu, PointCloud2, PointField
from std_msgs.msg import Bool, Float32, Header, String
from tf2_ros import Buffer, TransformListener


def quat_matrix(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


class TipGuard(Node):
    def __init__(self):
        super().__init__('tip_guard')
        p = lambda name, default: self.declare_parameter(name, default).value
        self.tilt_deg = float(p('tilt_deg', 10.0))
        self.clear_deg = float(p('clear_deg', 5.0))
        self.hold_s = float(p('hold_s', 0.3))
        self.tau = float(p('filter_tau', 0.15))            # s, accel low-pass
        self.stall_wheel = float(p('stall_wheel_rate', 0.3))
        self.stall_gyro = float(p('stall_gyro_rate', 0.05))
        self.stall_s = float(p('stall_s', 1.5))
        # straight-line stall: wheels above push_speed, camera ground speed below
        # push_ratio of that (and below push_abs), for push_s
        self.push_speed = float(p('push_speed', 0.08))
        self.push_ratio = float(p('push_ratio', 0.3))
        self.push_abs = float(p('push_abs', 0.04))
        self.push_s = float(p('push_s', 0.5))
        self.flow_max_age = float(p('flow_max_age', 0.3))
        # the wheel speed's variance handed to the EKF (the ESP32 bridge's own value, so
        # the sim and the real rover weigh wheels against the camera the same way)
        self.wheel_var = float(p('wheel_speed_variance', 0.01))
        self.still_var = float(p('still_speed_variance', 1e-4))   # wheels stopped
        self.still_after = float(p('still_after', 0.7))
        self.need = int(p('baseline_samples', 100))
        self.half_len = float(p('half_length', 0.37))
        self.half_wid = float(p('half_width', 0.39))
        self.mark_gap = float(p('mark_gap', 0.05))        # body edge -> mark
        self.mark_depth = float(p('mark_depth', 0.25))    # how far the mark reaches out

        self.event_pub = self.create_publisher(String, '/tip_guard/event', 10)
        self.cloud_pub = self.create_publisher(PointCloud2, '/tip_guard/hazards', 1)
        self.tilt_pub = self.create_publisher(Float32, '/tip_guard/tilt', 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.ready_pub = self.create_publisher(Bool, '/tip_guard/ready', latched)
        self.ready_pub.publish(Bool(data=False))
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        # /imu/accel = the D435i accel averaged to 25 Hz by gyro_bias (cheaper than 100 Hz)
        self.create_subscription(Imu, '/imu/accel', self.on_accel, qos_profile_sensor_data)
        # the gyro (50 Hz, the EKF wants all of it) only for the stall check (1.5 s) and
        # the turning correction: every gyro_every-th message is plenty, and a raw
        # subscription skips unpacking the rest (Python on a Pi 4: ~3 ms a message)
        self.gyro_every = max(1, int(p('gyro_every', 2)))
        self.gyro_n = 0
        self.create_subscription(Imu, '/imu/gyro', self.on_gyro_raw, qos_profile_sensor_data, raw=True)
        self.create_subscription(Odometry, '/odom', self.on_odom, 20)
        self.create_subscription(TwistWithCovarianceStamped, '/camera/ground_flow', self.on_flow, 20)
        self.odom_pub = self.create_publisher(Odometry, '/odom/checked', 20)
        self.create_timer(1.0, self.publish_hazards)

        self.rot = {}                        # IMU frame -> rotation into base_link
        self.g = None                        # filtered unit gravity (base_link)
        self.t_acc = None
        self.level = None                    # unit gravity when level
        self.level_sum = np.zeros(3)
        self.level_n = 0
        self.still_since = None
        self.motion = deque()                # (t, vx, wz) from the wheels, last 1 s
        self.wheel_wz = 0.0
        self.vx = 0.0
        self.vx_prev = None
        self.ax_kin = 0.0                    # forward acceleration from the wheels
        self.yaw_rate = 0.0                  # from the gyro
        self.last_tilt_pub = 0.0
        self.flow = None                     # (t, vx, vy) camera ground speed
        self.push_since = None
        self.pushing = False
        self.tilt = 0.0
        self.over_since = None
        self.stall_since = None
        self.armed = True
        self.clear_since = None
        self.onset_motion = 'still'
        self.max_tilt = 0.0
        self.points = []                     # hazard points (x, y) in map
        self.create_timer(30.0, self.report)
        self.get_logger().info('waiting for the rover to stand still to measure "level"')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def rotation(self, frame):
        if frame not in self.rot:
            try:
                t = self.tf_buffer.lookup_transform('base_link', frame, Time())
            except Exception:
                return None
            self.rot[frame] = quat_matrix(t.transform.rotation)
        return self.rot[frame]

    # ---------- wheels ----------
    def on_odom(self, msg):
        t = self.now()
        vx, wz = msg.twist.twist.linear.x, msg.twist.twist.angular.z
        self.wheel_wz = wz
        # the rover's own speeding up / braking, from the wheel speed: the accelerometer
        # feels it exactly like a tilt (0.6 m/s^2 = 3.5 deg), so it is taken out
        if self.vx_prev is not None and t - self.vx_prev[0] >= 0.05:
            dvdt = (vx - self.vx_prev[1]) / (t - self.vx_prev[0])
            self.ax_kin += 0.5 * (dvdt - self.ax_kin)
            self.vx_prev = (t, vx)
        elif self.vx_prev is None:
            self.vx_prev = (t, vx)
        self.vx = vx
        self.check_push(t, vx)
        # wheel odometry on to the EKF with a fixed variance; while the camera says the
        # rover is not moving as the wheels claim, the wheels are not believed at all
        out = msg
        cov = [0.0] * 36
        if self.pushing:
            var = 1e3
        elif abs(vx) < 0.005 and abs(wz) < 0.01:
            # wheels stopped: the rover is (almost surely) standing still, so say so
            # firmly enough to outweigh any small camera bias adding up while it waits
            var = self.still_var
        else:
            var = self.wheel_var
        cov[0] = cov[7] = var
        cov[14] = cov[21] = cov[28] = cov[35] = 1e6
        out.twist.covariance = cov
        self.odom_pub.publish(out)
        self.motion.append((t, vx, wz))
        while self.motion and t - self.motion[0][0] > 1.0:
            self.motion.popleft()
        if abs(vx) < 0.005 and abs(wz) < 0.01:
            if self.still_since is None:
                self.still_since = t
        else:
            self.still_since = None

    def on_flow(self, msg):
        self.flow = (self.now(), msg.twist.twist.linear.x, msg.twist.twist.linear.y)

    def check_push(self, t, vx):
        """Wheels turning, ground not moving (camera): pushing against something."""
        f = self.flow
        fresh = f is not None and t - f[0] <= self.flow_max_age
        if abs(vx) > self.push_speed and fresh:
            ground = math.hypot(f[1], f[2])
            if ground < self.push_ratio * abs(vx) and ground < self.push_abs:
                if self.push_since is None:
                    self.push_since = t
                self.pushing = t - self.push_since >= 0.2
                if self.armed and t - self.push_since >= self.push_s:
                    self.fire('stall', 'forward' if vx > 0 else 'backward')
                return
        if not fresh and self.push_since is not None and abs(vx) > self.push_speed:
            return                           # no camera verdict: keep the last one
        self.push_since = None
        self.pushing = False

    def motion_kind(self):
        if not self.motion:
            return 'still'
        vx = float(np.mean([m[1] for m in self.motion]))
        wz = float(np.mean([m[2] for m in self.motion]))
        if abs(vx) > 0.03:
            return 'forward' if vx > 0 else 'backward'
        if abs(wz) > 0.1:
            return 'spin_left' if wz > 0 else 'spin_right'
        return 'still'

    def is_still(self):
        return self.still_since is not None and self.now() - self.still_since >= self.still_after

    # ---------- tilt ----------
    def on_accel(self, msg):
        R = self.rotation(msg.header.frame_id)
        if R is None:
            return
        a = R @ np.array([msg.linear_acceleration.x, msg.linear_acceleration.y,
                          msg.linear_acceleration.z])
        # minus the rover's own acceleration: forward (wheels) and sideways (turning)
        a = a - np.array([self.ax_kin, self.vx * self.yaw_rate, 0.0])
        n = np.linalg.norm(a)
        if n < 1.0:
            return
        a /= n
        t = self.now()
        if self.g is None:
            self.g = a
        else:
            k = min(1.0, max(0.0, t - self.t_acc) / self.tau) if self.t_acc is not None else 1.0
            self.g = self.g + k * (a - self.g)
            self.g /= np.linalg.norm(self.g)
        self.t_acc = t

        if self.is_still():
            # level = gravity while standing still; after the first measure only small
            # corrections, so a rover stuck tilted and still never becomes "level"
            if self.level is None or self.angle(self.g, self.level) < 2.0:
                self.level_sum += self.g
                self.level_n += 1
                if self.level is None and self.level_n >= self.need:
                    self.level = self.level_sum / np.linalg.norm(self.level_sum)
                    self.ready_pub.publish(Bool(data=True))
                    self.get_logger().info('level measured (ready); tilt alarm at %.0f deg'
                                           % self.tilt_deg)
                elif self.level is not None:
                    self.level = self.level_sum / np.linalg.norm(self.level_sum)
        if self.level is None:
            return

        self.tilt = self.angle(self.g, self.level)
        self.max_tilt = max(self.max_tilt, self.tilt)
        if t - self.last_tilt_pub >= 0.05:
            self.last_tilt_pub = t
            self.tilt_pub.publish(Float32(data=float(self.tilt)))
        if self.tilt > self.tilt_deg:
            if self.over_since is None:
                self.over_since = t
                self.onset_motion = self.motion_kind()
            elif self.armed and t - self.over_since >= self.hold_s:
                self.fire('tilt', self.onset_motion)
        else:
            self.over_since = None
        self.rearm(t)

    @staticmethod
    def angle(a, b):
        return math.degrees(math.acos(float(np.clip(np.dot(a, b), -1.0, 1.0))))

    # ---------- stall while turning ----------
    def on_gyro_raw(self, raw):
        self.gyro_n += 1
        if self.gyro_n % self.gyro_every == 0:
            self.on_gyro(deserialize_message(raw, Imu))

    def on_gyro(self, msg):
        if self.level is None:
            return
        R = self.rotation(msg.header.frame_id)
        if R is None:
            return
        w = R @ np.array([msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z])
        yaw_rate = float(np.dot(w, self.level))           # about "up"
        self.yaw_rate = yaw_rate
        t = self.now()
        if abs(self.wheel_wz) > self.stall_wheel and abs(yaw_rate) < self.stall_gyro:
            if self.stall_since is None:
                self.stall_since = t
            elif self.armed and t - self.stall_since >= self.stall_s:
                self.fire('stall', 'spin_left' if self.wheel_wz > 0 else 'spin_right')
        else:
            self.stall_since = None

    def rearm(self, t):
        if self.armed:
            return
        if self.tilt < self.clear_deg and self.stall_since is None:
            if self.clear_since is None:
                self.clear_since = t
            elif t - self.clear_since >= 0.5:
                self.armed = True
                self.get_logger().info('level again: guard re-armed')
        else:
            self.clear_since = None

    # ---------- event ----------
    def fire(self, kind, motion):
        self.armed = False
        self.clear_since = None
        self.over_since = None
        self.stall_since = None
        self.event_pub.publish(String(data=f'{kind} {motion} {self.tilt:.1f}'))
        added = self.mark(motion)
        self.get_logger().warn(f'{kind.upper()} while {motion} (tilt {self.tilt:.1f} deg): '
                               f'stop asked, {added} hazard points marked')

    def mark(self, motion):
        """Hazard points in map, in base_link first: a strip mark_depth deep beyond the
        body edge on the side the rover was moving toward (both sides of the tilt for a
        turn on the spot)."""
        try:
            t = self.tf_buffer.lookup_transform('map', 'base_link', Time())
        except Exception:
            self.get_logger().warn('no map -> base_link transform: nothing marked')
            return 0
        step = 0.04
        strips = []
        hl, hw = self.half_len + self.mark_gap, self.half_wid + self.mark_gap
        across = np.arange(-self.half_wid, self.half_wid + 1e-6, step)
        out = np.arange(0.0, self.mark_depth + 1e-6, step)
        if motion in ('forward', 'backward'):
            sign = 1.0 if motion == 'forward' else -1.0
            for d in out:
                strips += [(sign * (hl + d), v) for v in across]
        elif motion.startswith('spin') and self.g is not None:
            # the tilt's direction in the ground plane: the raised side (rock under it)
            # or the lowered side (crater) - unknown which, so both
            h = self.g - self.level
            if np.hypot(h[0], h[1]) < 1e-3:
                return 0
            ang = math.atan2(h[1], h[0])
            c, s = math.cos(ang), math.sin(ang)
            # distance from base_link to the body edge along that direction
            edge = min(hl / max(abs(c), 1e-6), hw / max(abs(s), 1e-6))
            half = np.arange(-0.2, 0.2 + 1e-6, step)
            for side in (1.0, -1.0):
                for d in out:
                    for v in half:
                        r = edge + d
                        strips.append((side * r * c - v * s, side * r * s + v * c))
        else:
            return 0
        tx, ty = t.transform.translation.x, t.transform.translation.y
        q = t.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        c, s = math.cos(yaw), math.sin(yaw)
        for u, v in strips:
            self.points.append((tx + c * u - s * v, ty + s * u + c * v))
        self.publish_hazards()
        return len(strips)

    def publish_hazards(self):
        h = Header(frame_id='map', stamp=self.get_clock().now().to_msg())
        pts = np.array([(x, y, 0.1) for x, y in self.points], dtype=np.float32).reshape(-1, 3)
        msg = PointCloud2(header=h, height=1, width=len(pts), is_dense=True, is_bigendian=False,
                          point_step=12, row_step=12 * len(pts),
                          fields=[PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32,
                                             count=1) for i, n in enumerate('xyz')])
        msg.data = pts.tobytes()
        self.cloud_pub.publish(msg)

    def report(self):
        if self.level is not None:
            self.get_logger().info(f'largest tilt in the last 30 s: {self.max_tilt:.1f} deg')
            self.max_tilt = 0.0


def main():
    rclpy.init()
    node = TipGuard()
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
