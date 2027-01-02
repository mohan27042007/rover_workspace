"""Removes the D435i gyro's bias before the EKF uses it.

A MEMS gyro reads a small rate even when still (the D435i's BMI055: a few mrad/s).
Integrated over a 2-minute run that alone turns the rover's idea of "straight ahead"
by 10-20 degrees. This node measures the bias whenever the wheels say the rover is
standing still (lock-in in the starting zone, the digging stop) and subtracts it.

  in:  /camera/camera/gyro/sample   (raw, camera_gyro_optical_frame)
       /odom                        (wheel odometry: tells when the rover is still)
  out: /imu/gyro                    (bias removed, covariance filled in; the mean of the
                                     samples since the last one, at publish_rate = 50 Hz:
                                     the EKF runs at 30 Hz, and 200 messages/s in every
                                     Python node that reads it overloaded a Pi 4 (sim with
                                     Pi-sized CPU caps, 2027-01-01))
       /imu/gyro_ready              (latched Bool: true once the bias is measured)
"""
import subprocess
import time
from collections import deque

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool


class GyroBias(Node):
    def __init__(self):
        super().__init__('gyro_bias')
        self.still_after = float(self.declare_parameter('still_after', 0.7).value)   # s
        self.need = int(self.declare_parameter('samples_needed', 400).value)         # 2 s at 200 Hz
        self.window = int(self.declare_parameter('window', 4000).value)              # 20 s
        self.var = float(self.declare_parameter('rate_variance', 4e-4).value)
        # a still rover's gyro reads only its bias (a few mrad/s) + noise: never count a
        # sample faster than this as "still" (turning on the spot is ~0.8 rad/s)
        self.quiet = float(self.declare_parameter('still_max_rate', 0.05).value)     # rad/s
        # odometry may arrive this much later than the gyro (a loaded Pi, the network)
        self.confirm = float(self.declare_parameter('odom_max_lag', 0.5).value)       # s
        self.pending = deque(maxlen=600)      # (arrival, w): waiting for odometry to confirm
        self.still_since = None               # arrival of the first "still" odometry
        self.period = 1.0 / float(self.declare_parameter('publish_rate', 50.0).value)   # s
        self.out_sum = np.zeros(3)
        self.out_n = 0
        self.t_out = None                    # stamp of the last /imu/gyro
        self.pub = self.create_publisher(Imu, '/imu/gyro', qos_profile_sensor_data)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.ready_pub = self.create_publisher(Bool, '/imu/gyro_ready', latched)
        self.ready_pub.publish(Bool(data=False))
        self.create_subscription(Imu, '/camera/camera/gyro/sample', self.on_gyro, qos_profile_sensor_data)
        # The accel too, averaged to accel_rate: tip_guard low-passes it anyway, and in
        # Python on a Pi 4 every message costs ~3 ms (tip_guard took 80 % of a core on
        # the raw 100 Hz). On the real rover this node runs on the camera Pi.
        self.a_period = 1.0 / float(self.declare_parameter('accel_rate', 25.0).value)
        self.a_sum = np.zeros(3)
        self.a_n = 0
        self.t_a = None
        self.accel_pub = self.create_publisher(Imu, '/imu/accel', qos_profile_sensor_data)
        self.create_subscription(Imu, '/camera/camera/accel/sample', self.on_accel, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', self.on_odom, 20)
        self.bias = np.zeros(3)
        self.sum = np.zeros(3)
        self.count = 0
        self.ready = False
        self.reported = None
        self.create_timer(5.0, self.report)
        # The D435i's motion part (USB HID) sometimes stops on the camera Pi while depth
        # and colour carry on ("iio_hid_sensor: Frames didn't arrive", 2027-01-02): no
        # gyro, no /imu/gyro. Restarting the realsense node brings it back; the camera
        # launch respawns it 3 s after it exits. 0 = off (the sim, the brain).
        self.watchdog = float(self.declare_parameter('camera_watchdog', 0.0).value)   # s
        self.t_raw = None                    # arrival of the last raw gyro sample
        self.t_kick = -1e9
        if self.watchdog > 0.0:
            self.t_raw = time.monotonic()    # give the camera time to start
            self.create_timer(1.0, self.check_camera)
        self.get_logger().info('measuring the gyro bias whenever the wheels stand still')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_odom(self, msg):
        """A gyro sample counts toward the bias only if "still" odometry keeps coming for
        odom_max_lag after the sample came in. Odometry can arrive late (a loaded Pi);
        counting each sample as soon as it came put the first part of every turn on the
        spot into the bias (0.005 rad/s, 20 deg of heading in 75 s; sim with Pi-sized
        CPU caps, 2027-01-01). Arrival times on this Pi's own clock: no need for the
        camera Pi's clock to match."""
        t = msg.twist.twist
        now = self.now()
        still = abs(t.linear.x) < 0.005 and abs(t.angular.z) < 0.01
        if not still:
            self.still_since = None
            self.pending.clear()                 # the last odom_max_lag may be motion
            return
        if self.still_since is None:
            self.still_since = now
        while self.pending and self.pending[0][0] <= now - self.confirm:
            ta, w = self.pending.popleft()
            if ta - self.still_since >= self.still_after:
                self.add_still(w)

    def add_still(self, w):
        if np.abs(w - self.bias).max() > self.quiet and (self.ready or np.abs(w).max() > self.quiet):
            return                               # moving after all
        if self.count >= self.window:            # keep a running window
            self.sum *= (self.window - 1) / self.window
            self.count = self.window - 1
        self.sum += w
        self.count += 1
        if self.count >= self.need:
            self.bias = self.sum / self.count
            if not self.ready:
                self.ready = True
                self.ready_pub.publish(Bool(data=True))
                self.get_logger().info('gyro bias measured: %+.4f %+.4f %+.4f rad/s (ready)'
                                       % tuple(self.bias))

    def check_camera(self):
        now = time.monotonic()
        if now - self.t_raw < self.watchdog or now - self.t_kick < 30.0:
            return
        self.t_kick = now
        self.t_raw = now                     # wait for the restart before judging again
        r = subprocess.run(['pkill', '-TERM', '-f', '^[^ ]*/realsense2_camera_node( |$)'],
                           capture_output=True)
        self.get_logger().error('no D435i gyro for %.0f s: restarting the realsense node (%s)'
                                % (self.watchdog, 'sent' if r.returncode == 0 else 'not running'))

    def on_gyro(self, msg):
        self.t_raw = time.monotonic()
        w = np.array([msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z])
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.still_since is not None:
            self.pending.append((self.now(), w))  # counted once odometry confirms (on_odom)
        self.out_sum += w - self.bias
        self.out_n += 1
        if self.t_out is not None and 0.0 <= t - self.t_out < self.period * 0.95:
            return
        self.t_out = t
        w = self.out_sum / self.out_n
        self.out_sum[:] = 0.0
        self.out_n = 0
        msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z = (float(v) for v in w)
        msg.angular_velocity_covariance = [self.var, 0.0, 0.0, 0.0, self.var, 0.0, 0.0, 0.0, self.var]
        msg.orientation_covariance[0] = -1.0          # no orientation in this message
        self.pub.publish(msg)

    def on_accel(self, msg):
        a = msg.linear_acceleration
        self.a_sum += (a.x, a.y, a.z)
        self.a_n += 1
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.t_a is not None and 0.0 <= t - self.t_a < self.a_period * 0.95:
            return
        self.t_a = t
        a.x, a.y, a.z = (float(v) for v in self.a_sum / self.a_n)
        self.a_sum[:] = 0.0
        self.a_n = 0
        self.accel_pub.publish(msg)

    def report(self):
        if self.ready and (self.reported is None or np.abs(self.bias - self.reported).max() > 2e-4):
            self.reported = self.bias.copy()
            self.get_logger().info('gyro bias now %+.4f %+.4f %+.4f rad/s (%d still samples)'
                                   % (*self.bias, self.count))


def main():
    rclpy.init()
    node = GyroBias()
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
