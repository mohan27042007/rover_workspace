"""Removes the D435i gyro's bias before the EKF uses it.

A MEMS gyro reads a small rate even when still (the D435i's BMI055: a few mrad/s).
Integrated over a 2-minute run that alone turns the rover's idea of "straight ahead"
by 10-20 degrees. This node measures the bias whenever the wheels say the rover is
standing still (lock-in in the starting zone, the digging stop) and subtracts it.

  in:  /camera/camera/gyro/sample   (raw, camera_gyro_optical_frame)
       /odom                        (wheel odometry: tells when the rover is still)
  out: /imu/gyro                    (same message, bias removed, covariance filled in)
       /imu/gyro_ready              (latched Bool: true once the bias is measured)
"""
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
        self.pub = self.create_publisher(Imu, '/imu/gyro', qos_profile_sensor_data)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.ready_pub = self.create_publisher(Bool, '/imu/gyro_ready', latched)
        self.ready_pub.publish(Bool(data=False))
        self.create_subscription(Imu, '/camera/camera/gyro/sample', self.on_gyro, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', self.on_odom, 20)
        self.bias = np.zeros(3)
        self.sum = np.zeros(3)
        self.count = 0
        self.still_since = None
        self.ready = False
        self.reported = None
        self.create_timer(5.0, self.report)
        self.get_logger().info('measuring the gyro bias whenever the wheels stand still')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_odom(self, msg):
        t = msg.twist.twist
        still = abs(t.linear.x) < 0.005 and abs(t.angular.z) < 0.01
        if not still:
            self.still_since = None
        elif self.still_since is None:
            self.still_since = self.now()

    def on_gyro(self, msg):
        w = np.array([msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z])
        if self.still_since is not None and self.now() - self.still_since >= self.still_after:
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
        w = w - self.bias
        msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z = (float(v) for v in w)
        msg.angular_velocity_covariance = [self.var, 0.0, 0.0, 0.0, self.var, 0.0, 0.0, 0.0, self.var]
        msg.orientation_covariance[0] = -1.0          # no orientation in this message
        self.pub.publish(msg)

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
