#!/usr/bin/env python3
"""
esp32_bridge  -  ROS 2 <-> ESP32 serial bridge for a skid-steer rover.

Subscribes:  /cmd_vel (geometry_msgs/Twist)  -> sends "V <left_mps> <right_mps>" to ESP32
Publishes:   /odom (nav_msgs/Odometry) + TF odom->base_link   (only when use_encoders:=true)

Sharing the ESP32 with the Rover Control app (only one program can open the USB port):
  /esp32/rx (String)   the lines the ESP32 sends (J arm/bucket, READY, CFG; E encoders only
                       every 5th, 10 Hz: enough for the app, /odom adds up all 50 Hz, published at 25 Hz)
  /esp32/tx (String)   lines from the app:
      A / B / O / K    arm and bucket: always passed on
      P / S            driving by hand: passed on only while the autonomy is not driving
                       (mission DIGGING / DONE / FAILED, no mission running, or paused);
                       while hand driving, this bridge sends no wheel speeds of its own
      PAUSE / RESUME   the app's STOP: wheels held at 0 (autonomy paused) until RESUME
      X                passed on (ESP32 stop: wheels off, arm and bucket freeze)
  /esp32/paused (Bool, latched)

All physical constants live in config/robot.yaml and are pushed to the ESP32 at startup
(and again whenever the ESP32 reboots), so you never need to re-flash to tune them.
"""
import math
import time

import rclpy
from rclpy.node import Node
from rcl_interfaces.msg import ParameterDescriptor
from geometry_msgs.msg import Twist, TransformStamped
from nav_msgs.msg import Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool, String
from tf2_ros import TransformBroadcaster

try:
    import serial
except ImportError:  # pragma: no cover
    raise SystemExit("pyserial missing: sudo apt install python3-serial")


def yaw_to_quat(yaw):
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


class Esp32Bridge(Node):
    def __init__(self):
        super().__init__('esp32_bridge')
        dyn = ParameterDescriptor(dynamic_typing=True)

        def p(name, default):
            return self.declare_parameter(name, default, dyn).value

        self.port = str(p('port', '/dev/ttyUSB0'))
        self.baud = int(p('baud', 115200))
        self.wheel_sep = float(p('wheel_separation', 0.30))     # EFFECTIVE track width (calibrate!)
        self.wheel_radius = float(p('wheel_radius', 0.0425))
        self.ticks_per_rev = float(p('ticks_per_rev', 1320.0))  # ticks per WHEEL revolution
        self.max_wheel_speed = float(p('max_wheel_speed', 0.60))  # m/s at PWM 255
        self.pwm_min = int(p('pwm_min', 60))
        self.kp = float(p('kp', 150.0))
        self.ki = float(p('ki', 300.0))
        self.use_encoders = bool(p('use_encoders', False))
        self.publish_tf = bool(p('publish_tf', True))
        self.odom_frame = str(p('odom_frame', 'odom'))
        self.base_frame = str(p('base_frame', 'base_link'))
        self.cmd_timeout = float(p('cmd_timeout', 0.5))
        self.max_linear = float(p('max_linear', 0.40))
        self.max_angular = float(p('max_angular', 1.5))
        # /odom every Nth encoder line (the ESP32 sends 50 Hz): every line is still added
        # up, only the publishing is thinned. 25 Hz is plenty for the EKF (30 Hz) and
        # halves the work of everything that reads /odom (brain CPU, 2027-01-02).
        self.odom_every = max(1, int(p('odom_every', 2)))

        self.ticks_per_m = self.ticks_per_rev / (2.0 * math.pi * self.wheel_radius)

        self.ser = None
        self.rx_buf = b''
        self.last_open_try = 0.0
        self.cmd_v = 0.0
        self.cmd_w = 0.0
        self.last_cmd_time = 0.0

        # odometry state
        self.prev = None
        self.x = self.y = self.th = 0.0
        self.acc_ds = self.acc_dth = self.acc_dt = 0.0   # since the last /odom
        self.acc_n = 0

        self.create_subscription(Twist, 'cmd_vel', self.cmd_cb, 10)

        # sharing with the Rover Control app (see the top of this file)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.rx_pub = self.create_publisher(String, '/esp32/rx', 50)
        self.paused_pub = self.create_publisher(Bool, '/esp32/paused', latched)
        self.create_subscription(String, '/esp32/tx', self.app_cb, 20)
        self.create_subscription(String, '/travel_mission/status', self.mission_cb, latched)
        self.mission = ''                  # '' = no mission running
        self.paused = False
        self.hand_until = 0.0              # the app is driving by hand until then
        self.paused_pub.publish(Bool(data=False))
        if self.use_encoders:
            self.odom_pub = self.create_publisher(Odometry, 'odom', 20)
            self.tf_pub = TransformBroadcaster(self) if self.publish_tf else None

        self.create_timer(0.05, self.send_timer)   # 20 Hz commands
        self.create_timer(0.01, self.read_timer)   # 100 Hz serial read
        self.get_logger().info(
            f"esp32_bridge: port={self.port} encoders={self.use_encoders} "
            f"wheel_sep={self.wheel_sep} ticks/m={self.ticks_per_m:.1f}")

    # ------------------------------------------------------------------ serial
    def ensure_serial(self):
        if self.ser is not None:
            return True
        now = time.monotonic()
        if now - self.last_open_try < 2.0:
            return False
        self.last_open_try = now
        try:
            self.ser = serial.Serial(self.port, self.baud, timeout=0, write_timeout=0.1)
            time.sleep(2.0)                 # most ESP32 boards reset when the port opens
            self.ser.reset_input_buffer()
            self.rx_buf = b''
            self.prev = None
            self.send_config()
            self.get_logger().info(f"Connected to ESP32 on {self.port}")
            return True
        except (serial.SerialException, OSError) as e:
            self.get_logger().warn(f"Cannot open {self.port}: {e}", throttle_duration_sec=5.0)
            self.ser = None
            return False

    def close_serial(self, why):
        self.get_logger().error(f"Serial error ({why}), reconnecting...")
        try:
            self.ser.close()
        except Exception:
            pass
        self.ser = None

    def write(self, text):
        if not self.ensure_serial():
            return
        try:
            self.ser.write(text.encode('ascii'))
        except (serial.SerialException, OSError) as e:
            self.close_serial(e)

    def send_config(self):
        cfg = (f"C {self.ticks_per_m:.3f} {self.max_wheel_speed:.3f} {self.pwm_min} "
               f"{self.kp:.2f} {self.ki:.2f} {1 if self.use_encoders else 0}\n")
        self.ser.write(cfg.encode('ascii'))

    # ------------------------------------------------------------------ commands
    def cmd_cb(self, msg: Twist):
        self.cmd_v = max(-self.max_linear, min(self.max_linear, msg.linear.x))
        self.cmd_w = max(-self.max_angular, min(self.max_angular, msg.angular.z))
        self.last_cmd_time = time.monotonic()

    # ------------------------------------------------------------------ the app
    def mission_cb(self, msg):
        self.mission = msg.data

    def hand_ok(self):
        """May the app drive the wheels now? Not while the autonomy is driving."""
        m = self.mission
        return self.paused or not m or m.startswith(('DIGGING', 'DONE', 'FAILED'))

    def app_cb(self, msg):
        line = msg.data.strip()
        if not line:
            return
        c = line[0]
        if line == 'PAUSE':
            self.paused = True
            self.paused_pub.publish(Bool(data=True))
            self.get_logger().warn('paused by the Rover Control app (wheels held at 0)')
            self.write('S\n')
        elif line == 'RESUME':
            self.paused = False
            self.hand_until = 0.0
            self.paused_pub.publish(Bool(data=False))
            self.get_logger().info('resumed by the Rover Control app')
        elif c in 'ABOKX' and (len(line) == 1 or line[1] == ' '):
            self.write(line + '\n')
        elif c in 'PS' and (len(line) == 1 or line[1] == ' '):
            if self.hand_ok():
                self.hand_until = time.monotonic() + 0.5 if c == 'P' else 0.0
                self.write(line + '\n')

    def send_timer(self):
        if time.monotonic() < self.hand_until:
            return                         # the app is driving by hand
        if self.paused or time.monotonic() - self.last_cmd_time > self.cmd_timeout:
            v = w = 0.0
        else:
            v, w = self.cmd_v, self.cmd_w
        vl = v - w * self.wheel_sep / 2.0
        vr = v + w * self.wheel_sep / 2.0
        # keep the turn ratio if a wheel would exceed its max speed
        m = max(abs(vl), abs(vr))
        if m > self.max_wheel_speed:
            vl *= self.max_wheel_speed / m
            vr *= self.max_wheel_speed / m
        self.write(f"V {vl:.3f} {vr:.3f}\n")

    # ------------------------------------------------------------------ feedback
    def read_timer(self):
        if self.ser is None:
            return
        try:
            n = self.ser.in_waiting
            if n:
                self.rx_buf += self.ser.read(n)
        except (serial.SerialException, OSError) as e:
            self.close_serial(e)
            return
        while b'\n' in self.rx_buf:
            line, self.rx_buf = self.rx_buf.split(b'\n', 1)
            self.handle_line(line.decode('ascii', 'ignore').strip())
        if len(self.rx_buf) > 1000:
            self.rx_buf = b''

    def handle_line(self, line):
        if not line:
            return
        if line.startswith('E '):
            self.e_count = getattr(self, 'e_count', 0) + 1
            if self.e_count % 5 == 0:
                self.rx_pub.publish(String(data=line))
        else:
            self.rx_pub.publish(String(data=line))
        if line.startswith('READY'):
            self.get_logger().info("ESP32 (re)booted, sending config")
            self.prev = None
            self.send_config()
        elif line.startswith('CFG'):
            self.get_logger().info(f"ESP32 {line}")
        elif line.startswith('E ') and self.use_encoders:
            parts = line.split()
            if len(parts) != 4:
                return
            try:
                l, r, ms = int(parts[1]), int(parts[2]), int(parts[3])
            except ValueError:
                return
            self.update_odom(l, r, ms)

    def update_odom(self, l, r, ms):
        if self.prev is None:
            self.prev = (l, r, ms)
            return
        pl, pr, pms = self.prev
        self.prev = (l, r, ms)
        dt = (ms - pms) / 1000.0
        if dt <= 0.0 or dt > 1.0:
            dt = 0.02
        dl = (l - pl) / self.ticks_per_m
        dr = (r - pr) / self.ticks_per_m
        ds = (dl + dr) / 2.0
        dth = (dr - dl) / self.wheel_sep
        self.x += ds * math.cos(self.th + dth / 2.0)
        self.y += ds * math.sin(self.th + dth / 2.0)
        self.th = math.atan2(math.sin(self.th + dth), math.cos(self.th + dth))
        self.acc_ds += ds
        self.acc_dth += dth
        self.acc_dt += dt
        self.acc_n += 1
        if self.acc_n < self.odom_every:
            return
        ds, dth, dt = self.acc_ds, self.acc_dth, self.acc_dt
        self.acc_ds = self.acc_dth = self.acc_dt = 0.0
        self.acc_n = 0

        stamp = self.get_clock().now().to_msg()
        q = yaw_to_quat(self.th)
        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_frame
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation.z = q[2]
        odom.pose.pose.orientation.w = q[3]
        odom.twist.twist.linear.x = ds / dt
        odom.twist.twist.angular.z = dth / dt
        cov = [0.0] * 36
        cov[0] = cov[7] = 0.01
        cov[14] = cov[21] = cov[28] = 1e6
        cov[35] = 0.05
        odom.pose.covariance = cov
        odom.twist.covariance = cov
        self.odom_pub.publish(odom)

        if self.tf_pub is not None:
            t = TransformStamped()
            t.header.stamp = stamp
            t.header.frame_id = self.odom_frame
            t.child_frame_id = self.base_frame
            t.transform.translation.x = self.x
            t.transform.translation.y = self.y
            t.transform.rotation.z = q[2]
            t.transform.rotation.w = q[3]
            self.tf_pub.sendTransform(t)

    def stop(self):
        if self.ser is not None:
            try:
                self.ser.write(b"S\n")
            except Exception:
                pass


def main():
    rclpy.init()
    node = Esp32Bridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
