import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, TwistStamped, TransformStamped, Quaternion
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, JointState
from tf2_ros import TransformBroadcaster
import socket
import math
import time
from sensor_msgs.msg import Imu


ESP32_IP = "192.168.0.200"
ESP32_PORT = 8888


# ----------------------------------------
# Utility: Convert quaternion list to ROS Quaternion
# ----------------------------------------
def make_quaternion(qw, qx, qy, qz):
    norm = math.sqrt(qw*qw + qx*qx + qy*qy + qz*qz)
    if norm < 0.001:
        # Avoid division by zero, return identity
        q = Quaternion()
        q.w = 1.0
        return q
        
    q = Quaternion()
    q.w = qw / norm
    q.x = qx / norm
    q.y = qy / norm
    q.z = qz / norm
    return q


class WifiBridge(Node):
    def __init__(self):
        super().__init__('wifi_bridge_node')

        # ---- Robot parameters ----
        self.declare_parameter('wheel_base', 0.49) # Track Width (0.49m)
        self.declare_parameter('wheel_radius', 0.07)
        self.declare_parameter('ticks_per_rev', 1500.0) # User calibration: 3000 was 0.5x scale, so 1500 should be 1.0x

        self.wheel_base = self.get_parameter('wheel_base').value
        self.wheel_radius = self.get_parameter('wheel_radius').value
        self.ticks_per_rev = self.get_parameter('ticks_per_rev').value

        # ---- UDP socket ----
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setblocking(False)

        # ---- ROS publishers ----
        self.odom_pub = self.create_publisher(Odometry, "/odom", 10)
        self.imu_pub = self.create_publisher(Imu, "/imu/data", 10)
        self.joint_pub = self.create_publisher(JointState, "/joint_states", 10)

        # ---- ROS subscribers (UPDATED FOR JAZZY) ----
        # Perception Guard sends TwistStamped now!
        self.create_subscription(TwistStamped, "/cmd_vel", self.twist_callback, 10)

        # SAFETY WATCHDOG: Prevents Runaway Robot
        # If no command received for > 0.5s, sends STOP to ESP32
        self.last_cmd_time = self.get_clock().now()
        self.watchdog_timer = self.create_timer(0.1, self.check_safety_stop)

        # Odometry state variables
        self.x = 0.0
        self.y = 0.0
        self.th = 0.0
        self.prev_left_ticks = None
        self.prev_right_ticks = None
        self.last_time = self.get_clock().now()

        # IMU state
        self.last_imu_stamp = self.get_clock().now()

        # Read UDP at 50 Hz
        self.create_timer(0.02, self.read_udp_loop)

        self.get_logger().info(f"wifi_bridge started. Listening on {ESP32_PORT}")

    # ----------------------------------------
    # SEND COMMANDS TO ESP32
    # ----------------------------------------
    def twist_callback(self, msg):
        # Update Watchdog
        self.last_cmd_time = self.get_clock().now()

        # Now handling TwistStamped!
        # Access linear/angular via .twist sub-message
        linear = msg.twist.linear.x
        angular = msg.twist.angular.z
        MAX_PWM = 255
    
        # Convert to PWM integers immediately
        # Convert to PWM
        # We add a 'turn_gain' because skid-steer needs more torque to turn than to drive straight.
        # The kinematic formula (angular * wheelbase / 2) often yields very small PWM values.
        turn_gain = 4.0 
        
        left_val = linear - (angular * self.wheel_base / 2.0 * turn_gain)
        right_val = linear + (angular * self.wheel_base / 2.0 * turn_gain)
        
        left_pwm  = -int(left_val * MAX_PWM)
        right_pwm = -int(right_val * MAX_PWM)

        # Basic Deadzone/Friction offset:
        # If we have a target but it's too small to move, boost it slightly or let it be.
        # For now, the gain should differ it enough.

        left_pwm  = max(-255, min(255, left_pwm))
        right_pwm = max(-255, min(255, right_pwm)) 

        # ---> ADD THIS PRINT STATEMENT HERE <---
        # print(f"DEBUG: Linear={linear:.2f} | LeftPWM={left_pwm} | RightPWM={right_pwm}")

        command = f"M{left_pwm}_{right_pwm}"
        self.sock.sendto(command.encode(), (ESP32_IP, ESP32_PORT))

    # ----------------------------------------
    # SAFETY WATCHDOG (CRITICAL)
    # ----------------------------------------
    def check_safety_stop(self):
        # If no command received for > 0.5 seconds, Force STOP
        now = self.get_clock().now()
        if (now - self.last_cmd_time).nanoseconds > 500 * 1e6:
            # Send stop command repeatedly (safe redundancy)
            stop_cmd = "M0_0"
            self.sock.sendto(stop_cmd.encode(), (ESP32_IP, ESP32_PORT))

    # ----------------------------------------
    # RECEIVE UDP DATA FROM ESP32
    # ----------------------------------------
    def read_udp_loop(self):
        try:
            while True:
                data, _ = self.sock.recvfrom(256)
                message = data.decode().strip()
                self.parse_packet(message)
        except BlockingIOError:
            pass

    # ----------------------------------------
    # PACKET PARSER (With Safety Checks)
    # ----------------------------------------
    def parse_packet(self, msg):
        try:
            # Check for bad data strings before parsing
            if "nan" in msg.lower() or "inf" in msg.lower():
                self.get_logger().warn(f"Received BAD packet (NaN/Inf): {msg}")
                return

            # ---- Odometry encoder ticks ----
            if msg.startswith("E:"):
                parts = msg.split(":")
                if len(parts) < 3: return
                l, r = int(parts[1]), int(parts[2])
                self.update_odometry(l, r)
                return

            # ---- IMU PACKET ----
            if msg.startswith("I:"):
                parts = msg.split(":")
                if len(parts) != 11:
                    return

                # Safely parse floats
                values = [float(x) for x in parts[1:]] # Skip "I"
                
                # Check for NaNs in parsed values
                if any(math.isnan(v) or math.isinf(v) for v in values):
                    self.get_logger().warn(f"Parsed NaN/Inf in IMU data: {msg}")
                    return

                # unpack correctly
                ax_raw, ay_raw, az_raw, gx_raw, gy_raw, gz_raw, qw, qx, qy, qz = values

                # SCALE FACTORS (Assuming Standard MPU6050 settings: +/- 2g, +/- 250 deg/s)
                # Accel: 16384 LSB/g
                # Gyro: 131 LSB/(deg/s)
                ACCEL_SCALE = 9.81 / 16384.0
                GYRO_SCALE = (3.14159265359 / 180.0) / 131.0

                ax = ax_raw * ACCEL_SCALE
                ay = ay_raw * ACCEL_SCALE
                az = az_raw * ACCEL_SCALE

                # Only using gz for now, but good to have all
                gx = gx_raw * GYRO_SCALE
                gy = gy_raw * GYRO_SCALE
                gz = gz_raw * GYRO_SCALE

                self.publish_imu(qw, qx, qy, qz, ax, ay, az, gz)
                return

        except ValueError as e:
            self.get_logger().warn(f"Packet parse error: {e} | Msg: {msg}")
            return


    # ----------------------------------------
    # IMU PUBLISHER
    # ----------------------------------------
    def publish_imu(self, qw, qx, qy, qz, ax, ay, az, gz):

        now = self.get_clock().now()
        msg = Imu()

        msg.header.stamp = now.to_msg()
        msg.header.frame_id = "imu_link"

        # Orientation (from ESP32 filter)
        msg.orientation = make_quaternion(qw, qx, qy, qz)

        # Gyro (rad/s)
        msg.angular_velocity.x = 0.0
        msg.angular_velocity.y = 0.0
        msg.angular_velocity.z = gz

        # Acceleration (m/s^2)
        msg.linear_acceleration.x = ax
        msg.linear_acceleration.y = ay
        msg.linear_acceleration.z = az

        # Covariances (EKF expects non-zero)
        msg.orientation_covariance = [0.1,0,0, 0,0.1,0, 0,0,0.1]
        msg.angular_velocity_covariance = [0.05,0,0, 0,0.05,0, 0,0,0.05]
        msg.linear_acceleration_covariance = [0.2,0,0, 0,0.2,0, 0,0,0.2]

        self.imu_pub.publish(msg)

    # ----------------------------------------
    # ODOMETRY CALCULATION
    # ----------------------------------------
    def update_odometry(self, l_ticks, r_ticks):

        time_now = self.get_clock().now()

        if self.prev_left_ticks is None:
            self.prev_left_ticks = l_ticks
            self.prev_right_ticks = r_ticks
            self.last_time = time_now
            return

        # CROSS-WIRE FIX: Swap Left and Right processing
        # The physical Left encoder is wired to the Right logic, and vice versa.
        # So we swap them here IN SOFTWARE.
        
        # dl = (Right Ticks Difference) -> Treated as Left Wheel
        # dr = (Left Ticks Difference)  -> Treated as Right Wheel
        
        dl = (r_ticks - self.prev_right_ticks)   # Was -, now + (Fix Front/Back)
        dr = -(l_ticks - self.prev_left_ticks)  # Was +, now - (Fix Front/Back)

        # NOISE FILTER: Ignore impossible jumps (> 500 ticks/frame)
        #if abs(dl) > 500: dl = 0
        #if abs(dr) > 500: dr = 0

        # DEBUG: Print Tick Deltas to diagnose "Glitching/Jumping"
        #if abs(dl) > 0 or abs(dr) > 0:
        #     print(f"ODOM DEBUG: L_Ticks={l_ticks} R_Ticks={r_ticks} | dl={dl} dr={dr}")

        self.prev_left_ticks = l_ticks
        self.prev_right_ticks = r_ticks

        # Convert ticks → meters
        dist_l = ((dl / self.ticks_per_rev) * (2 * math.pi * self.wheel_radius))
        dist_r = ((dr / self.ticks_per_rev) * (2 * math.pi * self.wheel_radius))

        d_dist = (dist_l + dist_r) / 2.0
        d_th = (dist_r - dist_l) / self.wheel_base

        dt = (time_now - self.last_time).nanoseconds / 1e9
        self.last_time = time_now

        # Integrate
        self.x += d_dist * math.cos(self.th)
        self.y += d_dist * math.sin(self.th)
        self.th += d_th

        # Publish odom
        q = [
            math.cos(self.th/2),
            0.0,
            0.0,
            math.sin(self.th/2)
        ]

        odom = Odometry()
        odom.header.stamp = time_now.to_msg()
        odom.header.frame_id = "odom"
        odom.child_frame_id = "base_footprint"

        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation = Quaternion(w=q[0], x=q[1], y=q[2], z=q[3])

        odom.twist.twist.linear.x = d_dist / dt if dt > 0 else 0.0
        odom.twist.twist.angular.z = d_th / dt if dt > 0 else 0.0

        # Add Covariance (Essential for EKF!)
        # x, y, z, r, p, yaw
        # Use 0.1 for measured values (TRUSTR IMU MORE)
        odom.pose.covariance = [
            0.1, 0.0, 0.0, 0.0, 0.0, 0.0,    # x
            0.0, 0.1, 0.0, 0.0, 0.0, 0.0,    # y
            0.0, 0.0, 99999.0, 0.0, 0.0, 0.0, # z
            0.0, 0.0, 0.0, 99999.0, 0.0, 0.0, # roll
            0.0, 0.0, 0.0, 0.0, 99999.0, 0.0, # pitch
            0.0, 0.0, 0.0, 0.0, 0.0, 0.1     # yaw
        ]

        odom.twist.covariance = [
            0.1, 0.0, 0.0, 0.0, 0.0, 0.0,    # vx
            0.0, 0.1, 0.0, 0.0, 0.0, 0.0,    # vy
            0.0, 0.0, 99999.0, 0.0, 0.0, 0.0, # vz
            0.0, 0.0, 0.0, 99999.0, 0.0, 0.0, # vroll
            0.0, 0.0, 0.0, 0.0, 99999.0, 0.0, # vpitch
            0.0, 0.0, 0.0, 0.0, 0.0, 0.1     # vyaw
        ]

        self.odom_pub.publish(odom)

        # ----------------------------------------
        # PUBLISH JOINT STATES (For 4-Wheel Viz)
        # ----------------------------------------
        # Convert total ticks to radians
        # 1 Rev = 2*PI radians
        total_l_rad = (self.prev_left_ticks / self.ticks_per_rev) * (2 * math.pi)
        
        # NOTE: Right side is physically inverted on this bot, so we invert ticks for Odometry, 
        # but for Joint States (visualization), we also need it to rotate correctly.
        # If +cmd_vel makes it go forward, the JointState should likely be positive too?
        # Let's trust the Odom inversion logic: forward = negative ticks change.
        # So "forward position" should be -total_ticks? 
        # Let's try matching the odom logic:
        total_r_rad = -(self.prev_right_ticks / self.ticks_per_rev) * (2 * math.pi)

        # Create JointState message
        js = JointState()
        js.header.stamp = time_now.to_msg()
        js.name = [
            'front_left_joint', 'rear_left_joint',
            'front_right_joint', 'rear_right_joint'
        ]
        # Map front encoder data to both front and rear wheels (Skid Steer / 4WD logic)
        js.position = [total_l_rad, total_l_rad, total_r_rad, total_r_rad]
        
        self.joint_pub.publish(js)


def main(args=None):
    rclpy.init(args=args)
    node = WifiBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
