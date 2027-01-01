"""Thin the sim clock: /clock_gz (every physics step, ~500 Hz) -> /clock at `rate` Hz.

Only for `sim.launch.py clock_hz:=N`. Every node with use_sim_time handles every /clock
message; at 500 Hz that costs each Python node ~18 % of a laptop core, load the real
rover (no sim clock) never has. Sensor stamps still come from Gazebo; only what the
nodes read as "now" steps in 1/rate s.
"""
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock


class ClockRelay(Node):
    def __init__(self):
        super().__init__('clock_relay')
        self.step_ns = int(1e9 / float(self.declare_parameter('rate', 100.0).value))
        self.next_ns = 0
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.pub = self.create_publisher(Clock, '/clock', 10)
        self.create_subscription(Clock, '/clock_gz', self.on_clock, qos)

    def on_clock(self, msg):
        ns = msg.clock.sec * 1_000_000_000 + msg.clock.nanosec
        if ns < self.next_ns:
            return
        self.next_ns = ns + self.step_ns
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = ClockRelay()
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
