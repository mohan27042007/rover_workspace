#!/usr/bin/env python3
"""
End-to-end test of the real-robot command chain, with a FAKE ESP32 on a virtual serial port.

    test publisher --/cmd_vel_teleop--> twist_mux --/cmd_vel_raw--> perception_guard
        --/cmd_vel_safe--> wifi_bridge (transport:=serial) --pty--> fake ESP32

What it checks:
  1. Drive commands reach the "motors" (M<l>_<r> lines on the serial port).
  2. When the laptop goes silent (key released / WiFi lost / laptop crashed),
     the motors receive M0_0 quickly and NO non-zero command after that.
  3. Encoder + IMU lines from the ESP32 come back as /odom and /imu/data.

Usage (after building teleop_ws):
    source /opt/ros/jazzy/setup.bash && source install/setup.bash
    python3 test_scripts/test_cmd_safety_chain.py [--guard-script path/to/perception_guard_node.py]

--guard-script runs a specific perception_guard file with python3 instead of the installed
node (used to compare the old and new versions). Exit code 0 = PASS.
"""
import argparse
import os
import pty
import signal
import subprocess
import sys
import threading
import time
import tty

import rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu

HERE = os.path.dirname(os.path.abspath(__file__))
WS = os.path.dirname(HERE)
TWIST_MUX_YAML = os.path.join(WS, 'src', 'rover_bringup', 'config', 'twist_mux.yaml')

DRIVE_TIME = 2.0        # seconds of "key held"
SILENCE_TIME = 3.0      # seconds after the laptop goes quiet
MAX_STOP_LATENCY = 0.6  # seconds allowed from last command to M0_0 at the motors


class FakeEsp32:
    """Plays the ESP32: logs every line the Pi sends, streams E: and I: lines back at 50 Hz."""

    def __init__(self):
        self.master, slave = pty.openpty()
        tty.setraw(slave)
        self.port = os.ttyname(slave)
        self.slave = slave
        self.rx = []            # (monotonic_time, line)
        self.running = True
        self.ticks = 0
        threading.Thread(target=self.reader, daemon=True).start()
        threading.Thread(target=self.writer, daemon=True).start()

    def reader(self):
        buf = b""
        while self.running:
            try:
                buf += os.read(self.master, 1024)
            except OSError:
                return
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                self.rx.append((time.monotonic(), line.decode().strip()))

    def writer(self):
        while self.running:
            self.ticks += 5
            msg = f"E:{-self.ticks}:{self.ticks}\nI:0:0:16384:0:0:131:1:0:0:0\n"
            try:
                os.write(self.master, msg.encode())
            except OSError:
                return
            time.sleep(0.02)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--guard-script', default=None)
    args = ap.parse_args()

    os.environ.setdefault('ROS_DOMAIN_ID', '87')   # isolated from anything else running
    esp = FakeEsp32()
    procs = []

    def start(cmd):
        p = subprocess.Popen(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                             start_new_session=True)
        procs.append(p)

    start(['ros2', 'run', 'twist_mux', 'twist_mux', '--ros-args',
           '--params-file', TWIST_MUX_YAML, '-r', 'cmd_vel_out:=cmd_vel_raw'])
    guard_cmd = (['python3', args.guard_script] if args.guard_script
                 else ['ros2', 'run', 'perception_guard', 'perception_guard_node'])
    start(guard_cmd + ['--ros-args', '-r', '/cmd_vel:=/cmd_vel_safe'])
    start(['ros2', 'run', 'wifi_bridge', 'wifi_bridge_node', '--ros-args',
           '-p', 'transport:=serial', '-p', f'serial_port:={esp.port}',
           '-r', '/cmd_vel:=/cmd_vel_safe'])

    rclpy.init()
    node = rclpy.create_node('safety_chain_tester')
    pub = node.create_publisher(TwistStamped, '/cmd_vel_teleop', 10)
    got = {'odom': 0, 'imu': 0}
    node.create_subscription(Odometry, '/odom', lambda m: got.__setitem__('odom', got['odom'] + 1), 10)
    node.create_subscription(Imu, '/imu/data', lambda m: got.__setitem__('imu', got['imu'] + 1), 10)

    def spin_for(sec, publish):
        end = time.monotonic() + sec
        next_pub = 0.0
        while time.monotonic() < end:
            if publish and time.monotonic() >= next_pub:
                t = TwistStamped()
                t.header.stamp = node.get_clock().now().to_msg()
                t.header.frame_id = 'base_footprint'
                t.twist.linear.x = 0.5
                pub.publish(t)
                next_pub = time.monotonic() + 0.1
            rclpy.spin_once(node, timeout_sec=0.01)

    try:
        spin_for(4.0, publish=False)            # let nodes start and discover each other
        esp.rx.clear()
        spin_for(DRIVE_TIME, publish=True)       # "key held"
        t_silent = time.monotonic()
        spin_for(SILENCE_TIME, publish=False)    # laptop goes quiet
    finally:
        for p in procs:
            os.killpg(p.pid, signal.SIGINT)
        for p in procs:
            try:
                p.wait(timeout=5)
            except subprocess.TimeoutExpired:
                os.killpg(p.pid, signal.SIGKILL)
        esp.running = False
        node.destroy_node()
        rclpy.shutdown()

    moving = [(t, l) for t, l in esp.rx if l.startswith('M') and l != 'M0_0']
    after = [(t - t_silent, l) for t, l in esp.rx if t > t_silent]
    moving_after = [(dt, l) for dt, l in after if l != 'M0_0']
    first_stop = next((dt for dt, l in after if l == 'M0_0'), None)
    # The motors are only really stopped once the LAST non-zero command is followed by M0_0
    last_move_dt = max((dt for dt, _ in moving_after), default=None)

    print(f"guard under test      : {args.guard_script or 'installed perception_guard_node'}")
    print(f"drive commands seen   : {len(moving)} (e.g. {moving[0][1] if moving else '-'})")
    print(f"first M0_0 after quiet: {first_stop:.2f} s" if first_stop is not None else "first M0_0 after quiet: NEVER")
    print(f"non-zero cmds after quiet: {len(moving_after)}"
          + (f" (last one {last_move_dt:.2f} s after quiet)" if moving_after else ""))
    print(f"/odom msgs: {got['odom']}   /imu/data msgs: {got['imu']}")

    ok = True
    if not moving:
        print("FAIL: drive commands never reached the motors"); ok = False
    if moving_after and last_move_dt > MAX_STOP_LATENCY:
        print(f"FAIL: motors still commanded to move {last_move_dt:.2f} s after the laptop went quiet"); ok = False
    if first_stop is None or first_stop > MAX_STOP_LATENCY:
        print("FAIL: no timely M0_0 after the laptop went quiet"); ok = False
    if got['odom'] == 0 or got['imu'] == 0:
        print("FAIL: ESP32 serial data did not come back as /odom and /imu/data"); ok = False
    print("PASS" if ok else "RESULT: FAIL")
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
