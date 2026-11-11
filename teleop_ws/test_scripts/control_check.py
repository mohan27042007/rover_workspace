#!/usr/bin/env python3
"""
Closed-loop check of the real-robot control stack against a simulated robot (fake_robot_esp32.py).

Runs the REAL verify_odom.launch.py (robot_state_publisher, twist_mux, perception_guard,
wifi_bridge over serial, EKF), drives with /cmd_vel_teleop like the laptop does, and compares
what ROS believes (/odom, /odometry/filtered) with the simulated TRUE motion.

    source /opt/ros/jazzy/setup.bash && source install/setup.bash
    python3 test_scripts/control_check.py [--imu-x forward|backward]
"""
import argparse
import json
import math
import os
import signal
import subprocess
import sys
import tempfile
import time

import rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from tf2_ros import Buffer, TransformListener

HERE = os.path.dirname(os.path.abspath(__file__))

ap = argparse.ArgumentParser()
ap.add_argument('--imu-x', choices=('forward', 'backward'), default='forward')
ap.add_argument('--launch-args', default='', help='extra launch args, e.g. "max_wheel_speed:=0.5 turn_gain:=1.0"')
args = ap.parse_args()
os.environ.setdefault('ROS_DOMAIN_ID', '93')

truth_file = os.path.join(tempfile.mkdtemp(), 'truth.json')
robot = subprocess.Popen([sys.executable, os.path.join(HERE, 'fake_robot_esp32.py'),
                          '--truth-file', truth_file, '--imu-x', args.imu_x],
                         stdout=subprocess.PIPE, text=True, start_new_session=True)
port = robot.stdout.readline().strip()
stack = subprocess.Popen(['ros2', 'launch', 'rover_bringup', 'verify_odom.launch.py',
                          'esp32_transport:=serial', f'esp32_port:={port}'] + args.launch_args.split(),
                         stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


rclpy.init()
node = rclpy.create_node('control_check')
pub = node.create_publisher(TwistStamped, '/cmd_vel_teleop', 10)
latest = {}
node.create_subscription(Odometry, '/odom', lambda m: latest.__setitem__('odom', m), qos_profile_sensor_data)
node.create_subscription(Odometry, '/odometry/filtered', lambda m: latest.__setitem__('ekf', m), 10)
tf_buf = Buffer()
TransformListener(tf_buf, node)


def spin(sec, lin=None, ang=0.0):
    end, nxt = time.time() + sec, 0.0
    while time.time() < end:
        if lin is not None and time.time() >= nxt:
            t = TwistStamped()
            t.header.stamp = node.get_clock().now().to_msg()
            t.header.frame_id = 'base_footprint'
            t.twist.linear.x, t.twist.angular.z = lin, ang
            pub.publish(t)
            nxt = time.time() + 0.1
        rclpy.spin_once(node, timeout_sec=0.01)


def snapshot():
    tr = json.load(open(truth_file))
    out = {'truth': (tr['x'], tr['y'], tr['yaw'])}
    for k in ('odom', 'ekf'):
        m = latest.get(k)
        out[k] = None if m is None else (m.pose.pose.position.x, m.pose.pose.position.y,
                                         yaw_of(m.pose.pose.orientation))
    return out


def delta(a, b, k):
    if a[k] is None or b[k] is None:
        return None
    ax, ay, ayaw = a[k]
    bx, by, byaw = b[k]
    # distance along the heading at the start of the phase (+ = forward)
    fwd = (bx - ax) * math.cos(ayaw) + (by - ay) * math.sin(ayaw)
    return fwd, math.degrees(wrap(byaw - ayaw))


results, ok = [], True
try:
    spin(8.0)                                   # let everything start
    if 'odom' not in latest:
        raise SystemExit("FAIL: no /odom - the serial link / wifi_bridge did not come up")
    # turns are short so the result stays below 180 deg (no wrap-around ambiguity)
    phases = [('forward 0.3 m/s, 3 s', 0.3, 0.0, 3.0), ('turn LEFT 0.5 rad/s, 1.5 s', 0.0, 0.5, 1.5),
              ('turn RIGHT 0.5 rad/s, 1.5 s', 0.0, -0.5, 1.5), ('reverse 0.2 m/s, 3 s', -0.2, 0.0, 3.0)]
    for name, lin, ang, dur in phases:
        a = snapshot()
        spin(dur, lin, ang)
        spin(2.0)                               # silence: must stop, and let the EKF settle
        b = snapshot()
        moving = json.load(open(truth_file))
        results.append((name, lin, ang, dur, {k: delta(a, b, k) for k in ('truth', 'odom', 'ekf')},
                        abs(moving['v']) < 1e-3 and abs(moving['w']) < 1e-3))
    try:
        tf_buf.lookup_transform('odom', 'base_footprint', rclpy.time.Time())
        tf_ok = True
    except Exception:
        tf_ok = False
    js_pubs = node.count_publishers('/joint_states')
finally:
    for p in (stack, robot):
        try:
            os.killpg(p.pid, signal.SIGINT)
        except ProcessLookupError:
            pass
    time.sleep(2)
    for p in (stack, robot):
        try:
            os.killpg(p.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
    node.destroy_node()
    rclpy.shutdown()

print(f"\nIMU chip X mounted: {args.imu_x}   launch args: {args.launch_args or '(defaults)'}")
print(f"{'phase':28s} | {'TRUE fwd / yaw':>18s} | {'/odom fwd / yaw':>18s} | {'EKF fwd / yaw':>18s} | stopped")
for name, lin, ang, dur, d, stopped in results:
    cells = []
    for k in ('truth', 'odom', 'ekf'):
        cells.append('      -' if d[k] is None else f"{d[k][0]:+6.2f} m {d[k][1]:+7.1f} deg")
    print(f"{name:28s} | " + " | ".join(cells) + f" | {'yes' if stopped else 'NO'}")

    t_f, t_y = d['truth']
    if lin:
        print(f"   achieved {t_f / dur:+.2f} m/s for {lin:+.2f} commanded ({t_f / (lin * dur) * 100:.0f} %, incl. start-up lag)")
    if ang:
        print(f"   achieved {math.radians(t_y) / dur:+.2f} rad/s for {ang:+.2f} commanded "
              f"({math.radians(t_y) / (ang * dur) * 100:.0f} %, incl. start-up lag)")
    if lin and t_f * lin <= 0:
        ok = False; print("   !! robot moved the WRONG way for this command")
    if ang and t_y * ang <= 0:
        ok = False; print("   !! robot turned the WRONG way for this command")
    for k in ('odom', 'ekf'):
        if d[k] is None:
            ok = False; print(f"   !! no {k} data"); continue
        ef, ey = abs(d[k][0] - t_f), abs(d[k][1] - t_y)
        if ef > max(0.05, 0.1 * abs(t_f)) or ey > max(3.0, 0.1 * abs(t_y)):
            ok = False
            print(f"   !! {k} disagrees with the truth by {ef:.2f} m / {ey:.1f} deg")
    if not stopped:
        ok = False; print("   !! robot did not stop after the commands stopped")
print(f"\nTF odom -> base_footprint published: {tf_ok}")
print(f"/joint_states publishers: {js_pubs} (2 = joint_state_publisher fights wifi_bridge)")
print("PASS" if ok and tf_ok else "RESULT: FAIL")
