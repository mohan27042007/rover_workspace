#!/usr/bin/env python3
"""
Fake robot for testing the real-robot ROS stack without hardware.

Opens a virtual serial port (pty) that behaves like esp32_rover_base.ino on a skid-steer robot:
  - reads "M<l>_<r>" lines (the Pi sends NEGATIVE PWM for forward, like the real wiring)
  - wheel speeds follow the command with a small lag (PWM 255 = --max-speed m/s)
  - integrates the TRUE pose (x, y, yaw) with ideal skid-steer kinematics
  - streams "E:<-right>:<left>" (legacy encoder order) and "I:..." (MPU6050 raw + quaternion) at 50 Hz
  - 500 ms watchdog like the firmware
Prints the port name on the first line, and writes the true pose as JSON to --truth-file.

    python3 fake_robot_esp32.py --truth-file /tmp/truth.json [--imu-x forward|backward]
    ros2 launch rover_bringup verify_odom.launch.py esp32_transport:=serial esp32_port:=<printed port>
"""
import argparse
import json
import math
import os
import pty
import time
import tty

ap = argparse.ArgumentParser()
ap.add_argument('--max-speed', type=float, default=0.5, help='wheel speed (m/s) at PWM 255')
ap.add_argument('--track', type=float, default=0.49)
ap.add_argument('--wheel-radius', type=float, default=0.07)
ap.add_argument('--ticks-per-rev', type=float, default=1500.0)
ap.add_argument('--imu-x', choices=('forward', 'backward'), default='forward',
                help='which way the MPU6050 chip X axis physically points')
ap.add_argument('--truth-file', default='truth.json')
args = ap.parse_args()

master, slave = pty.openpty()
tty.setraw(slave)
os.set_blocking(master, False)
print(os.ttyname(slave), flush=True)

DT = 0.01
TAU = 0.15                      # motor lag (s)
G, ACC_LSB, GYRO_LSB = 9.81, 16384.0, 131.0
x = y = yaw = 0.0               # true pose
vl = vr = 0.0                   # true wheel speeds (m/s)
cmd_l = cmd_r = 0
ticks_l = ticks_r = 0.0
imu_yaw = 0.0                   # what the firmware integrates from boot
last_cmd = time.time()
buf = b""
t_next_tx = t_next_truth = 0.0
sign = 1.0 if args.imu_x == 'forward' else -1.0
m_per_tick = 2 * math.pi * args.wheel_radius / args.ticks_per_rev

os.write(master, b"#esp32_rover_base (FAKE): ready\n")
while True:
    now = time.time()
    try:
        buf += os.read(master, 512)
    except BlockingIOError:
        pass
    while b"\n" in buf:
        raw, buf = buf.split(b"\n", 1)
        s = raw.decode(errors='replace').strip()
        if s.startswith('M') and '_' in s:
            try:
                cmd_l, cmd_r = (int(v) for v in s[1:].split('_'))
                last_cmd = now
            except ValueError:
                pass
    if now - last_cmd > 0.5:
        cmd_l = cmd_r = 0

    # negative PWM = forward (real wiring)
    tl = -max(-255, min(255, cmd_l)) / 255.0 * args.max_speed
    tr = -max(-255, min(255, cmd_r)) / 255.0 * args.max_speed
    vl_new = vl + (tl - vl) * DT / TAU
    vr_new = vr + (tr - vr) * DT / TAU
    v_old = (vl + vr) / 2
    vl, vr = vl_new, vr_new
    v, w = (vl + vr) / 2, (vr - vl) / args.track
    a = (v - v_old) / DT
    x += v * math.cos(yaw) * DT
    y += v * math.sin(yaw) * DT
    yaw = math.atan2(math.sin(yaw + w * DT), math.cos(yaw + w * DT))
    imu_yaw += w * DT
    ticks_l += vl * DT / m_per_tick
    ticks_r += vr * DT / m_per_tick

    if now >= t_next_tx:
        t_next_tx = now + 0.02
        ax = sign * a / G * ACC_LSB                 # chip X forward: +a
        ay = sign * (v * w) / G * ACC_LSB           # centripetal (chip Y = left if X forward)
        az = ACC_LSB
        gz = math.degrees(w) * GYRO_LSB             # Z is up either way
        qw, qz = math.cos(imu_yaw / 2), math.sin(imu_yaw / 2)
        msg = (f"E:{int(-ticks_r)}:{int(ticks_l)}\n"
               f"I:{int(ax)}:{int(ay)}:{int(az)}:0:0:{int(gz)}:{qw:.4f}:0.0000:0.0000:{qz:.4f}\n")
        try:
            os.write(master, msg.encode())
        except OSError:
            pass
    if now >= t_next_truth:
        t_next_truth = now + 0.05
        with open(args.truth_file + '.tmp', 'w') as f:
            json.dump({'t': now, 'x': x, 'y': y, 'yaw': yaw, 'v': v, 'w': w}, f)
        os.replace(args.truth_file + '.tmp', args.truth_file)
    time.sleep(DT)
