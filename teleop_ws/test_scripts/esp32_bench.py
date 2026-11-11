#!/usr/bin/env python3
"""
Wheels-up bench test for esp32_rover_base.ino - no ROS needed.
    python3 esp32_bench.py [/dev/esp32]
Put the robot on a box (wheels off the ground) before running.
"""
import sys
import time

import serial

PORT = sys.argv[1] if len(sys.argv) > 1 else '/dev/esp32'
LEGACY_ENCODER_ORDER = True   # must match the firmware setting
PWM = 80

ser = serial.Serial(PORT, 115200, timeout=0.05)
print("Waiting 2.5 s (the ESP32 resets when the port opens, then calibrates the gyro - keep still)")
time.sleep(2.5)
buf = b""
last = {}


def pump(duration, send=None):
    """Read lines for `duration` s; if `send` is given, repeat it at 10 Hz like the Pi does."""
    global buf
    end, next_tx = time.time() + duration, 0.0
    while time.time() < end:
        if send and time.time() >= next_tx:
            ser.write((send + "\n").encode())
            next_tx = time.time() + 0.1
        buf += ser.read(512)
        while b"\n" in buf:
            raw, buf = buf.split(b"\n", 1)
            line = raw.decode(errors="replace").strip()
            if line.startswith("E:"):
                last['E'] = line
            elif line.startswith("I:"):
                last['I'] = line
            elif line.startswith("#"):
                print("   ESP32:", line)


def counts():
    """(left, right) wheel counts, forward = up (undoes the legacy order)."""
    _, a, b = last.get('E', 'E:0:0').split(':')
    a, b = int(a), int(b)
    return (b, -a) if LEGACY_ENCODER_ORDER else (a, b)


pump(0.5)
if 'E' not in last:
    sys.exit("No E: lines - wrong port/baud, or the firmware isn't running")
print("IMU:", last.get('I', "NO I: lines - check MPU6050 wiring / MPU_ADDR"))

ok = True
tests = [  # the Pi sends NEGATIVE PWM for forward
    ("FORWARD (both)", f"M-{PWM}_-{PWM}", (+1, +1)),
    ("left side only", f"M-{PWM}_0", (+1, 0)),
    ("right side only", f"M0_-{PWM}", (0, +1)),
]
for name, cmd, expect in tests:
    input(f"\n>> {name}: watch the wheels, press Enter...")
    a = counts()
    pump(1.5, cmd)
    b = counts()
    d = (b[0] - a[0], b[1] - a[1])
    print(f"   sent {cmd}: left counts {d[0]:+d}, right counts {d[1]:+d}")
    for side, got, want in (("left", d[0], expect[0]), ("right", d[1], expect[1])):
        if want > 0 and got <= 0:
            ok = False
            print(f"   !! {side} count should go UP. If that {side} wheel spun FORWARD -> flip "
                  f"INVERT_{side.upper()}_ENC; if it spun BACKWARD -> flip INVERT_{side.upper()}_MOTOR")
        if want == 0 and abs(got) > 20:
            ok = False
            print(f"   !! {side} moved but shouldn't -> left/right motor or encoder wiring is swapped")
    # stop sending: the firmware watchdog must stop the wheels within 0.5 s
    pump(0.8)
    c = counts()
    pump(0.5)
    e = counts()
    still = abs(e[0] - c[0]) + abs(e[1] - c[1]) <= 5
    ok &= still
    print(f"   after the Pi went silent: {'wheels stopped (watchdog OK)' if still else '!! wheels still turning - watchdog NOT working'}")

print("\nALL GOOD - robot ready for ROS" if ok else "\nFix the items marked !! and run again")
