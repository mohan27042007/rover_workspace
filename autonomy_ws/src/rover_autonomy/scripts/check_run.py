#!/usr/bin/env python3
"""check_run.py <run dir> [--tape METRES] [--turn DEGREES]: what a travel.sh run's
rosbag says the rover did, by each sensor, against what you measured.

  python3 check_run.py ~/travel_runs/2027-01-02_101500 --tape 2.0

Prints, from start to end of the bag:
  wheels   /odom                  distance driven, heading change
  EKF      /odometry/filtered     the same (what the stack believed)
  camera   /camera/ground_flow    distance (speed added up while it had a match)
  gyro     /imu/gyro              heading change
With --tape: how far off each is, and the ticks_per_rev that would make the wheels
match (config/robot.yaml). With --turn (a measured turn in place): the wheel
heading against the gyro, and the wheel_separation that would make them match.
Reads only; changes nothing.
"""
import argparse
import math
import os
import sys

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

TOPICS = ['/odom', '/odometry/filtered', '/camera/ground_flow', '/imu/gyro']
TICKS_PER_REV = 1320.0          # config/robot.yaml, as of 2027-01-02
WHEEL_SEP = 0.67


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def read(bag):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=bag, storage_id='mcap'),
           rosbag2_py.ConverterOptions('', ''))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    r.set_filter(rosbag2_py.StorageFilter(topics=[t for t in TOPICS if t in types]))
    out = {t: [] for t in TOPICS}
    while r.has_next():
        topic, data, stamp = r.read_next()
        out[topic].append((stamp * 1e-9, deserialize_message(data, get_message(types[topic]))))
    return out


def odom_summary(msgs):
    """Path length, straight-line distance, heading change (unwrapped)."""
    if len(msgs) < 2:
        return None
    path, turn = 0.0, 0.0
    p0 = msgs[0][1].pose.pose
    prev = p0
    for _, m in msgs[1:]:
        p = m.pose.pose
        path += math.hypot(p.position.x - prev.position.x, p.position.y - prev.position.y)
        d = yaw_of(p.orientation) - yaw_of(prev.orientation)
        turn += math.atan2(math.sin(d), math.cos(d))
        prev = p
    straight = math.hypot(prev.position.x - p0.position.x, prev.position.y - p0.position.y)
    return path, straight, math.degrees(turn)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('run', help='a travel.sh run directory (or its bag directory)')
    ap.add_argument('--tape', type=float, help='distance you measured, metres')
    ap.add_argument('--turn', type=float, help='turn you measured, degrees (left = +)')
    a = ap.parse_args()
    bag = os.path.join(a.run, 'bag') if os.path.isdir(os.path.join(a.run, 'bag')) else a.run
    d = read(bag)
    if not d['/odom']:
        sys.exit(f'no /odom in {bag}: was the ESP32 connected?')
    t0, t1 = d['/odom'][0][0], d['/odom'][-1][0]
    print(f'bag: {bag}   {t1 - t0:.0f} s')

    rows = {}
    for name, topic in (('wheels', '/odom'), ('EKF', '/odometry/filtered')):
        s = odom_summary(d[topic])
        if s:
            rows[name] = s
            print(f'  {name:7s} path {s[0]:6.3f} m   start->end {s[1]:6.3f} m   heading {s[2]:+7.1f} deg')
        else:
            print(f'  {name:7s} no data')

    f = d['/camera/ground_flow']
    if len(f) > 1:
        dist, prev_t, gaps = 0.0, f[0][0], 0
        for t, m in f[1:]:
            dt = t - prev_t
            if dt < 0.3:                    # a longer gap = no match then: not added
                dist += m.twist.twist.linear.x * dt
            else:
                gaps += 1
            prev_t = t
        rate = len(f) / max(f[-1][0] - f[0][0], 1e-6)
        rows['camera'] = (abs(dist), abs(dist), None)
        print(f'  camera  forward {dist:+6.3f} m   ({rate:.1f} matches/s, {gaps} gaps over 0.3 s)')
    else:
        print('  camera  no ground speed (no texture, or the camera Pi was down)')

    g = d['/imu/gyro']
    if len(g) > 1:
        turn = sum(m.angular_velocity.z * (t - tp) for (tp, _), (t, m) in zip(g, g[1:]))
        rows['gyro'] = (None, None, math.degrees(turn))
        print(f'  gyro    heading {math.degrees(turn):+7.1f} deg')

    if a.tape:
        print(f'\nagainst the tape ({a.tape:.3f} m):')
        for name in ('wheels', 'EKF', 'camera'):
            if name in rows:
                got = rows[name][1]
                print(f'  {name:7s} {got:6.3f} m  = {100 * (got / a.tape - 1):+5.1f} %')
        if 'wheels' in rows and rows['wheels'][1] > 0.2:
            tpr = TICKS_PER_REV * rows['wheels'][1] / a.tape
            print(f'  -> ticks_per_rev {TICKS_PER_REV:.0f} -> {tpr:.0f} makes the wheels match '
                  f'(only if the wheels did not slip: on sand compare several runs)')
    if a.turn and 'wheels' in rows:
        w = rows['wheels'][2]
        print(f'\nagainst the measured turn ({a.turn:+.1f} deg):  wheels {w:+.1f}, gyro '
              f'{rows["gyro"][2] if "gyro" in rows else float("nan"):+.1f}')
        if abs(w) > 10:
            print(f'  -> wheel_separation {WHEEL_SEP:.3f} -> {WHEEL_SEP * w / a.turn:.3f} makes the '
                  f'wheels match (skid steer: the effective track is wider than the real one)')


if __name__ == '__main__':
    main()
