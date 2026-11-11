#!/usr/bin/env python3
"""
Simulation study that predicts the hallway and sandbox test results before doing them for real.

    ros2 run lidar_probe lidar_probe_study            (or: python3 -m lidar_probe.study)

A) HALLWAY  - posts of different diameters at different distances, in a 2 m wide corridor with a wall
              behind the post. Points per scan + detection rate for 1.0 / 0.5 / 0.25 deg beam spacing.
A2) STAND-OFF - how far in front of a wall must the post stand to be a separate cluster?
B) SANDBOX  - tilted lidar over rippled sand while the robot pitches/rolls:
              false alarms on flat sand, and how far ahead craters / low boulders are detected,
              for several mount heights and tilt angles.

All numbers are SIMULATED with an A1-like noise model; the real hallway / sandbox test confirms them.
"""
import math

import numpy as np

from lidar_probe.scan_geometry import (cluster_scan, find_ground_anomalies, find_target,
                                       ground_fit, tilted_points)
from lidar_probe.scan_sim import HorizontalScene, SandScene, a1_angles

RESOLUTIONS = (1.0, 0.5, 0.25)


def hallway_scene(dist, diameter, standoff=0.5):
    s = HorizontalScene()
    s.add_wall(-1.0, 1.0, 14.0, 1.0)                              # corridor walls, 2 m wide
    s.add_wall(-1.0, -1.0, 14.0, -1.0)
    s.add_wall(dist + standoff + diameter / 2, -1.0, dist + standoff + diameter / 2, 1.0)  # wall behind
    s.add_post(dist, 0.0, diameter)
    return s


def target_trials(dist, diameter, res_deg, rel_noise=0.01, standoff=0.5, n_scans=60, seed=1):
    rng = np.random.default_rng(seed)
    amin, inc, n = a1_angles(res_deg)
    scene = hallway_scene(dist, diameter, standoff)
    pts, found = [], 0
    for _ in range(n_scans):
        # a real lidar's beams don't land on the same angles every turn -> random phase
        r = scene.scan(0.0, 0.0, rng.uniform(0, inc), amin, inc, n, rng=rng, rel_noise=rel_noise,
                       dropout=0.02)
        cl = cluster_scan(r, amin, inc, rel_noise=rel_noise)
        t = find_target(cl, dist, 0.0, window=0.5)
        pts.append(t['n'] if t else 0)
        spacing = dist * inc
        if t and t['n'] >= 3 and abs(t['width'] - diameter) <= max(0.35 * diameter, spacing):
            found += 1
    return float(np.mean(pts)), found / n_scans


def study_hallway():
    print("\n=== A) HALLWAY: post straight ahead, wall 0.5 m behind it, range noise 1 % ===")
    print("cells = mean points per scan / % of scans where it is a clean target (>=3 pts, right width)")
    dists = (2, 4, 6, 8, 10)
    for res in RESOLUTIONS:
        print(f"\nbeam spacing {res} deg")
        print("diameter | " + " | ".join(f"{d:>2} m      " for d in dists))
        for dia in (0.10, 0.20, 0.30, 0.40):
            cells = []
            for d in dists:
                m, rate = target_trials(d, dia, res)
                cells.append(f"{m:4.1f} / {rate * 100:3.0f}%")
            print(f"  {dia:.2f} m | " + " | ".join(cells))

    print("\npessimistic noise (2.5 % of range), 0.30 m post:")
    for res in RESOLUTIONS:
        cells = []
        for d in (4, 6, 8, 10):
            m, rate = target_trials(d, 0.30, res, rel_noise=0.025)
            cells.append(f"{d} m: {m:4.1f} / {rate * 100:3.0f}%")
        print(f"  {res} deg: " + " | ".join(cells))


def study_standoff():
    print("\n=== A2) STAND-OFF: 0.30 m post at 8 m, distance between post and wall behind it ===")
    for res in RESOLUTIONS:
        cells = []
        for so in (0.1, 0.2, 0.3, 0.5, 1.0):
            _, rate = target_trials(8.0, 0.30, res, standoff=so)
            cells.append(f"{so:.1f} m: {rate * 100:3.0f}%")
        print(f"  {res} deg: " + " | ".join(cells))


def run_drive(scene, h, tilt_deg, res_deg, obj_x, obj_y, kind, rng, fit=True, pitch_deg=3.0,
              roll_deg=2.0, crater_depth=0.04, obstacle_height=0.05):
    """Drive straight at an object; return (first detection distance ahead, hit rate while in view)."""
    amin, inc, n = a1_angles(res_deg)
    tilt = math.radians(tilt_deg)
    look_max = h / math.tan(max(tilt - math.radians(pitch_deg), math.radians(3)))
    first, in_view, hits = None, 0, 0
    for rx in np.arange(obj_x - look_max - 0.5, obj_x - 0.3, 0.02):
        pitch = math.radians(rng.uniform(-pitch_deg, pitch_deg))
        r = scene.scan(rx, 0.0, h, tilt, amin, inc, n, rng=rng, rel_noise=0.01, dropout=0.02,
                       pitch=pitch, roll=math.radians(rng.uniform(-roll_deg, roll_deg)), range_max=6.0)
        idx, x, y, z = tilted_points(r, amin, inc, h, tilt)
        resid = ground_fit(y, z)[2] if fit else z
        found = [f for f in find_ground_anomalies(idx, x, y, resid, crater_depth, obstacle_height)
                 if f['kind'] == kind and abs(f['y'] - obj_y) < 0.35 and abs(rx + f['x'] - obj_x) < 0.5]
        # "in view" uses the ACTUAL scan line of this scan (pitch moves it).
        # A crater is seen while the line is on its NEAR half (the beam drops into the hole);
        # a bump is seen once the line is >= ~10 cm past its middle (the beam hits its face).
        line_x = rx + h / math.tan(tilt + pitch)
        lo, hi = (obj_x - 0.2, obj_x) if kind == 'CRATER' else (obj_x + 0.1, obj_x + 0.3)
        if lo <= line_x <= hi:
            in_view += 1
            hits += bool(found)
        if found and first is None:
            first = obj_x - rx
    return first, (hits / in_view if in_view else 0.0), in_view


def false_alarms(h, tilt_deg, res_deg, fit, rng, n_scans=80, ripple=0.015):
    scene = SandScene(ripple_amp=ripple, seed=int(rng.integers(1000)))
    amin, inc, n = a1_angles(res_deg)
    tilt = math.radians(tilt_deg)
    bad = 0
    for _ in range(n_scans):
        r = scene.scan(rng.uniform(0, 5), rng.uniform(-1, 1), h, tilt, amin, inc, n, rng=rng,
                       rel_noise=0.01, dropout=0.02, pitch=math.radians(rng.uniform(-3, 3)),
                       roll=math.radians(rng.uniform(-2, 2)), range_max=6.0)
        idx, x, y, z = tilted_points(r, amin, inc, h, tilt)
        resid = ground_fit(y, z)[2] if fit else z
        bad += bool(find_ground_anomalies(idx, x, y, resid))
    return bad / n_scans


def study_sandbox(res_deg=0.5):
    rng = np.random.default_rng(7)
    print(f"\n=== B) SANDBOX: tilted lidar, {res_deg} deg beams, ripples +-1.5 cm, "
          f"robot pitch +-3 deg / roll +-2 deg every scan, noise 1 % ===")
    print("false alarm = % of scans on crater-free sand that report something")
    print("crater/boulder cells = first detected X m ahead of the robot / % of scans that report it "
          "while the scan line is on it (crater: near half, boulder: on / just past it)")
    header = ("mount h | tilt | look-ahead | false alarm (fit / NO fit) | crater 45cm x 5cm | "
              "crater 45cm x 10cm | crater 45cm x 20cm | boulder 30cm x 10cm")
    print(header)
    for h in (0.30, 0.45):
        for tilt_deg in (10, 15, 25):
            look = h / math.tan(math.radians(tilt_deg))
            fa_fit = false_alarms(h, tilt_deg, res_deg, True, rng)
            fa_raw = false_alarms(h, tilt_deg, res_deg, False, rng)
            cells = []
            for kind, size, depth in (('CRATER', 0.45, 0.05), ('CRATER', 0.45, 0.10),
                                      ('CRATER', 0.45, 0.20), ('OBSTACLE', 0.30, 0.10)):
                scene = SandScene(ripple_amp=0.015, seed=int(rng.integers(1000)))
                oy = rng.uniform(-0.3, 0.3)
                if kind == 'CRATER':
                    scene.add_crater(6.0, oy, size, depth)
                else:
                    scene.add_boulder(6.0, oy, size, depth)
                first, rate, _ = run_drive(scene, h, tilt_deg, res_deg, 6.0, oy, kind, rng)
                cells.append(f"{first:4.2f} m / {rate * 100:3.0f}%" if first else "  missed      ")
            print(f" {h:.2f} m | {tilt_deg:3d}  | {look:6.2f} m   | {fa_fit * 100:5.1f}% / {fa_raw * 100:5.1f}%"
                  f"            | " + " | ".join(cells))


def main():
    study_hallway()
    study_standoff()
    study_sandbox(0.5)
    study_sandbox(1.0)


if __name__ == '__main__':
    main()
