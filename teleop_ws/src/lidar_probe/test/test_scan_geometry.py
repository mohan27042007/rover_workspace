"""Unit tests for lidar_probe geometry, using the A1-like simulator. Run: python3 -m pytest test/"""
import math

import numpy as np

from lidar_probe.scan_geometry import (cluster_scan, find_ground_anomalies, find_target, ground_fit,
                                       tilt_from_flat_ground, tilted_points)
from lidar_probe.scan_sim import HorizontalScene, SandScene, a1_angles

H, TILT = 0.45, math.radians(15.0)
LOOK = H / math.tan(TILT)


# ---------------- tilted lidar ----------------
def test_flat_ground_is_zero_height_and_tilt_is_recovered():
    amin, inc, n = a1_angles(0.5)
    r = SandScene(ripple_amp=0.0).scan(0, 0, H, TILT, amin, inc, n)
    _, x, _, z = tilted_points(r, amin, inc, H, TILT)
    assert len(z) > 100
    assert np.abs(z).max() < 1e-3
    assert abs(x.mean() - LOOK) < 1e-3
    assert abs(math.degrees(tilt_from_flat_ground(r, amin, inc, H)) - 15.0) < 0.05


def test_ground_fit_removes_robot_pitch_and_roll():
    amin, inc, n = a1_angles(0.5)
    r = SandScene(ripple_amp=0.0).scan(0, 0, H, TILT, amin, inc, n,
                                       pitch=math.radians(3), roll=math.radians(2))
    _, _, y, z = tilted_points(r, amin, inc, H, TILT)
    assert np.abs(z).max() > 0.05                 # uncorrected: looks like a big dip / bump
    assert np.abs(ground_fit(y, z)[2]).max() < 0.005


def _rippled_scans(fit, n_scans=40, seed=3):
    rng = np.random.default_rng(seed)
    scene = SandScene(ripple_amp=0.015, seed=seed)
    amin, inc, n = a1_angles(0.5)
    alarms = 0
    for _ in range(n_scans):
        r = scene.scan(rng.uniform(0, 4), 0, H, TILT, amin, inc, n, rng=rng, rel_noise=0.01,
                       pitch=math.radians(rng.uniform(-3, 3)), roll=math.radians(rng.uniform(-2, 2)),
                       range_max=6.0)
        i, x, y, z = tilted_points(r, amin, inc, H, TILT)
        resid = ground_fit(y, z)[2] if fit else z
        alarms += bool(find_ground_anomalies(i, x, y, resid))
    return alarms


def test_no_false_alarms_on_rippled_sand_with_ground_fit():
    assert _rippled_scans(fit=True) == 0


def test_without_ground_fit_pitch_causes_false_alarms():
    assert _rippled_scans(fit=False) > 10


def _one_scan_with(kind, size, height_or_depth, line_offset):
    scene = SandScene(ripple_amp=0.015, seed=5)
    if kind == 'CRATER':
        scene.add_crater(LOOK, 0.1, size, height_or_depth)
    else:
        scene.add_boulder(LOOK, 0.1, size, height_or_depth)
    amin, inc, n = a1_angles(0.5)
    rng = np.random.default_rng(1)
    r = scene.scan(line_offset, 0, H, TILT, amin, inc, n, rng=rng, rel_noise=0.01)
    i, x, y, z = tilted_points(r, amin, inc, H, TILT)
    return [f for f in find_ground_anomalies(i, x, y, ground_fit(y, z)[2]) if f['kind'] == kind]


def test_crater_10cm_detected_when_scan_line_reaches_it():
    # robot 0.10 m short -> scan line on the near half of the crater
    found = _one_scan_with('CRATER', 0.45, 0.10, line_offset=-0.10)
    assert found and abs(found[0]['y'] - 0.1) < 0.15 and found[0]['extreme'] < -0.04


def test_low_boulder_detected():
    # A bump is seen once the scan line has passed ~10 cm beyond its middle:
    # from then on the beams hit its front face (robot still ~1.5 m away).
    found = _one_scan_with('OBSTACLE', 0.30, 0.10, line_offset=0.15)
    assert found and found[0]['extreme'] > 0.05
    assert not _one_scan_with('OBSTACLE', 0.30, 0.10, line_offset=-0.20)   # not yet reached


# ---------------- horizontal lidar ----------------
def _post_found_rate(dist, dia, res_deg, n_scans=40, standoff=0.5):
    rng = np.random.default_rng(2)
    s = HorizontalScene()
    s.add_wall(dist + standoff + dia / 2, -1, dist + standoff + dia / 2, 1)
    s.add_post(dist, 0.0, dia)
    amin, inc, n = a1_angles(res_deg)
    ok = 0
    for _ in range(n_scans):
        r = s.scan(0, 0, rng.uniform(0, inc), amin, inc, n, rng=rng, rel_noise=0.01)
        t = find_target(cluster_scan(r, amin, inc), dist, 0.0, window=0.5)
        ok += bool(t and t['n'] >= 3)
    return ok / n_scans


def test_post_30cm_visible_at_8m_with_half_degree_beams():
    assert _post_found_rate(8.0, 0.30, 0.5) >= 0.9


def test_post_30cm_not_reliable_at_8m_with_one_degree_beams():
    assert _post_found_rate(8.0, 0.30, 1.0) < 0.5


def test_cluster_width_close_range():
    s = HorizontalScene()
    s.add_post(2.0, 0.0, 0.30)
    amin, inc, n = a1_angles(0.25)
    t = find_target(cluster_scan(s.scan(0, 0, 0, amin, inc, n), amin, inc), 2.0, 0.0)
    assert t is not None and abs(t['width'] - 0.30) < 0.03
