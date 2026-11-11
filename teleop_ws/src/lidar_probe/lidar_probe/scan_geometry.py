"""
Pure geometry for the two lidar tests (no ROS imports, so it can be unit-tested and simulated).

Horizontal lidar  -> cluster_scan() / find_target()
    Splits a 2D scan into clusters of neighbouring points and measures each cluster
    (points, range, bearing, width). Used to see whether a localization target
    (post / panel) is visible as its own clean cluster.

Tilted lidar      -> tilted_points() / ground_fit() / find_ground_anomalies()
    A lidar tilted DOWN by `tilt` scans a line across the sand in front of the robot.
    Every return becomes a 3D point; after removing the ground line, points far BELOW
    the ground are crater, points far ABOVE are obstacles (e.g. boulders too low for
    the horizontal lidar).

Angles are radians, distances metres. Scan convention = sensor_msgs/LaserScan
(angle 0 = straight ahead of the lidar, counter-clockwise positive = to the left).
"""
import math

import numpy as np


def beam_angles(n, angle_min, angle_increment):
    return angle_min + angle_increment * np.arange(n)


def valid_mask(ranges, range_min, range_max):
    r = np.asarray(ranges, dtype=float)
    return np.isfinite(r) & (r >= range_min) & (r <= range_max)


# ---------------------------------------------------------------------------
# Horizontal lidar: clusters and targets
# ---------------------------------------------------------------------------
def cluster_scan(ranges, angle_min, angle_increment, range_min=0.15, range_max=12.0,
                 rel_noise=0.01, min_jump=0.10, max_missing=1):
    """
    Split a scan into clusters. A new cluster starts when the range jumps by more than
    max(min_jump, 4 * sigma(r)) between neighbouring returns (sigma = rel_noise * r),
    or when more than `max_missing` beams in a row return nothing.

    Returns a list of dicts: n, range, bearing, width, x, y, first, last (beam indices).
    """
    r = np.asarray(ranges, dtype=float)
    ang = beam_angles(len(r), angle_min, angle_increment)
    ok = valid_mask(r, range_min, range_max)

    groups, cur, missing, last = [], [], 0, None
    for i in range(len(r)):
        if not ok[i]:
            missing += 1
            if missing > max_missing and cur:
                groups.append(cur)
                cur = []
            continue
        if cur:
            jump = abs(r[i] - r[last])
            thresh = max(min_jump, 4.0 * rel_noise * min(r[i], r[last]))
            if jump > thresh:
                groups.append(cur)
                cur = []
        cur.append(i)
        last = i
        missing = 0
    if cur:
        groups.append(cur)

    return [describe_cluster(g, r, ang, angle_increment) for g in groups]


def describe_cluster(idx, r, ang, angle_increment):
    idx = np.asarray(idx)
    rr, aa = r[idx], ang[idx]
    x, y = rr * np.cos(aa), rr * np.sin(aa)
    span = math.hypot(x[-1] - x[0], y[-1] - y[0])
    mean_r = float(np.mean(rr))
    # The outermost returns sit up to one beam spacing inside the real edges:
    # adding one spacing makes the width estimate unbiased.
    width = span + mean_r * abs(angle_increment)
    return {
        'n': int(len(idx)),
        'range': mean_r,
        'bearing': float(np.mean(aa)),
        'width': float(width),
        'x': float(np.mean(x)),
        'y': float(np.mean(y)),
        'first': int(idx[0]),
        'last': int(idx[-1]),
    }


def find_target(clusters, expect_range, expect_bearing, window=0.7):
    """Cluster whose centre is closest to the expected target position (within `window` m)."""
    ex = expect_range * math.cos(expect_bearing)
    ey = expect_range * math.sin(expect_bearing)
    best, best_d = None, window
    for c in clusters:
        d = math.hypot(c['x'] - ex, c['y'] - ey)
        if d <= best_d:
            best, best_d = c, d
    return best


# ---------------------------------------------------------------------------
# Tilted lidar: ground, craters, low obstacles
# ---------------------------------------------------------------------------
def tilted_points(ranges, angle_min, angle_increment, mount_height, tilt,
                  sector=math.radians(60.0), range_min=0.15, range_max=12.0, mount_x=0.0):
    """
    Convert a scan from a lidar tilted DOWN by `tilt` (rad) at `mount_height` above the
    ground into points in a level frame: x forward, y left, z up (z = 0 is flat ground).
    Only beams within +-sector of straight ahead are used (the others point up / at the robot).

    Returns (beam_index, x, y, z) arrays.
    """
    r = np.asarray(ranges, dtype=float)
    ang = beam_angles(len(r), angle_min, angle_increment)
    keep = valid_mask(r, range_min, range_max) & (np.cos(ang) >= math.cos(sector))
    idx = np.nonzero(keep)[0]
    r, ang = r[idx], ang[idx]
    x = mount_x + r * math.cos(tilt) * np.cos(ang)
    y = r * np.sin(ang)
    z = mount_height - r * math.sin(tilt) * np.cos(ang)
    return idx, x, y, z


def ground_fit(y, z, iterations=4, min_band=0.015):
    """
    Robust fit of the ground line z = a + c*y across the scan.

    On flat ground a tilted scan line lies at (almost) constant x, so robot PITCH shows up
    as a constant offset `a` and robot ROLL as a slope `c` across the line. Fitting and
    subtracting both removes the robot's own wobble on the sand. Craters/boulders are a
    minority of the points and get trimmed out as outliers.

    Returns (a, c, residual) with residual = z - (a + c*y).
    """
    y = np.asarray(y, dtype=float)
    z = np.asarray(z, dtype=float)
    if len(z) < 5:
        return 0.0, 0.0, z.copy()
    a, c = float(np.median(z)), 0.0
    for _ in range(iterations):
        res = z - (a + c * y)
        mad = 1.4826 * float(np.median(np.abs(res - np.median(res))))
        inl = np.abs(res) < max(3.0 * mad, min_band)
        if inl.sum() < 5:
            break
        A = np.vstack([np.ones(inl.sum()), y[inl]]).T
        (a, c), *_ = np.linalg.lstsq(A, z[inl], rcond=None)
    return float(a), float(c), z - (a + c * y)


def find_ground_anomalies(beam_idx, x, y, resid, crater_depth=0.04, obstacle_height=0.05,
                          min_points=3, max_beam_gap=2):
    """
    Group neighbouring beams whose ground residual is below -crater_depth (CRATER) or above
    +obstacle_height (OBSTACLE). A group needs >= min_points returns so single noisy
    points are ignored.

    Returns a list of dicts: kind, n, x, y, width, extreme (deepest / highest residual).
    """
    out = []
    for kind, mask in (('CRATER', resid < -crater_depth), ('OBSTACLE', resid > obstacle_height)):
        sel = np.nonzero(mask)[0]
        if len(sel) == 0:
            continue
        groups, cur = [], [sel[0]]
        for k in sel[1:]:
            if beam_idx[k] - beam_idx[cur[-1]] <= max_beam_gap:
                cur.append(k)
            else:
                groups.append(cur)
                cur = [k]
        groups.append(cur)
        for g in groups:
            if len(g) < min_points:
                continue
            g = np.asarray(g)
            extreme = float(resid[g].min() if kind == 'CRATER' else resid[g].max())
            out.append({
                'kind': kind,
                'n': int(len(g)),
                'x': float(np.mean(x[g])),
                'y': float(np.mean(y[g])),
                'width': float(np.max(y[g]) - np.min(y[g])),
                'extreme': extreme,
            })
    return out


def tilt_from_flat_ground(ranges, angle_min, angle_increment, mount_height,
                          half_width=math.radians(5.0), range_min=0.15, range_max=12.0):
    """
    Calibration helper: on FLAT ground the beam straight ahead hits at r0 = h / sin(tilt),
    so tilt = asin(h / r0). Uses the median of the beams within +-half_width of straight ahead.
    Returns the tilt in radians, or None.
    """
    r = np.asarray(ranges, dtype=float)
    ang = beam_angles(len(r), angle_min, angle_increment)
    sel = valid_mask(r, range_min, range_max) & (np.abs(ang) <= half_width)
    if sel.sum() < 3:
        return None
    r0 = float(np.median(r[sel] * np.cos(ang[sel])))  # cos: project side beams onto straight ahead
    if r0 <= mount_height:
        return None
    return math.asin(mount_height / r0)
