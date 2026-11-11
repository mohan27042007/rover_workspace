"""
Small RPLidar A1-like simulator used to test lidar_probe without hardware.

HorizontalScene : 2D world of walls (segments) and posts (circles), ray-cast from a lidar pose.
SandScene       : 3D sand height-field (ripples + craters + boulders), ray-marched from a tilted lidar
                  on a robot that pitches and rolls.

Noise model: gaussian range noise with sigma = rel_noise * range (A1 datasheet accuracy is
~1 % of range up to 3 m and up to 2.5 % further out), optional random dropouts.
"""
import math

import numpy as np


def a1_angles(resolution_deg):
    """Beam angles of one full turn, LaserScan-style: angle_min=-pi, increment=resolution."""
    inc = math.radians(resolution_deg)
    n = int(round(2 * math.pi / inc))
    return -math.pi, inc, n


def add_noise(r, rng, rel_noise, dropout=0.0, range_max=12.0):
    r = np.array(r, dtype=float)
    hit = np.isfinite(r)
    r[hit] += rng.normal(0.0, rel_noise * r[hit])
    if dropout > 0:
        r[rng.random(len(r)) < dropout] = np.inf
    r[r > range_max] = np.inf
    return r


# ---------------------------------------------------------------------------
# 2D: walls + posts (for the target / hallway test)
# ---------------------------------------------------------------------------
class HorizontalScene:
    def __init__(self):
        self.segments = []   # (x1, y1, x2, y2)
        self.circles = []    # (cx, cy, radius)

    def add_wall(self, x1, y1, x2, y2):
        self.segments.append((x1, y1, x2, y2))

    def add_post(self, cx, cy, diameter):
        self.circles.append((cx, cy, diameter / 2.0))

    def add_panel(self, cx, cy, width, facing_angle):
        """Flat panel centred at (cx, cy); facing_angle = direction its face points to."""
        tx, ty = -math.sin(facing_angle), math.cos(facing_angle)
        h = width / 2.0
        self.segments.append((cx - h * tx, cy - h * ty, cx + h * tx, cy + h * ty))

    def scan(self, px, py, heading, angle_min, inc, n, rng=None, rel_noise=0.01,
             dropout=0.0, range_max=12.0):
        ang = heading + angle_min + inc * np.arange(n)
        dx, dy = np.cos(ang), np.sin(ang)
        best = np.full(n, np.inf)
        for (x1, y1, x2, y2) in self.segments:
            ex, ey = x2 - x1, y2 - y1
            den = dx * ey - dy * ex
            with np.errstate(divide='ignore', invalid='ignore'):
                t = ((x1 - px) * ey - (y1 - py) * ex) / den
                s = ((x1 - px) * dy - (y1 - py) * dx) / den
            ok = (np.abs(den) > 1e-12) & (t > 0) & (s >= 0) & (s <= 1)
            best = np.where(ok & (t < best), t, best)
        for (cx, cy, rad) in self.circles:
            fx, fy = px - cx, py - cy
            b = fx * dx + fy * dy
            c = fx * fx + fy * fy - rad * rad
            disc = b * b - c
            with np.errstate(invalid='ignore'):
                t = -b - np.sqrt(disc)
            ok = (disc >= 0) & (t > 0)
            best = np.where(ok & (t < best), t, best)
        if rng is None:
            best[best > range_max] = np.inf
            return best
        return add_noise(best, rng, rel_noise, dropout, range_max)


# ---------------------------------------------------------------------------
# 3D: sand height-field (for the tilted-lidar / sandbox test)
# ---------------------------------------------------------------------------
class SandScene:
    def __init__(self, ripple_amp=0.015, ripple_len=(0.45, 0.7), seed=0):
        rng = np.random.default_rng(seed)
        self.ripple_amp = ripple_amp
        self.ripple_len = ripple_len
        self.phase = rng.uniform(0, 2 * math.pi, 2)
        self.craters = []    # (cx, cy, diameter, depth)
        self.boulders = []   # (cx, cy, diameter, height)

    def add_crater(self, cx, cy, diameter, depth):
        self.craters.append((cx, cy, diameter, depth))

    def add_boulder(self, cx, cy, diameter, height):
        self.boulders.append((cx, cy, diameter, height))

    def height(self, x, y):
        lx, ly = self.ripple_len
        h = self.ripple_amp * np.sin(2 * math.pi * x / lx + self.phase[0]) \
            * np.cos(2 * math.pi * y / ly + self.phase[1])
        for (cx, cy, d, depth) in self.craters:
            q = ((x - cx) ** 2 + (y - cy) ** 2) / (d / 2.0) ** 2
            h = np.where(q < 1.0, h - depth * (1.0 - q), h)      # paraboloid bowl
        for (cx, cy, d, height) in self.boulders:
            q = ((x - cx) ** 2 + (y - cy) ** 2) / (d / 2.0) ** 2
            h = np.where(q < 1.0, np.maximum(h, height * np.sqrt(np.clip(1.0 - q, 0, 1))), h)
        return h

    def scan(self, robot_x, robot_y, mount_height, tilt, angle_min, inc, n, pitch=0.0, roll=0.0,
             rng=None, rel_noise=0.01, dropout=0.0, sector=math.radians(75.0), range_max=12.0,
             step=0.01):
        """
        Lidar at (robot_x, robot_y, ground + mount_height) looking along +x, scan plane tilted
        DOWN by `tilt`; the whole robot pitched (nose down +) and rolled (right side down +).
        Beams outside +-sector return inf (they point up / at the robot body).
        """
        ang = angle_min + inc * np.arange(n)
        ranges = np.full(n, np.inf)
        use = np.cos(ang) >= math.cos(sector)
        phi = ang[use]
        # beam in lidar frame, tilted down by `tilt`
        d = np.stack([math.cos(tilt) * np.cos(phi), np.sin(phi), -math.sin(tilt) * np.cos(phi)])
        # robot pitch (nose down positive), then roll
        cp, sp = math.cos(pitch), math.sin(pitch)
        d = np.stack([cp * d[0] + sp * d[2], d[1], -sp * d[0] + cp * d[2]])
        cr, sr = math.cos(roll), math.sin(roll)
        d = np.stack([d[0], cr * d[1] - sr * d[2], sr * d[1] + cr * d[2]])

        oz = float(self.height(np.array(robot_x), np.array(robot_y))) + mount_height
        t = np.arange(0.05, range_max, step)
        X = robot_x + np.outer(d[0], t)
        Y = robot_y + np.outer(d[1], t)
        Z = oz + np.outer(d[2], t)
        below = Z <= self.height(X, Y)
        hit_any = below.any(axis=1)
        first = np.argmax(below, axis=1)
        res = np.full(len(phi), np.inf)
        k = np.nonzero(hit_any)[0]
        lo, hi = t[np.maximum(first[k] - 1, 0)], t[first[k]]
        dk = d[:, k]
        for _ in range(12):   # bisection (all beams at once) to ~0.01 mm
            mid = 0.5 * (lo + hi)
            under = oz + dk[2] * mid <= self.height(robot_x + dk[0] * mid, robot_y + dk[1] * mid)
            hi = np.where(under, mid, hi)
            lo = np.where(under, lo, mid)
        res[k] = hi
        ranges[use] = res
        if rng is None:
            return ranges
        return add_noise(ranges, rng, rel_noise, dropout, range_max)
