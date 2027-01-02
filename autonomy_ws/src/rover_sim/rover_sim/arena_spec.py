"""Shaastra 2027 Caterpillar Autonomy Challenge arena, from the problem statement PDF.

Arena frame (ROS "map", the Gazebo world frame)
    origin  = the arena's BOTTOM-LEFT corner as the PDF draws it
    x       = to the right, along the 9 m side (starting zone -> excavation zone)
    y       = up the drawing, along the 5 m side
    z       = up; the sand surface is z = 0
The PDF measures from the TOP-left corner with Y going down the drawing,
so  x = X,  y = 5 - Y.

What the PDF fixes (page 2 and the diagram):
    arena ~9 m x 5 m, ~30 cm of tilled dry sand, NO walls used (and none in the sim)
    starting zone 2 x 2 m, top-left, no rocks or craters in it
    construction zone 2 m x 1.5 m, bottom-left
    berm target 1.25 m x 0.9 m, midpoint X 1 m, Y 4.25 m from the starting zone's
        top-left corner ("exact coordinates on the day")
    obstacle zone 5.5 m wide, excavation zone the last 1.5 m on the right
    >= 3 boulders 30-40 cm across, varying heights, in the obstacle zone
        (similar or smaller ones may also be in the excavation zone)
    >= 3 craters up to 40-50 cm wide, varying depth, in the obstacle zone
    the field is laid out to force a "slalom"; positions change every run
    the rover starts at a random position AND heading in the starting zone
"""
import math
import random
from dataclasses import dataclass

LENGTH = 9.0          # x
WIDTH = 5.0           # y
SAND_DEPTH = 0.30

# Zones as (x_min, y_min, x_max, y_max) in the arena frame.
START = (0.0, 3.0, 2.0, 5.0)
CONSTRUCTION = (0.0, 0.0, 2.0, 1.5)
GAP = (0.0, 1.5, 2.0, 3.0)            # between the starting and construction zones
OBSTACLE = (2.0, 0.0, 7.5, 5.0)
EXCAVATION = (7.5, 0.0, 9.0, 5.0)
BERM_CENTRE = (1.0, WIDTH - 4.25)     # (1.0, 0.75)
BERM_SIZE = (1.25, 0.9)               # along x, along y
BERM = (BERM_CENTRE[0] - BERM_SIZE[0] / 2, BERM_CENTRE[1] - BERM_SIZE[1] / 2,
        BERM_CENTRE[0] + BERM_SIZE[0] / 2, BERM_CENTRE[1] + BERM_SIZE[1] / 2)

ZONES = {
    'start': START,
    'construction': CONSTRUCTION,
    'obstacle': OBSTACLE,
    'excavation': EXCAVATION,
    'berm_target': BERM,
}

# This rover (tape-measured 2026-12-29): 0.74 x 0.78 m with tyres -> half-diagonal 0.54.
# The bucket sticks out at the back: 0.65 m from the centre, 0.40 m wide (2027-01-02), so
# the farthest point from the centre (what a turn on the spot sweeps) is 0.69 m.
ROVER_HALF_WIDTH = 0.39
ROVER_RADIUS = max(math.hypot(0.37, 0.39), math.hypot(0.65, 0.22))


@dataclass
class Rock:
    x: float
    y: float
    d: float        # diameter across (m)
    h: float        # height above the sand (m)


@dataclass
class Crater:
    x: float
    y: float
    d: float        # width across the rim (m)
    depth: float    # deepest point below the sand (m)


def _pdf(X, Y):
    return X, WIDTH - Y


# The PDF diagram, read off zone by zone (the drawing is not to scale: each zone was
# stretched to its stated size). "Strictly for reference" per the PDF; use it to
# compare runs, use layout:=random for everything else.
PDF_ROCKS = [Rock(*_pdf(2.83, 0.70), 0.30, 0.25), Rock(*_pdf(6.83, 0.43), 0.35, 0.30),
             Rock(*_pdf(0.29, 2.60), 0.35, 0.20), Rock(*_pdf(6.46, 3.60), 0.40, 0.35),
             Rock(*_pdf(4.02, 4.03), 0.35, 0.18), Rock(*_pdf(3.26, 4.47), 0.30, 0.28),
             # excavation zone
             Rock(*_pdf(7.94, 0.51), 0.30, 0.20), Rock(*_pdf(8.54, 0.51), 0.30, 0.15),
             Rock(*_pdf(7.90, 4.53), 0.30, 0.20)]
PDF_CRATERS = [Crater(*_pdf(4.89, 0.44), 0.50, 0.20), Crater(*_pdf(4.78, 2.88), 0.50, 0.15),
               Crater(*_pdf(8.49, 2.66), 0.50, 0.15)]


def inside(zone, x, y, margin=0.0):
    x0, y0, x1, y1 = zone
    return x0 + margin <= x <= x1 - margin and y0 + margin <= y <= y1 - margin


# ----------------------------------------------------------------- free-path check
def _blocked_grid(rocks, craters, clearance, res):
    nx, ny = int(round(LENGTH / res)), int(round(WIDTH / res))
    blocked = [[False] * ny for _ in range(nx)]
    for i in range(nx):
        x = (i + 0.5) * res
        for j in range(ny):
            y = (j + 0.5) * res
            # the rover must not touch the arena edge (wall rams cost points)
            if x < clearance or x > LENGTH - clearance or y < clearance or y > WIDTH - clearance:
                blocked[i][j] = True
    for o in list(rocks) + list(craters):
        r = o.d / 2 + clearance
        for i in range(max(0, int((o.x - r) / res)), min(nx, int((o.x + r) / res) + 1)):
            for j in range(max(0, int((o.y - r) / res)), min(ny, int((o.y + r) / res) + 1)):
                if math.hypot((i + 0.5) * res - o.x, (j + 0.5) * res - o.y) < r:
                    blocked[i][j] = True
    return blocked, nx, ny, res


def path_exists(rocks, craters, zone_from, zone_to, clearance=ROVER_HALF_WIDTH + 0.05, res=0.05):
    """True if a rover of half-width `clearance` can drive from any free spot in
    zone_from to zone_to without touching a rock, a crater or the arena edge."""
    blocked, nx, ny, res = _blocked_grid(rocks, craters, clearance, res)
    todo = [(i, j) for i in range(nx) for j in range(ny)
            if not blocked[i][j] and inside(zone_from, (i + 0.5) * res, (j + 0.5) * res)]
    seen = set(todo)
    while todo:
        i, j = todo.pop()
        if inside(zone_to, (i + 0.5) * res, (j + 0.5) * res):
            return True
        for a, b in ((i + 1, j), (i - 1, j), (i, j + 1), (i, j - 1)):
            if 0 <= a < nx and 0 <= b < ny and not blocked[a][b] and (a, b) not in seen:
                seen.add((a, b))
                todo.append((a, b))
    return False


def _straight_line_blocked(rocks, craters, a, b, clearance=ROVER_HALF_WIDTH):
    ax, ay = a
    bx, by = b
    L2 = (bx - ax) ** 2 + (by - ay) ** 2
    for o in list(rocks) + list(craters):
        t = max(0.0, min(1.0, ((o.x - ax) * (bx - ax) + (o.y - ay) * (by - ay)) / L2))
        if math.hypot(ax + t * (bx - ax) - o.x, ay + t * (by - ay) - o.y) < o.d / 2 + clearance:
            return True
    return False


# ----------------------------------------------------------------- random layouts
def random_layout(seed, n_rocks=(4, 7), n_craters=(3, 5), tries=2000):
    """A new obstacle field, like the judges' "slalom": at least 3 boulders and 3
    craters in the obstacle zone (a rock may also sit between the starting and
    construction zones, as in the PDF), a few smaller rocks and maybe a crater in the
    excavation zone. Rejected and redrawn unless the rover can still get
    start -> excavation and excavation -> construction, and the straight line from
    the starting zone to the excavation zone is blocked (so it has to steer)."""
    rng = random.Random(seed)
    for _ in range(tries):
        rocks, craters = [], []

        def place(make, zone, margin):
            for _ in range(200):
                o = make()
                o.x = rng.uniform(zone[0] + margin, zone[2] - margin)
                o.y = rng.uniform(zone[1] + margin, zone[3] - margin)
                if all(math.hypot(o.x - p.x, o.y - p.y) > (o.d + p.d) / 2 + 0.15
                       for p in rocks + craters):
                    return o
            return None

        def rock(dmin=0.30, dmax=0.40):
            return Rock(0, 0, rng.uniform(dmin, dmax), rng.uniform(0.12, 0.35))

        def crater():
            return Crater(0, 0, rng.uniform(0.40, 0.50), rng.uniform(0.10, 0.25))

        for _ in range(rng.randint(*n_rocks)):
            o = place(rock, OBSTACLE, 0.25)
            if o:
                rocks.append(o)
        for _ in range(rng.randint(*n_craters)):
            o = place(crater, OBSTACLE, 0.30)
            if o:
                craters.append(o)
        if rng.random() < 0.5:
            o = place(rock, GAP, 0.25)
            if o:
                rocks.append(o)
        for _ in range(rng.randint(0, 3)):
            o = place(lambda: rock(0.20, 0.35), EXCAVATION, 0.20)
            if o:
                rocks.append(o)
        if rng.random() < 0.5:
            o = place(crater, EXCAVATION, 0.30)
            if o:
                craters.append(o)

        def in_obstacle_zone(lst):
            return sum(1 for o in lst if inside(OBSTACLE, o.x, o.y))
        if in_obstacle_zone(rocks) < 3 or in_obstacle_zone(craters) < 3:
            continue
        if not _straight_line_blocked(rocks, craters, (1.0, 4.0), (8.25, 4.0)):
            continue
        if (path_exists(rocks, craters, START, EXCAVATION)
                and path_exists(rocks, craters, EXCAVATION, CONSTRUCTION)):
            return rocks, craters
    raise RuntimeError(f'no drivable layout found for seed {seed}')


WALL_CLEAR = 0.90     # the operator RCs the rover this far from the walls before lock-in
                      # (bucket 0.69 + the 0.10 edge no-go + 0.10: it can turn on the spot)


def random_start(seed):
    """Random position and heading in the starting zone, where the rover is after the
    RC lock-in (allowed inside the starting zone): centre at least WALL_CLEAR from the
    arena's walls (travel autonomy keeps 0.70 m), the whole rover inside the zone."""
    rng = random.Random(f'start-{seed}')
    m = ROVER_RADIUS + 0.02
    x_lo = max(START[0] + m, WALL_CLEAR) if START[0] <= 0 else START[0] + m
    y_hi = min(START[3] - m, WIDTH - WALL_CLEAR) if START[3] >= WIDTH else START[3] - m
    return (rng.uniform(x_lo, START[2] - m), rng.uniform(START[1] + m, y_hi),
            rng.uniform(-math.pi, math.pi))
