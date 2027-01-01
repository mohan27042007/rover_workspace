"""Write the Gazebo world for one run: sand with craters (a heightmap), boulders,
zone markings, light, and the rover.

Everything is generated into one folder per run (default ~/.ros/rover_sim/<name>/):
    heightmap.png   sand surface; craters are dug into it, so wheels really drop in
    sand_diffuse.png, sand_normal.png   ground texture
    world.sdf       the world to start with `gz sim`
    layout.yaml     where every rock and crater is (ground truth, for checking runs)

There are NO walls, on purpose (rules: walls must not be used for navigation).
The zone markings are thin outlines lying on the sand (4 cm wide, 2 mm high, like
tape), drawn with visibility flag 0x2 while every rover sensor uses visibility mask
0x1. The colour camera and the lidar honour the mask; the DEPTH camera does not (gz
Harmonic, checked 2027-01-01): filled zone boxes floating 1 cm up hid every crater in
the excavation zone from it. Outlines cross no crater (craters keep >= 5 cm off zone
borders: obstacle zone >= 5 cm, excavation zone >= 1 cm off the 4 cm strip),
and a 2 mm step is below the depth noise. RViz shows the zones filled.
"""
import math
import os

import numpy as np
import yaml
from PIL import Image

from rover_sim import arena_spec as A

# Heightmap covers the arena plus a 0.5 m flat margin all round.
MARGIN = 0.5
HM_X = A.LENGTH + 2 * MARGIN          # 10 m
HM_Y = A.WIDTH + 2 * MARGIN           # 6 m
HM_N = 513                            # Gazebo wants 2^n + 1 pixels per side
HM_Z = 0.5                            # metres from pixel value 0 to 255
SURFACE = A.SAND_DEPTH                # sand surface height inside the heightmap
SENSOR_HIDDEN = 2                     # visibility flag for markings (sensors use mask 1)


def crater_surface(X, Y, craters):
    """Sand height (0 = surface) from the craters alone: dug bowls plus a small rim."""
    h = np.zeros(np.shape(X))
    for c in craters:
        r = np.hypot(X - c.x, Y - c.y)
        R = c.d / 2
        bowl = np.where(r < R, c.depth * (1 - (r / R) ** 2), 0.0)       # dug-out bowl
        rim = 0.02 * np.exp(-((r - R) / 0.04) ** 2)                      # thrown-up sand
        h += rim - bowl
    return h


CRATER_PAD = 0.12      # collision mesh square = crater radius + this (covers the rim)


def write_crater_mesh(path, c, craters, res=0.02):
    """OBJ surface over the square around crater c, heights from ALL craters (so
    overlapping squares agree). Gazebo cannot collide with heightmaps here, so the
    wheels touch this mesh while the sensors see the heightmap."""
    half = c.d / 2 + CRATER_PAD
    n = int(math.ceil(2 * half / res)) + 1
    xs = np.linspace(c.x - half, c.x + half, n)
    ys = np.linspace(c.y - half, c.y + half, n)
    X, Y = np.meshgrid(xs, ys)                    # row j = y, column i = x
    Z = crater_surface(X, Y, craters)
    # Gazebo's mesh loader drops a mesh unless every vertex has a normal.
    dzdy, dzdx = np.gradient(Z, res)
    N = np.dstack((-dzdx, -dzdy, np.ones_like(Z)))
    N /= np.linalg.norm(N, axis=2, keepdims=True)
    with open(path, 'w') as f:
        for j in range(n):
            for i in range(n):
                f.write(f'v {X[j, i]:.4f} {Y[j, i]:.4f} {Z[j, i]:.4f}\n')
        for j in range(n):
            for i in range(n):
                f.write(f'vn {N[j, i, 0]:.4f} {N[j, i, 1]:.4f} {N[j, i, 2]:.4f}\n')
        for j in range(n - 1):
            for i in range(n - 1):
                a = j * n + i + 1
                b, cc, d = a + 1, a + n + 1, a + n      # (i,j) (i+1,j) (i+1,j+1) (i,j+1)
                # counter-clockwise seen from above
                f.write(f'f {a}//{a} {b}//{b} {cc}//{cc}\nf {a}//{a} {cc}//{cc} {d}//{d}\n')


def ground_collisions(out, craters):
    """Flat 0.3 m deep boxes everywhere except a square per crater, plus one mesh per
    crater square. Returns SDF <collision> elements for the sand link."""
    squares = [(c.x - c.d / 2 - CRATER_PAD, c.y - c.d / 2 - CRATER_PAD,
                c.x + c.d / 2 + CRATER_PAD, c.y + c.d / 2 + CRATER_PAD) for c in craters]
    x_lo, x_hi, y_lo, y_hi = -MARGIN, A.LENGTH + MARGIN, -MARGIN, A.WIDTH + MARGIN
    xb = sorted({x_lo, x_hi, *[min(x_hi, max(x_lo, v)) for s in squares for v in (s[0], s[2])]})
    yb = sorted({y_lo, y_hi, *[min(y_hi, max(y_lo, v)) for s in squares for v in (s[1], s[3])]})
    surf = '<surface><friction><ode><mu>0.7</mu><mu2>0.7</mu2></ode></friction></surface>'
    xml = []
    for i in range(len(xb) - 1):
        for j in range(len(yb) - 1):
            x0, x1, y0, y1 = xb[i], xb[i + 1], yb[j], yb[j + 1]
            mx, my = (x0 + x1) / 2, (y0 + y1) / 2
            if x1 - x0 < 1e-4 or y1 - y0 < 1e-4:
                continue
            if any(s[0] <= mx <= s[2] and s[1] <= my <= s[3] for s in squares):
                continue
            xml.append(f"""
        <collision name="ground_{i}_{j}">
          <pose>{mx:.4f} {my:.4f} -0.15 0 0 0</pose>
          <geometry><box><size>{x1 - x0:.4f} {y1 - y0:.4f} 0.3</size></box></geometry>{surf}
        </collision>""")
    for k, c in enumerate(craters):
        mesh = os.path.join(out, f'crater_{k}.obj')
        write_crater_mesh(mesh, c, craters)
        xml.append(f"""
        <collision name="crater_{k}">
          <geometry><mesh><uri>{mesh}</uri></mesh></geometry>{surf}
        </collision>""")
    return ''.join(xml)


def heightmap(craters, seed):
    """Height grid (rows = y from the TOP of the image = high y, cols = x)."""
    xs = np.linspace(-MARGIN, A.LENGTH + MARGIN, HM_N)
    ys = np.linspace(A.WIDTH + MARGIN, -MARGIN, HM_N)      # image row 0 = top = high y
    X, Y = np.meshgrid(xs, ys)
    h = np.full(X.shape, SURFACE)
    # Tilled sand is not flat: a few mm of smooth lumps inside the arena.
    rng = np.random.default_rng(seed)
    lumps = np.zeros_like(h)
    for _ in range(40):
        cx, cy = rng.uniform(0, A.LENGTH), rng.uniform(0, A.WIDTH)
        s = rng.uniform(0.2, 0.6)
        lumps += rng.uniform(-1, 1) * np.exp(-((X - cx) ** 2 + (Y - cy) ** 2) / (2 * s * s))
    inside = (X >= 0) & (X <= A.LENGTH) & (Y >= 0) & (Y <= A.WIDTH)
    h += np.where(inside, 0.003 * lumps / max(1e-6, np.abs(lumps).max()), 0.0)
    h += crater_surface(X, Y, craters)
    return np.clip(h, 0.0, HM_Z)


def write_textures(out):
    rng = np.random.default_rng(7)
    n = 512
    base = np.array([196, 178, 140], dtype=float)                       # dry sand
    noise = rng.normal(0, 1, (n, n))
    k = np.ones(5) / 5                                                   # soften the grain
    noise = np.apply_along_axis(lambda m: np.convolve(m, k, 'same'), 0, noise)
    noise = np.apply_along_axis(lambda m: np.convolve(m, k, 'same'), 1, noise)
    img = np.clip(base[None, None, :] * (1 + 0.08 * noise[..., None]), 0, 255).astype(np.uint8)
    Image.fromarray(img, 'RGB').save(os.path.join(out, 'sand_diffuse.png'))
    flat = np.zeros((8, 8, 3), np.uint8)
    flat[...] = (128, 128, 255)
    Image.fromarray(flat, 'RGB').save(os.path.join(out, 'sand_normal.png'))


def _box_visual(name, x, y, sx, sy, rgba, z=0.001, transparency=0.0):
    r, g, b, a = rgba
    return f"""
      <visual name="{name}">
        <pose>{x:.4f} {y:.4f} {z} 0 0 0</pose>
        <geometry><box><size>{sx:.4f} {sy:.4f} 0.002</size></box></geometry>
        <material><ambient>{r} {g} {b} {a}</ambient><diffuse>{r} {g} {b} {a}</diffuse></material>
        <transparency>{transparency}</transparency>
        <cast_shadows>false</cast_shadows>
        <visibility_flags>{SENSOR_HIDDEN}</visibility_flags>
      </visual>"""


def markings_sdf():
    colours = {'start': (0.3, 0.9, 0.3, 1), 'construction': (0.3, 0.45, 0.95, 1),
               'excavation': (0.95, 0.4, 0.8, 1), 'berm_target': (0.9, 0.15, 0.15, 1)}
    vis = []
    w = 0.04

    def outline(name, x0, y0, x1, y1, rgba, inset):
        # a strip just inside each side, so neighbouring zones' lines don't overlap
        a, b, c, d = x0 + inset, y0 + inset, x1 - inset, y1 - inset
        for k, (x, y, sx, sy) in enumerate([((a + c) / 2, b, c - a, w), ((a + c) / 2, d, c - a, w),
                                            (a, (b + d) / 2, w, d - b), (c, (b + d) / 2, w, d - b)]):
            vis.append(_box_visual(f'{name}_{k}', x, y, sx, sy, rgba))
    for name, rgba in colours.items():
        outline(name, *A.ZONES[name], rgba, w / 2)     # 0-4 cm inside the border
    # arena edge (where the walls would be: the rover must stay inside)
    outline('edge', 0.0, 0.0, A.LENGTH, A.WIDTH, (1, 1, 1, 1), 0.0)
    # berm midpoint
    bx, by = A.BERM_CENTRE
    vis.append(_box_visual('berm_mid_a', bx, by, 0.15, 0.02, (1, 1, 1, 1)))
    vis.append(_box_visual('berm_mid_b', bx, by, 0.02, 0.15, (1, 1, 1, 1)))
    return f"""
    <model name="zone_markings">
      <static>true</static>
      <link name="link">{''.join(vis)}
      </link>
    </model>"""


def rock_sdf(i, r, rng):
    g = rng.uniform(0.35, 0.55)
    tint = (g, g * 0.97, g * 0.92)
    rx, ry = r.d / 2, r.d / 2 * rng.uniform(0.8, 1.0)
    yaw = rng.uniform(0, math.pi)
    geom = f'<ellipsoid><radii>{rx:.3f} {ry:.3f} {r.h:.3f}</radii></ellipsoid>'
    return f"""
    <model name="rock_{i}">
      <static>true</static>
      <pose>{r.x:.3f} {r.y:.3f} 0 0 0 {yaw:.3f}</pose>
      <link name="link">
        <collision name="collision"><geometry>{geom}</geometry></collision>
        <visual name="visual"><geometry>{geom}</geometry>
          <material><ambient>{tint[0]:.2f} {tint[1]:.2f} {tint[2]:.2f} 1</ambient>
                    <diffuse>{tint[0]:.2f} {tint[1]:.2f} {tint[2]:.2f} 1</diffuse></material>
        </visual>
      </link>
    </model>"""


def world_sdf(out, rocks, craters, rover_model, seed):
    hm = os.path.join(out, 'heightmap.png')
    diffuse = os.path.join(out, 'sand_diffuse.png')
    normal = os.path.join(out, 'sand_normal.png')
    size = f'{HM_X} {HM_Y} {HM_Z}'
    pos = f'{A.LENGTH / 2} {A.WIDTH / 2} {-SURFACE}'
    rng = np.random.default_rng(seed + 1)
    rocks_xml = ''.join(rock_sdf(i, r, rng) for i, r in enumerate(rocks))
    ground = ground_collisions(out, craters)
    return f"""<?xml version="1.0"?>
<!-- Generated by rover_sim/make_world.py: Shaastra 2027 CAT arena, 9 x 5 m, no walls.
     Arena frame: origin at the arena's bottom-left corner (as drawn in the PDF),
     x along the 9 m side, y along the 5 m side, sand surface at z = 0. -->
<sdf version="1.9">
  <world name="cat_arena">
    <physics name="2ms" type="ignored">
      <max_step_size>0.002</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>

    <gravity>0 0 -9.81</gravity>
    <scene>
      <ambient>0.45 0.45 0.45 1</ambient>
      <background>0.08 0.08 0.1 1</background>
      <shadows>true</shadows>
      <grid>false</grid>
    </scene>
    <light type="directional" name="sun">
      <cast_shadows>true</cast_shadows>
      <pose>4.5 2.5 10 0 0 0</pose>
      <diffuse>0.9 0.9 0.85 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.4 0.3 -0.9</direction>
    </light>

    <model name="sand">
      <static>true</static>
      <link name="link">
        <!-- what the wheels touch (Gazebo here cannot collide with heightmaps) -->{ground}
        <!-- what the sensors and the GUI see -->
        <visual name="visual">
          <geometry><heightmap>
            <use_terrain_paging>false</use_terrain_paging>
            <texture><diffuse>{diffuse}</diffuse><normal>{normal}</normal><size>1.5</size></texture>
            <uri>{hm}</uri><size>{size}</size><pos>{pos}</pos>
          </heightmap></geometry>
        </visual>
      </link>
    </model>
{markings_sdf()}
{rocks_xml}
{rover_model}
  </world>
</sdf>
"""


def build(out, rocks, craters, rover_model, seed, layout_name, start):
    os.makedirs(out, exist_ok=True)
    h = heightmap(craters, seed)
    img = np.round(h / HM_Z * 255).astype(np.uint8)
    # Gazebo stretches the image between its lowest and highest pixel. Pin one corner
    # pixel (0.5 m outside the arena) to each end so pixel -> height is exactly as above;
    # without this the sand surface came out 16.5 cm too high for the sensors.
    img[0, 0], img[-1, -1] = 255, 0
    Image.fromarray(img, 'L').save(os.path.join(out, 'heightmap.png'))
    write_textures(out)
    path = os.path.join(out, 'world.sdf')
    with open(path, 'w') as f:
        f.write(world_sdf(out, rocks, craters, rover_model, seed))
    with open(os.path.join(out, 'layout.yaml'), 'w') as f:
        yaml.safe_dump({
            'layout': layout_name, 'seed': seed,
            'frame': 'arena: origin bottom-left corner, x along 9 m, y along 5 m',
            'start': {'x': round(start[0], 3), 'y': round(start[1], 3), 'yaw': round(start[2], 3)},
            'rocks': [{k: round(v, 3) for k, v in vars(r).items()} for r in rocks],
            'craters': [{k: round(v, 3) for k, v in vars(c).items()} for c in craters],
        }, f, sort_keys=False)
    return path
