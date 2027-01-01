# rover_sim: the CAT arena in Gazebo, with this rover

Gazebo Harmonic simulation of the Shaastra 2027 Caterpillar Autonomy Challenge arena,
built to the problem statement PDF, with this rover's real sizes, sensors and
**the same ROS topic names as the real rover**, so Nav2 and the autonomy run unchanged.
Runs on the laptop (ROS 2 Jazzy).

## Run it

```bash
cd ~/Robotics-workspace/autonomy_ws
colcon build --symlink-install --packages-select rover_autonomy rover_camera rover_sim
source install/setup.bash
ros2 launch rover_sim sim.launch.py
```

Drive by hand in a second terminal (after `source install/setup.bash`):

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

| Option | Meaning |
|---|---|
| `seed:=42` | repeat one obstacle field and start exactly (default: new every launch) |
| `layout:=pdf` | the field drawn in the PDF (default `random`) |
| `start:=1.0,4.0,0.0` | start at x, y in metres and heading in radians (default: random in the starting zone) |
| `gui:=false rviz:=false` | no windows (tests) |
| `show_truth:=false` | do not draw the true rocks/craters in RViz |
| `known_start:=false` | do not publish `map -> odom` at the true start (for testing localisation) |
| `clock_hz:=100` | sim clock at 100 Hz instead of every physics step (~500 Hz): every node handles every clock message, a load the real rover does not have; lighter on the laptop |

Each launch prints the seed and start pose and writes the world and `layout.yaml`
(true positions of everything) to `~/.ros/rover_sim/run/`.

## Travel autonomy in the sim

```bash
ros2 launch rover_sim sim.launch.py autonomy:=true            # random field
ros2 launch rover_sim sim.launch.py autonomy:=true seed:=3    # a field again
ros2 launch rover_sim sim.launch.py autonomy:=true layout:=pdf
```

This runs the REAL travel stack (`rover_autonomy/launch/travel.launch.py`, the same
files the rover uses) on the simulated rover:

1. the arena frame locks in at the start pose (on the real rover: after the RC lock-in,
   at least 0.75 m from the starting zone's walls)
2. the gyro bias is measured while the rover stands still
3. one slow turn on the spot, so the (front-only) camera has seen all round the start
4. it drives into the excavation zone, stops facing back toward the start (bucket into
   the zone), "digs" 5 s, then drives to the berm target in the construction zone,
   avoiding the rocks and craters its camera finds on the way

How it drives: the Smac lattice planner plans with the rover's real rectangle and
skid-steer moves (straight runs joined by turns on the spot: a skid-steer rover slides
sideways on arcs, which the wheels cannot measure). The centre keeps ~1 m off the
walls. Each stopping spot is picked from a list against what the rover has found so
far (its whole turning circle must be clear) and re-checked while driving.

Before each excavation stop it halts 0.6 m short of the zone facing in, so the camera
maps the zone first.

Speed comes from the wheels and from the colour camera watching the sand go by
(`ground_flow`, in the sim as on the rover), and `tip_guard` stops the rover and backs
it off when it tilts, turns its wheels without turning, or is pinned (see
rover_autonomy/README.md).

Evening check (2027-01-01, after the Pi-load fixes: 50 Hz gyro, one Nav2 process,
gyro bias by arrival + lag, EKF lagged data): PDF + seeds 1-11 gave 9 x 250, seed 9
220 (one touch at its 1.02 m gap, from a free_start move, fixed since), seeds 1 and
10 0 (no touch; tight gaps), seed 7 0. Re-run on the final code: seeds 1, 9, 10 all 250. Start pose 10 cm / 3-4 deg off: 3 of 3 x 250.
Nav2 + rover nodes capped to Pi 4 speed (cgroups): seeds 4, 10 and the PDF's 250,
seed 6 250, seed 12 0 (stuck, no touch); before the gyro fix the same caps gave
0.5-1.7 m of position error and edge touches.

Last check (2027-01-01 afternoon, 12 fields: the PDF's + seeds 1-11): 11 reached both
zones clean (250), the PDF's included; no rock touched, no crater entered and no edge
touched on any field. Seed 7 stopped safely at 0: its only route passes 0.83 m between
a rock and the arena edge, less than the 0.78 m rover plus its padding, so the planner
finds no path and the rover waits instead of squeezing past. Three new fields after
that (seeds 12-14): 12 and 14 clean (250); 13 (widest route 1.07 m) stopped safely at
0. Fields whose widest route is ~1.0-1.1 m are borderline (seed 9, 1.02 m, got through;
7 and 13 did not). Worst position error per run 0.08-0.40 m. Fixed on the way there (all found in these runs, all apply to the
real rover too): rocks vanishing from the map (2D camera layer, now 3D), craters
mapped ~50 % too wide (now their true size from 0.6 m and 1.5 m), recovery turns on
the spot swinging corners into rocks (now wait only), the rover wedged beside rocks
for minutes (planner vs controller padding, start freeing), and a sim bug that hid
every excavation-zone crater from the depth camera (below). See rover_autonomy/README.md,
"Staying off rocks". Known limits:
- Gaps narrower than ~0.9 m (rover 0.78 m + padding) are not driven through, and the
  map can close a gap a few cm wider: mapped rocks reach ~3-5 cm past their base,
  and position error (up to 0.4 m over a run) moves marks seen long ago.
- Shallow craters (15 cm) are flagged only where the bowl is more than drop_z = 10 cm
  deep; the outer ring comes from an 8 cm grow. Re-check once the real camera tilt is
  measured (rover_camera/config/depth_obstacles.yaml, cam_pitch_deg).
- The sim cannot prove the camera speed on real sand (light, the rover's own shadow,
  blur) or the real chassis's shaking: check both on the rover with teleop first.

`start_error:=dx,dy,dheading_deg` gives the stack a deliberately wrong start pose.
(A constant start error shifts the whole map the same way, so it misses the zones
rather than hitting rocks.)

A judge (`mission_judge`, checking only) scores the run against the true layout like
the PDF does: rock hit -30, crater crossed -30, arena edge crossed -50 (a wall ram),
travel autonomy +250. It prints the result at the end and saves `judge.yaml` next to
`layout.yaml`. It also reports how far the rover's own position estimate was from the
truth. RViz shows the costmap (what the rover has found), the planned path and the
rover's footprint; the grey true rocks and brown true craters are drawing only.

`mission:=false` runs everything but the mission: give goals with RViz "2D Goal Pose".

## The arena (from the PDF)

Arena frame = ROS `map` = Gazebo world: origin at the arena's **bottom-left corner**
as the PDF draws it, x to the right along the 9 m side, y up the drawing along the
5 m side, sand surface at z = 0. (The PDF measures from the top-left corner, Y down:
x = X, y = 5 - Y.)

| Zone | x (m) | y (m) |
|---|---|---|
| Starting zone (no rocks or craters) | 0 - 2 | 3 - 5 |
| Construction zone | 0 - 2 | 0 - 1.5 |
| Berm target 1.25 x 0.9 m, midpoint | 1.0 | 0.75 |
| Obstacle zone | 2 - 7.5 | 0 - 5 |
| Excavation zone | 7.5 - 9 | 0 - 5 |

- **No walls** (the rules ban using them; the sim has none). A white line marks the edge.
- **Boulders**: at least 3 in the obstacle zone, 30-40 cm across, 12-35 cm high; one may
  sit between the starting and construction zones (as in the PDF); smaller ones may be in
  the excavation zone.
- **Craters**: at least 3 in the obstacle zone, 40-50 cm wide, 10-25 cm deep, dug into the
  sand with a small rim; maybe one in the excavation zone. Wheels really drop in.
- Every random field is checked: the rover (0.78 m wide) can still get from the starting
  zone to the excavation zone and back to the construction zone, and the straight line
  across is blocked, so it has to steer (the PDF's "slalom").
- The rover starts at a random position **and heading** inside the starting zone, at
  least 0.75 m from its two walls (where the operator RCs it before the lock-in).
- The zone markings in Gazebo are thin coloured outlines lying on the sand (like tape);
  RViz shows the zones filled. The colour camera and the lidar do not see them
  (visibility flags), but this Gazebo's **depth** camera ignores those flags: the
  earlier filled zone boxes, 1 cm above the sand, hid every crater in the excavation
  zone from it (found 2027-01-01). Outlines lie over no crater.

## The rover

Built from the same files as the real one, so a new measurement changes both:

- sizes, wheels, lidar position: `rover_autonomy/urdf/rover.urdf.xacro`
- D435i position and tilt: `rover_camera/config/depth_obstacles.yaml`

Skid steer (4 driven wheels). In the sim, as on the real rover on sand, spinning in place
slips a lot: commanded 0.8 rad/s gives about 0.3 rad/s. Straight driving matches.
Tune the wheel friction in `rover_sdf.py` once the real spin test is done.

| Topic | What |
|---|---|
| `/cmd_vel` | in: drive (same as `esp32_bridge` on the real rover) |
| `/odom`, TF `odom -> base_link` | wheel odometry (like the encoders) |
| `/scan` | lidar, frame `laser`, 7 Hz, 0.15-12 m, 37 cm above the sand |
| `/camera/camera/depth/image_rect_raw`, `.../camera_info` | depth 480x270 @ 15 Hz (metres, 32FC1) |
| `/camera/camera/color/image_raw` | colour 424x240 @ 15 Hz |
| `/camera/camera/gyro/sample`, `.../accel/sample` | D435i IMU in its optical axes, 200 Hz |
| `/camera/points_lite`, `/camera/obstacles`, `/camera/drops` | from the real `depth_obstacles` node |
| `/ground_truth/odom` | true pose in the arena frame: **checking only, never for autonomy** |
| `/arena/zones` | zone drawing for RViz |

## How it is built

- `rover_sim/arena_spec.py`: zones, the PDF layout, random layouts, the drivable-path check
- `rover_sim/make_world.py`: heightmap (what sensors see), flat boxes + one mesh per crater
  (what wheels touch: this Gazebo build cannot collide with heightmaps), rocks, markings
- `rover_sim/rover_sdf.py`: the rover model, sensors, DiffDrive and ground-truth plugins
- `config/bridge.yaml`: Gazebo to ROS topic names
- `launch/sim.launch.py`, `rviz/sim.rviz`
