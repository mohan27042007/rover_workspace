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

Each launch prints the seed and start pose and writes the world and `layout.yaml`
(true positions of everything) to `~/.ros/rover_sim/run/`.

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
- The rover starts at a random position **and heading** inside the starting zone.
- The coloured zone markings are visible in Gazebo and RViz but **not** to the rover's
  sensors (Gazebo visibility flags).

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
