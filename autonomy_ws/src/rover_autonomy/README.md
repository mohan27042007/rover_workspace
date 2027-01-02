# rover_autonomy: SLAM + Nav2 + autonomous exploration

Hardware: Raspberry Pi 4 (Ubuntu 22.04 + ROS 2 Humble; Jazzy also handled), RPLidar,
ESP32, 2x BTS7960, 4WD skid-steer.

```
                      Raspberry Pi 4
 RPLidar --USB--> rplidar_node --/scan--> slam_toolbox --/map, map->odom--> Nav2
                                     \--> rf2o (if no encoders) --odom->base_link
 Nav2 --/cmd_vel--> esp32_bridge --USB serial "V l r"--> ESP32 --PWM--> BTS7960 x2
                                <------ "E ticks ticks ms" ------
 frontier_explorer: /map -> picks unexplored edge -> Nav2 goal -> repeat
 Laptop (same Wi-Fi, same ROS_DOMAIN_ID): RViz only
```

---------------------------------------------------------------------------

## STEP 0: Wiring and power (do not skip)

| BTS7960 pin | LEFT driver (FL+RL) | RIGHT driver (FR+RR) |
|---|---|---|
| RPWM | GPIO 25 | GPIO 19 |
| LPWM | GPIO 26 | GPIO 18 |
| R_EN + L_EN | GPIO 27 | GPIO 27 (all four EN on one pin) |
| VCC | ESP32 3V3 | ESP32 3V3 |
| GND | ESP32 GND | ESP32 GND |

| Encoder (rear motors) | RL motor -> ESP32 | RR motor -> ESP32 |
|---|---|---|
| C1 (A) | GPIO 32 | GPIO 13 |
| C2 (B) | GPIO 33 | GPIO 14 |
| VCC / 3V3 | 3V3 | 3V3 |
| GND | GND | GND |

* Power BTS7960 **VCC from the ESP32 3.3V pin**, not 5V. The module's input buffer
  (74HC244) at 5V does not reliably read 3.3V signals; at 3.3V it does.
* Each side: the 2 motors in parallel on M+ / M-. Motor battery to B+ / B-.
* The Pi gets its **own 5V/3A buck converter**. Motor current spikes will otherwise
  brown out the Pi mid-run and it reboots. Common GND everywhere.
* ESP32 and RPLidar plug into the Pi's USB ports.
* Encoders: power them from 3.3V (never 5V). Internal pull-ups are enabled in firmware;
  add 4.7k from C1/C2 to 3V3 only if counts jump around while the wheel is still.

## STEP 1: Flash the ESP32

1. Open `firmware/rover_esp32/rover_esp32.ino` in Arduino IDE (board: ESP32 Dev Module).
2. Edit the pin block if your wiring differs. Set `HAS_ENCODERS 1` only if you have encoders.
3. Upload. Serial Monitor at 115200 should print `READY` and a stream of `E 0 0 ...` lines.
4. **Wheels off the ground.** Type `P 120 120` and press Enter repeatedly. Both sides must spin
   FORWARD (the command stops after 0.5 s; that's the watchdog). If a side runs backwards, flip
   `L_MOTOR_INVERT`/`R_MOTOR_INVERT`. If you have encoders, ticks must INCREASE going
   forward; otherwise flip `*_ENC_INVERT`.
5. Close the Serial Monitor (the Pi needs the port).

## STEP 2: Install on the Pi

```bash
sudo apt update
sudo apt install -y python3-serial python3-numpy ros-humble-xacro \
  ros-humble-robot-state-publisher ros-humble-slam-toolbox \
  ros-humble-navigation2 ros-humble-nav2-bringup ros-humble-rplidar-ros \
  ros-humble-teleop-twist-keyboard
sudo usermod -aG dialout $USER     # serial port access, then LOG OUT and back in

mkdir -p ~/rover_ws/src && cd ~/rover_ws/src
# copy the rover_autonomy folder here
git clone -b ros2 https://github.com/MAPIRlab/rf2o_laser_odometry.git   # only needed without encoders
cd ~/rover_ws
colcon build --symlink-install
echo "source ~/rover_ws/install/setup.bash" >> ~/.bashrc
echo "export ROS_DOMAIN_ID=7" >> ~/.bashrc          # same number on your laptop
source ~/.bashrc
```
(Pi 4 RAM is tight for compiling rf2o. If the build gets killed, use
`colcon build --symlink-install --parallel-workers 1`.)

Find stable port names (they don't swap after a reboot, unlike ttyUSB0/1):
```bash
ls -l /dev/serial/by-id/
```
Use those full paths for `esp_port:=` and `lidar_port:=` in every command below.

## STEP 3: Set your robot's numbers

* `urdf/rover.urdf.xacro`: wheel radius, track, **lidar x/y/z from the centre of the
  wheels at ground level**.
* `config/nav2_params.yaml`: both `footprint:` lines = [[+L/2, +W/2], ...] of your rover's
  outer size, plus ~2 cm.
* `config/robot.yaml`: `wheel_radius`, `ticks_per_rev` (encoders only).
* Rebuild after edits: `cd ~/rover_ws && colcon build --symlink-install`.

## STEP 4: Test the hardware layer

```bash
ros2 launch rover_autonomy bringup.launch.py esp_port:=<esp> lidar_port:=<lidar>
```
Second terminal: `ros2 run teleop_twist_keyboard teleop_twist_keyboard`.
* `i` forward, `j`/`l` turn in place. Check the directions are correct.
* `ros2 topic hz /scan` should show 5-10 Hz. `ros2 topic hz /odom` should show 10 Hz.

**Laptop RViz** (`rviz2`): Fixed Frame `odom`. Add: RobotModel (topic /robot_description),
LaserScan (/scan; if no points show, set its Reliability to Best Effort), TF.
Put a box 1 m **in front** of the rover. It must appear in front of the model in RViz. If it
shows behind, set `laser_yaw` to `${pi}` in the xacro. If left/right are mirrored, set
`'inverted': True` in bringup.launch.py.

## STEP 5: Calibrate (this decides how well it navigates)

1. **pwm_min**: with the bridge stopped, use Serial Monitor: `P 40 -40`, `P 50 -50`... and find
   the lowest value where the rover **turns in place** on your floor. Turning needs more torque
   than driving straight. Put it in `pwm_min` (add +5).
2. **max_wheel_speed**: send `P 255 255` repeatedly for 2 s on the floor and measure the
   distance, then max_wheel_speed = metres / seconds.
3. **ticks_per_rev**: start the bridge-free Serial Monitor, mark one wheel, turn it by hand
   exactly 10 turns forward and read how much the `E` count for that side went up. Divide by
   10. Do both sides; they should match within a few %. Put it in `ticks_per_rev` (with `.0`).
4. **wheel_separation**: spin in place 5 full turns with teleop and watch
   `ros2 topic echo /odom`. New = old x (odom angle / real angle). Skid-steer usually lands
   at 1.3-1.8x the measured track.

## STEP 6: Live mapping + you give goals

```bash
ros2 launch rover_autonomy autonomy.launch.py esp_port:=<esp> lidar_port:=<lidar>
```
RViz on the laptop: Fixed Frame `map`. Add Map (/map), Map (/global_costmap/costmap,
color scheme costmap), Path (/plan). Click **2D Goal Pose** anywhere and the rover plans and
drives there while the map grows.

## STEP 7: Full autonomous exploration

```bash
ros2 launch rover_autonomy autonomy.launch.py explore:=true esp_port:=<esp> lidar_port:=<lidar>
```
The rover drives to the edges of the unknown area until nothing is left. Then it saves
`~/maps/explored_map.{posegraph,data,pgm,yaml}` and returns to where it started.
In RViz add MarkerArray `/explore/frontiers` to see what it's going for.

Save the map manually at any time:
```bash
mkdir -p ~/maps
ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph "{filename: '$HOME/maps/home'}"
ros2 run nav2_map_server map_saver_cli -f ~/maps/home
```

## STEP 8: Navigate later in a saved map

Place the rover where it **started** mapping, facing the same way, then:
```bash
ros2 launch rover_autonomy autonomy.launch.py mode:=localization map:=~/maps/home esp_port:=<esp> lidar_port:=<lidar>
```

## Competition: travel autonomy (`travel.launch.py`)

No SLAM and no walls (the rules forbid navigating by the walls): the arena frame is
fixed once at the start ("lock-in"), heading comes from the D435i gyro (bias measured
while the rover stands still), speed from the rear wheel encoders AND from the colour
camera watching the sand go by (`rover_camera` `ground_flow`, runs on the camera Pi),
and rocks and craters from the depth camera on the way. Try it in the sim first:
`ros2 launch rover_sim sim.launch.py autonomy:=true` (see rover_sim/README.md).

Why the camera speed: the wheels only say how fast they turn. Pinned against a rock
too tall to climb they keep turning, and in curves the rover slides sideways; both
used to carry the position estimate away (in the sim up to 2.7 m). With the camera
speed in the EKF the worst error over a run is 0.2-0.45 m.

`tip_guard` watches for trouble and stops the rover: tilt from the D435i accelerometer
(> 10 deg for 0.3 s: climbing a rock, a wheel in a crater), wheels turning on the spot
while the gyro says no turn, and wheels driving while the camera says the ground does
not move (pinned). `travel_mission` then backs off the way it came (0.35 m, or turns
back), the spot is marked in both costmaps (`hazard_layer`) and it plans again.
`tip_guard` also hands the wheel odometry to the EKF (`/odom/checked`) with one fixed
variance, worthless while pinned and firm while the wheels stand still.
Light touches barely tilt the chassis (2-8 deg), so the tilt alarm only catches real
climbs. Tune on the real rover from `ros2 topic echo /tip_guard/tilt` (normal driving
on sand vs the 10 deg alarm) and `/camera/ground_flow` (must follow the true speed).

Staying off rocks beside the rover (each touch is -30; all found in the sim, 2027-01-01):
- The camera layer is 3D (`VoxelLayer`). A flat layer cleared every cell under the
  camera's rays to the sand behind a low rock, so rocks vanished from the map as they
  left the view and the rover later turned a corner into them.
- Padding: 6 cm for the planner (global costmap), 3 cm for the controller and the
  recovery checks (local costmap). The planned path then keeps a few cm more than the
  controller checks for. With one padding for both, the controller refused paths the
  planner had found clear, and the rover sat for minutes beside rocks.
- RPP look-ahead 0.30 m: a longer one cuts inside the planner's 0.5 m-radius curves.
- Craters are mapped at their true size: `depth_obstacles` fills only the part hidden
  behind a crater's near rim (per image column, at most 0.5 m), and `arena_filter`
  grows the seen drops 8 cm for the shallow outer ring. The earlier fill (every drop
  copied 30 cm back toward the rover) mapped 46 cm craters ~70 cm wide and closed gaps.
- Nav2 recovery is a wait only, never a turn on the spot: a stuck rover is usually
  stuck beside a rock, and the turn swings its corners into it.
- `travel_mission` frees a wedged rover before the next goal: when the planner reports
  its start blocked ("Start occupied", e.g. the heading it snaps to puts a corner on a
  mark), or the controller refused every move while the rover stood still (a planned
  curve would swing a rear corner into a rock right beside it). It makes the smallest
  checked move that gives a clear start: a turn on the spot and/or up to 0.3 m forward,
  or back up only over its own track (nothing watches behind the rover).

Brain Pi CPU (Pi 4): tested in the sim with every rover node capped by Linux cgroups
to a Pi 4's speed (4 cores at ~1/10 of a laptop core each; camera nodes capped like
the camera Pi). With 8 separate Nav2 processes and a 200 Hz gyro topic the brain was
about 2x overloaded: the position error grew to 0.7-1.5 m and the rover touched the
edge. Now `gyro_bias` publishes `/imu/gyro` as the 50 Hz mean of the 200 Hz samples
(the EKF runs at 30 Hz) and all Nav2 servers run in one process (`nav2.launch.py`,
`use_composition:=false` for one process each). Two things a loaded Pi broke, fixed:
- `gyro_bias` counted gyro samples as "standing still" as soon as they came in, but
  the wheel odometry came in late, so the start of every turn on the spot went into
  the bias: 0.3 deg/s of heading drift, 1-1.7 m off by the end. It now counts a
  sample only once "still" odometry has kept coming for 0.5 s after it (this Pi's
  clock only) and never one turning faster than 0.05 rad/s.
- the EKF drops measurements older than its last step (33 ms) unless
  `smooth_lagged_data` is on; the camera speed comes from the camera Pi late. On now
  (`config/ekf.yaml`, 1 s of history).
Check on the real Pi with `htop` during a run: if it sits near 400 %, tell someone
before the competition.

On the rover, after the RC lock-in in the starting zone (centre at least 0.75 m from
its walls), with the pose in the arena frame (origin = bottom-left corner of the PDF
drawing, x along the 9 m side, heading in radians, 0 = facing the excavation side),
on the brain Pi (our copy is `~/brain_ws`; the friend's `~/rover_ws` is not used):
```bash
T=~/brain_ws/src/rover_autonomy/scripts
$T/travel.sh start start_pose:=1.0,4.0,0.0 autostart:=false   # runs on if Wi-Fi drops
$T/travel.sh go          # "hands free": the mission starts (or START in Rover Control)
$T/travel.sh status      # last mission lines       $T/travel.sh log   # follow the log
$T/travel.sh stop        # stops the rover and the recording
```
Close the Rover Control app first (it holds the ESP32's port; `start` says so), then
open it again once the travel stack runs: it then shares the ESP32 through the wheel
bridge (`esp32_bridge`: `/esp32/rx`, `/esp32/tx`) and shows the cameras, a status panel
(Pis, ESP32, lidar, depth camera, cameras, gyro, EKF) and a mission bar:
- `WAITING_START`: START starts the mission (same as `travel.sh go`).
- While the autonomy drives, the driving keys are ignored; arm and bucket always work.
  STOP (Space) pauses it: the wheels are held at 0 and the keys drive; RESUME hands back.
- At the excavation zone (`operator_dig:=true`, the `travel.sh` default) the mission
  waits: DIG NOW, the wheels, arm and bucket are yours (the wheel encoders keep
  counting, so the rover still knows where it is). CONTINUE hands back and it drives
  to the construction zone; the dig time does not count against `run_timeout`.
  `operator_dig:=false` is the 5 s stand-in (the sim default).
- At the construction zone (DONE): DUMP NOW, the controls are yours.
- Indoors on a shiny floor add `camera_speed:=false`: the camera ground speed read 63 %
  of the real speed on the lab's white tiles (reflections, faint texture), and the EKF
  trusts it 25x more than the wheels, so the rover thought it had gone 1.31 m after 2 m.
  Off, the EKF uses wheels + gyro only. On sand (the competition) leave it on.
`start` checks the gyro (from the camera Pi) and the lidar, and restarts the lidar
once if it hangs at start (it sometimes does). Every run records a rosbag in
`~/travel_runs/<date_time>/` (~40 MB/min). Afterwards, against a tape measure:
```bash
python3 $T/check_run.py ~/travel_runs/<date_time> --tape 2.0      # or --turn 90
```
prints what the wheels, the camera, the EKF and the gyro each think the rover did,
and the `ticks_per_rev` / `wheel_separation` (`config/robot.yaml`) that would fix it.
Settings: `config/arena.yaml` (zones, stopping spots, timeouts), `config/nav2_travel.yaml`.

Real rover facts (2027-01-01):
- The lidar is mounted turned round (its 0 deg faces the rover's back): `laser_yaw`
  = pi in `urdf/rover.urdf.xacro`. `arena_filter` drops lidar points that land on
  the rover itself (body box +-0.37 x +-0.39 m + 3 cm).
- The D435i is calibrated: 0.432 m up, 23.7 deg down, 0.20 m forward, centred
  (`rover_camera/config/depth_obstacles.yaml`, from `calibrate_floor`).
- `gyro_bias` runs on the camera Pi next to the D435i (its raw IMU in Python was
  too much for the brain) and sends `/imu/gyro` at 50 Hz + `/imu/accel` at 25 Hz.
  `travel.launch.py` starts it only in the sim (`gyro_bias:=true` to force it).
- The rover outline, around the wheel centre: the body +-0.37 (camera end / back) x
  +-0.39 m, plus the bucket part at the back, out to -0.65 m and +-0.22 m wide (tape,
  2027-01-02: bucket 0.64 m out with the arm at 15 deg and the bucket lifted out flat;
  bucket + servos ~0.40 m wide). Set in `config/nav2_travel.yaml` (2 footprints),
  `travel_mission` (`rear_length`, `rear_half_width`), `arena_filter`
  (`body_rear_length`, `body_rear_half_width`) and `rover_sim/mission_judge.py`: change
  them together. `tip_guard` keeps the body box on purpose: it marks the ground just past
  the wheels, where the rock or crater is (under the raised bucket when backing up);
  `travel_mission` passes over marks under the body or the bucket when it starts a move.

## Odometry source

Default is wheel encoders (`HAS_ENCODERS 1`, `odom_source:=encoders`), so rf2o is not needed.
No encoders? Flash with `HAS_ENCODERS 0` and add `odom_source:=laser` to every launch command.

---------------------------------------------------------------------------

## Troubleshooting

| Symptom | Fix |
|---|---|
| Lidar timeout / no scan | wrong `lidar_baud`: A1/A2M8 = 115200, A2M12/A3 = 256000, C1 = 460800 |
| Rover hums but doesn't turn | raise `pwm_min`; raise `rotate_to_heading_angular_vel` |
| Map smears or doubles when turning | turn slower (`max_velocity` z in velocity_smoother to 0.8); laser odom fails with fast rotations |
| "Timed out waiting for transform map->..." | SLAM not running yet or no /scan; check `ros2 run tf2_tools view_frames` |
| Nav2 nodes fail to activate on Jazzy | check `ros2 topic echo /rosout` for the param name it complains about |
| Laptop doesn't see topics | same `ROS_DOMAIN_ID`, same Wi-Fi, router not isolating clients |
| Pi reboots when motors start | separate buck converter for the Pi (Step 0) |
| Explorer finishes too early | lower `min_frontier_size`; explorer won't see past glass/mirrors |
