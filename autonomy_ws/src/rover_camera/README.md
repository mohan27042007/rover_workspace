# rover_camera — camera Pi side

Runs on the camera Pi (a Pi 4 with the RealSense D435i). It starts the
RealSense driver with light settings and turns the depth image into small
point clouds in the rover's frame. Everything goes to the brain Pi over the
Ethernet cable.

## What it publishes

| Topic | What | Approx. size |
|---|---|---|
| `/camera/camera/depth/image_rect_raw` | depth image 480×270, 15 Hz, mm | ~31 Mbit/s |
| `/camera/camera/depth/camera_info` | lens model | tiny |
| `/camera/camera/gyro/sample` | gyro, 200 Hz (use this for yaw rate in the EKF) | ~0.5 Mbit/s |
| `/camera/camera/accel/sample` | accelerometer, 100 Hz | ~0.3 Mbit/s |
| `/camera/points_lite` | all valid points, every 4th pixel, in `base_link` | ≤ 12 Mbit/s |
| `/camera/obstacles` | points 10–70 cm above the ground | small |
| `/camera/drops` | points >10 cm below the ground (craters, edges), plus fill points (z = -0.6) for the part of a crater hidden behind its near rim | small |
| `/camera/ground_flow` | the rover's speed over the sand (forward + sideways, m/s) from the colour image (`ground_flow`, numpy only, a few % of one core; `ground_flow:=false` to switch off) | tiny |
| `/camera/camera/color/image_raw` | colour, on by default (`enable_color:=false` to switch off); stays on the camera Pi | ~37 Mbit/s if pulled over the cable |
| `/camera/camera/color/image_raw/compressed` | the front view: JPEG q50, 424×240, 15 Hz, made by the driver **only while someone watches** | ~1 Mbit/s |
| `/rear_camera/image/compressed` | rear Pi camera, JPEG 320×240, 10 Hz, **only while someone watches** | ~0.5 Mbit/s |

DDS sends a topic only to machines that subscribe to it, so the brain Pi
should subscribe only to what it uses (clouds + IMU).

## Network

The cable has fixed addresses:

| Machine | Interface | Address |
|---|---|---|
| brain Pi (laptop while testing) | `eth0`, NetworkManager profile `rover-link` (laptop `eno1`) | 10.10.0.1/24 |
| camera Pi | `eth0`, netplan `config/netplan/60-rover-link.yaml` | 10.10.0.2/24 |

No gateway on the cable, so internet and SSH stay on Wi-Fi.

The launch file pins this Pi's ROS traffic to the cable (`link_ip`,
default `10.10.0.2`) plus shared memory inside the Pi, with Fast DDS's
netmask filter on. So the camera Pi only ever sends to addresses on the
cable's subnet: camera data cannot leak onto Wi-Fi (competition router
≤ 4 Mbit/s), and **the brain needs no DDS setting at all**. Measured
2026-12-29: a receiver that also advertised its Wi-Fi address still got the
full rates, with 0.1 MB in 60 s on Wi-Fi. (Before the netmask filter, an
unpinned receiver dropped the whole link to ~1 Hz.)

Both machines need the same `ROS_DOMAIN_ID` (this project uses 7).

**Sync the clocks over the cable (chrony).** Measured 2026-12-29: both
machines said "synchronized" to internet NTP, yet the Pi was 76 ms ahead of
the laptop. That would make Nav2 place obstacles where they were 76 ms ago.
The camera Pi therefore takes its time only from the brain Pi over the cable:

    # brain Pi: keeps internet time when there is internet, serves the cable,
    # and keeps serving with no internet (competition)
    sudo apt-get install -y chrony
    sudo cp config/chrony/main-pi.conf /etc/chrony/conf.d/rover-link.conf
    sudo systemctl restart chrony

    # camera Pi: follows the brain Pi only, never jumps time backwards after boot
    sudo apt-get install -y chrony
    sudo cp /etc/chrony/chrony.conf /etc/chrony/chrony.conf.orig
    sudo cp config/chrony/camera-pi.conf /etc/chrony/chrony.conf
    sudo systemctl restart chrony
    chronyc sources        # expect: ^* 10.10.0.1

After this the camera Pi locked to the main role within seconds, at about
±0.05 ms. While the brain Pi itself is still slewing toward jumpy internet
servers (phone hotspot), its own clock can trail the time it serves by a
few ms. Offline (competition) there is nothing to slew toward.

## Camera Pi from a fresh SD card

1. Raspberry Pi Imager: **Ubuntu Server 24.04 LTS (64-bit)**, not Desktop
   (the desktop alone takes ~1.4 GB). Set user, Wi-Fi and SSH in Imager.
2. Packages (lean set, no recommends: 652 packages instead of 826):

       sudo systemctl disable --now unattended-upgrades apt-daily.timer apt-daily-upgrade.timer
       sudo apt-get update
       sudo apt-get install -y --no-install-recommends avahi-daemon libnss-mdns   # name.local over Wi-Fi
       # ROS apt source: https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html
       sudo apt-get install -y --no-install-recommends ros-jazzy-ros-base ros-jazzy-realsense2-camera \
           chrony python3-numpy v4l-utils iperf3 python3-colcon-common-extensions

   The OpenGL/X11 libraries in that list are hard dependencies of Intel's
   librealsense; they are only files, nothing of them runs at idle.
3. Copy this package to `~/camera_ws/src/rover_camera` and run once:

       ~/camera_ws/src/rover_camera/scripts/setup_camera_pi.sh

   It installs the udev rule (without it the IMU fails with "Permission
   denied" and the driver crash-loops), chrony (follow the brain only), the
   cable address, builds the package and enables the `rover-camera` service,
   so the camera starts at every boot. Safe to re-run after any change.

## Run

    ros2 launch rover_camera camera.launch.py                    # depth + IMU + clouds
    ros2 launch rover_camera camera.launch.py enable_color:=false # no colour / front view
    ros2 launch rover_camera camera.launch.py link_ip:=''        # don't pin to the cable

## Rear camera (Raspberry Pi Camera v1.3)

Watches the bucket for driving by hand. `rear_camera` (started by the same
launch file) reads the Pi camera's raw frames with `v4l2-ctl` and makes JPEGs
with OpenCV. Both were already on the camera Pi, so this needed no installs.
(The ROS `camera_ros`/libcamera driver crashes on a Pi 4: its helper process dies
with "A list of V4L2 controls requires a ControlInfoMap". Tried and removed
on 2026-12-31.)

- **On demand:** it only captures while someone subscribes to
  `/rear_camera/image/compressed`. First picture ~1–3 s after subscribing;
  it stops 3 s after the last viewer leaves.
- **Picture:** the sensor's own auto exposure, gain and white balance, plus a
  grey-world colour balance. Settings in `config/rear_camera.yaml` (size,
  fps, quality, flips if mounted upside down).
- **Measured on the camera Pi (2026-12-31):** 10.0 fps, ~0.5–0.65 Mbit/s,
  17 % of one core while watched (0 % when not), ~170 MB memory.
- The `ubuntu` user must be in the `video` group (`setup_camera_pi.sh` does it).

## Mounting the camera (2 minutes)

`config/depth_obstacles.yaml` holds the camera pose (`cam_x`, `cam_y`, `cam_z`,
`cam_pitch_deg`). Until calibrated these are **placeholders**; wrong values make
flat floor show up as obstacles or as craters. The same numbers also feed the
`base_link -> camera_link` TF the launch publishes, so clouds and TF agree.

1. Mount the camera level (no sideways roll), tilted down so the lower part of
   the view is floor. Put the rover on flat, open floor (nothing in the lower
   half of the view for ~2 m).
2. Tape-measure where the lens sits relative to the rover centre: `cam_x`
   (forward, m) and `cam_y` (left, m).
3. On the camera Pi (`ssh cam`), with the camera running:

       ros2 run rover_camera calibrate_floor --ros-args -p write:=true -p cam_x:=0.31 -p cam_y:=0.0
       ~/camera_ws/src/rover_camera/scripts/camera_ctl.sh restart

   It fits a plane to the floor and saves the lens height and tilt (tested on
   synthetic scenes with a box, a crater and noise: height within 1 mm, tilt
   within 0.01 deg). It refuses to save when the fit is poor (<60 % of the
   view on one plane or >10 mm residual), and warns if the camera is rolled
   by more than 2 deg. Without `write:=true` it only measures.

## How the brain uses it

Nav2 on the brain (`rover_autonomy/config/nav2_params.yaml`) has a separate
costmap layer `camera_layer` in both the local and global costmap, next to
the lidar's `obstacle_layer`:

| Source | Topic | Does |
|---|---|---|
| `camera_obstacles` | `/camera/obstacles` | marks things 10–70 cm tall |
| `camera_drops` | `/camera/drops` | marks craters / edges (floor >10 cm lower) |
| `camera_clear` | `/camera/points_lite` | clears what is gone (rays to every point incl. floor) |

Separate layer on purpose: the lidar head is ~37 cm up, its beams pass over
low rocks and craters, and in a shared layer they would clear what the camera
marked. Tested 2026-12-31 on the brain with live camera data: the layer
subscribed to all three and marked cells 0.4–1.8 m ahead.

The gyro (`/camera/camera/gyro/sample`, 200 Hz, frame
`camera_gyro_optical_frame`, TF via `base_link -> camera_link`) gives the travel
EKF its heading (bias removed by `rover_autonomy` `gyro_bias`), the accelerometer
gives `tip_guard` its tilt, and `/camera/ground_flow` gives the EKF the real speed
over the sand (see rover_autonomy/README.md, travel autonomy).

`ground_flow` is an optical mouse: two 32x32 cm patches of sand ~1.3 m ahead are
resampled top-down from the colour image (camera pose from TF, flat ground) and
compared frame to frame by phase correlation. In the sim it follows the true speed
within ~0.013 m/s. NOT yet checked on real sand: drive with teleop and compare
`ros2 topic echo /camera/ground_flow` with what the rover really does (light, the
rover's own shadow in the patch and blur are what could upset it). It logs how many
frames it matched every 30 s.

## Measured Pi to Pi (2026-12-31, real D435i on USB 2, 5 min, received on the brain)

| | Result |
|---|---|
| Depth 480×270 | 15.0 Hz, 31 Mbit/s, ~68 ms old (one USB 2 frame period), 0 gaps |
| Clouds | 15.0 Hz each, ~74 ms, 0 gaps |
| Gyro / accel | 199 / 101 Hz, 1.4–2.7 ms, ≤1 short gap each |
| Wi-Fi | 0.00 Mbit/s (all on the cable) |
| Camera Pi | driver 15–25 % + depth_obstacles 8–17 % of one core, 97 MB, 36–37 °C, no under-voltage |
| Clocks | camera Pi within 0.001 ms of the brain (chrony over the cable) |

USB 2 is enough for obstacle/crater detection (Nav2 updates its costmap at
5 Hz; 15 Hz depth gives 3 frames per update; 65 ms ≈ 3 cm at 0.5 m/s). USB 3
would only matter for colour + depth together or 30–90 fps.

## Measured earlier (2026-12-29, Pi 4 4 GB, USB 2 cable, received on the laptop)

| | Result |
|---|---|
| Depth | 15.0 Hz, 31 Mbit/s, ~39 ms camera-to-receiver, 0 gaps |
| Gyro / accel | 199.6 Hz / 101 Hz, ~1.5 ms old (worst ~50 ms), 0 bad stamps |
| Clouds | 15.0 Hz each, ~45 ms (depth + ~5 ms processing) |
| Pi load | ~150 MB RAM in total (PSS), ~35 % of one core, 44–54 °C |

Depth frames are ~65 ms old when they arrive (one frame period on USB 2).
That is real and correctly stamped, so Nav2 handles it through TF.

The driver's merged `/imu` topic (`unite_imu_method: 2`) put out stamps up to
~28 minutes wrong, 18 times in 40 s. It is switched off; use `gyro/sample`.

## Fits a Pi 4 with 2 GB

The whole stack ran inside a hard 300 MB memory cap with no swap
(`systemd-run --user --scope -p MemoryMax=300M -p MemorySwapMax=0`): memory
stayed at ~95 MB, no limit hits or out-of-memory kills, full rates.

The camera is not the problem; the desktop is. On the 4 GB Pi the Ubuntu
desktop programs use ~1.4 GB, which would leave ~250 MB on a 2 GB Pi. Use
**Ubuntu Server 24.04 (no desktop)** on the camera Pi (~300 MB idle).

## Start / stop

On the camera Pi the camera is the systemd service `rover-camera` (starts at
boot, restarts itself if it stops, 700 MB memory cap). `camera_ctl.sh`
drives it:

    scripts/camera_ctl.sh status | log | restart | stop | start

Without the service installed (e.g. testing on another machine) the same
script starts the launch in the background by hand (log in
`~/camera_ws/camera_run.log`).

## USB

Use a USB 3 port and a USB 3 cable. On USB 2 the D435i still works with these
settings (480×270 at 15 fps + IMU), but has no headroom for colour at the same time.
