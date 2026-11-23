# Rover Software Work Log — Caterpillar Autonomy Challenge 2026

Every task is logged in the same format:

> **Task title** → **Task** → **The issue we are facing** → **How this task solves it** →
> **What we are doing exactly** → **Effect on hardware / sensor placement** →
> **Solving process** (how it was solved, method used, files changed, how it was verified) → **Still open**

Status legend: ✅ done & verified in software · 🟡 done in software, needs a hardware test · ⏳ not started

| # | Task | Status |
|---|------|--------|
| 1 | Stop the rover when commands stop + ESP32 over USB serial | ✅ software / 🟡 firmware + robot test |
| 2 | Hallway test — can the horizontal lidar see localization targets? | ✅ tool + simulation / 🟡 real hallway test |
| 3 | Sandbox test — can a tilted lidar see craters and low boulders? | ✅ tool + simulation / 🟡 real sandbox test |
| 4 | ESP32 firmware for the USB link + bench test + Pi setup code | ✅ compiles + logic tested / 🟡 flash & wheels-up test |
| 5 | Full control-stack check (teleop → motors, odometry, EKF, Nav2) | ✅ 5 bugs fixed + verified in closed-loop sim / 🟡 calibrate + 3 checks on the robot |

---

## Task 1 — Stop the rover when commands stop, and move the ESP32 onto USB serial

**Date:** 2026-09-30 · **Status:** ✅ verified in software · 🟡 needs ESP32 firmware change + on-robot check

### Task
1. Make the real robot stop by itself whenever drive commands stop arriving (key released, laptop crash, WiFi drop, Nav2 stops).
2. Let `wifi_bridge` talk to the ESP32 over a USB cable instead of WiFi.

### The issue we are facing
- **Runaway rover.** `perception_guard` stored the last drive command and re-published it at 50 Hz **forever**.
  `twist_mux` does not send a zero when its inputs time out — it just goes quiet — so the guard kept the
  last "go forward" alive. The 0.5 s safety watchdog inside `wifi_bridge` never fired, because it
  always saw fresh messages. Result: press `w`, lose WiFi → the rover keeps driving until the battery dies
  or it hits the wall ("Ram the wall" = safety disqualification, rule 11b).
- **The laptop teleop hid the bug.** `custom_teleop` sent one message per key press and nothing on release,
  so the rover "worked" only *because* of the runaway behaviour. Fixing the guard alone would make
  driving stutter.
- **ESP32 on WiFi.** Motor control depended on the arena WiFi. The ESP32 radio is 2.4 GHz only, the rules
  let organisers switch 2.4 GHz off (Comm rule 3), and the provided routers are shared and busy. A WiFi
  hiccup = rover stops or jerks; no 2.4 GHz = rover can't move at all.

### How this task solves it
- The guard now forwards a command **only while it is fresh** (≤ 0.3 s old). When commands stop it sends
  **one explicit stop**, then goes silent — so `wifi_bridge`'s watchdog also works as a second layer.
- The laptop teleop now keeps re-sending the command at 10 Hz **while the key is held** and sends a stop
  when the key is released. Driving is smooth and releasing a key always stops the rover.
- `wifi_bridge` can use a USB serial link (`transport:=serial`) with the **same text protocol**, so the
  ESP32 firmware only has to swap WiFi-UDP reads/writes for `Serial`. WiFi is then only used between
  laptop and Pi.

### What we are doing exactly
Command chain on the robot (unchanged topology, fixed behaviour):
```
laptop custom_teleop ─/cmd_vel_teleop─► twist_mux ─/cmd_vel_raw─► perception_guard ─/cmd_vel_safe─► wifi_bridge ─USB serial (or UDP)─► ESP32
```
- `perception_guard`: new parameter `cmd_timeout` (default 0.3 s). Age is measured with the Pi's own
  clock at the moment a command is received (the laptop's clock may be off). Output messages get a fresh
  timestamp. It also now reads *all* queued perception UDP packets each cycle instead of one (no backlog).
- `custom_teleop` (laptop): a terminal can't report key release, only repeats of a held key (first repeat
  ≈ 500 ms after the press). The key counts as "held" while repeats arrive within 0.6 s; the command is
  re-published every 0.1 s; after release → one stop message, then quiet.
- `wifi_bridge`: new parameters `transport` (`udp` | `serial`), `serial_port` (default `/dev/esp32`),
  `serial_baud` (115200), `esp32_ip`, `esp32_port`. Serial mode reads newline-terminated lines, survives
  unplug/replug (retries every 1 s, logs an error), and caps its buffer if the baud rate is wrong.
  UDP mode behaves exactly as before, so nothing breaks until the firmware is switched.
- Launch: `real_hardware.launch.py` and `verify_odom.launch.py` accept `esp32_transport:=serial|udp`
  (default `udp` for now).
- `setup_udev.bash` now takes a device name: `./setup_udev.bash esp32`, `./setup_udev.bash lidar`,
  `./setup_udev.bash lidar_tilted`. It also matches the USB chip's **serial number**, because the RPLidar
  A1 and many ESP32 boards use the same CP2102 USB chip (same vendor/product ID) — without the serial
  number both would grab `/dev/lidar`.

**Line protocol (same on USB and WiFi), one message per line, `\n` terminated:**

| Direction | Message | Meaning |
|---|---|---|
| Pi → ESP32 | `M<left>_<right>` | motor PWM −255…255 (e.g. `M-127_-127`) |
| ESP32 → Pi | `E:<left_ticks>:<right_ticks>` | encoder counts |
| ESP32 → Pi | `I:<ax>:<ay>:<az>:<gx>:<gy>:<gz>:<qw>:<qx>:<qy>:<qz>` | raw MPU6050 + orientation |

**ESP32 firmware changes still needed** (the firmware is not in this repo — please commit it):
1. Replace the WiFiUDP receive/send with `Serial.readStringUntil('\n')` / `Serial.println(...)` at 115200 baud.
2. Keep an ESP32-side watchdog: no `M` line for 0.5 s → motors off (covers Pi crash / cable pulled).
3. Turn the ESP32 WiFi off (`WiFi.mode(WIFI_OFF)`) — saves power and 2.4 GHz airtime.

### Effect on hardware / sensor placement
- **ESP32 ↔ Pi USB cable.** Mount the ESP32 close to the motor drivers (short motor-signal wires) and run
  one short, strain-relieved USB cable to the Pi. Keep it away from motor power wires; a clip-on ferrite
  on the USB cable helps against motor noise.
- **Power / E-stop.** Powered from the Pi's USB, the ESP32 stays alive when the E-stop cuts the motor
  battery (the Pi is on its own battery per E-stop rule 8). That's good: it can still report and resume
  cleanly after reset. The E-stop must still cut the **motor drivers'** supply directly.
- **Ground.** The USB cable ties the Pi ground to the ESP32/motor-driver ground. Make sure the ESP32 and
  both motor drivers share one ground point so there is only one path.
- **Pi 5 USB power budget.** The Pi 5 limits all USB devices together to ~600 mA unless it is fed from a
  5 V / 5 A source (or `usb_max_current_enable=1` is set with a supply that can deliver it). ESP32 + one
  RPLidar is fine; ESP32 + two RPLidars may not be → use a 5 A supply or a powered USB hub.
- Port names after running `setup_udev.bash`: `/dev/esp32`, `/dev/lidar`, `/dev/lidar_tilted`.

### Solving process
**Method.** Reproduce the bug first, fix it, then prove the fix with the same test.
1. Wrote an end-to-end test (`teleop_ws/test_scripts/test_cmd_safety_chain.py`) that runs the *real*
   `twist_mux` (with our `twist_mux.yaml`), `perception_guard` and `wifi_bridge` (serial mode). The ESP32
   is faked on a **virtual serial port (pty)**: it records every motor line it receives and streams
   encoder + IMU lines back at 50 Hz. The test drives forward for 2 s at 10 Hz, then goes silent for 3 s
   (= laptop lost).
2. Ran it against the **old** guard (taken from git) → reproduced the runaway.
3. Changed the guard, the teleop and the bridge; built into a separate install folder; re-ran.
4. Tested the teleop key-hold logic by feeding it keystrokes through a pseudo-terminal: press `w`,
   wait 500 ms (auto-repeat delay), repeat at 30 Hz for 1.5 s, release.

**Results**

| Test | Old code | New code |
|---|---|---|
| Motor commands after the laptop went quiet | non-zero for the full 3 s, **never stopped** | `M0_0` after **0.30 s**, nothing non-zero afterwards |
| Encoder/IMU over serial → `/odom`, `/imu/data` | — | 426 / 426 messages in ~9 s ✅ |
| Teleop while key held (incl. 500 ms repeat delay) | 1 msg per key, 500 ms gap | 88 msgs in 2 s, largest gap **0.10 s** ✅ |
| Teleop after key release | no stop sent | stop sent after **0.57 s**, then silent ✅ |

**Files changed**
- `teleop_ws/src/perception_guard/perception_guard/perception_guard_node.py` — stale-command timeout, one-shot stop, fresh stamps, drain UDP queue
- `laptop_ws/src/laptop_teleop/laptop_teleop/custom_teleop.py` — 10 Hz re-publish while held, stop on release
- `teleop_ws/src/wifi_bridge/wifi_bridge/wifi_bridge.py` — `transport` parameter, serial link with reconnect, shared line protocol
- `teleop_ws/src/wifi_bridge/package.xml` — added `python3-serial`
- `teleop_ws/src/rover_bringup/launch/real_hardware.launch.py`, `verify_odom.launch.py` — `esp32_transport` argument
- `teleop_ws/setup_udev.bash` — named devices, serial-number matching, ttyACM support
- `teleop_ws/test_scripts/test_cmd_safety_chain.py` — **new** end-to-end test (rerun any time)

**How to rerun**
```bash
cd ~/Robotics-workspace/teleop_ws
source /opt/ros/jazzy/setup.bash && colcon build --symlink-install && source install/setup.bash
python3 test_scripts/test_cmd_safety_chain.py          # prints PASS / FAIL
```

**How to switch the robot to USB (after the firmware change)**
```bash
./setup_udev.bash esp32                                   # once
ros2 launch rover_bringup real_hardware.launch.py esp32_transport:=serial
```

### Still open
- ESP32 firmware: switch to `Serial`, add its own 0.5 s watchdog, WiFi off → **full code in Task 4**.
- On-robot check: wheels up, drive with `w`, pull the laptop's WiFi → wheels must stop within ~0.3–0.6 s.
- `rover_bringup/launch/teleop.launch.py` still starts `teleop_twist_keyboard` on `/cmd_vel` (ignored by `twist_mux`) — use the laptop `custom_teleop` instead.

---

## Task 2 — Hallway test: can the horizontal lidar see localization targets?

**Date:** 2026-09-30 · **Status:** ✅ test tool built + simulated · 🟡 needs the real hallway test (procedure below)

### Task
Find out how many lidar points a localization target (post / panel) gets at 2–10 m, and whether it shows
up as its own clean object — so we know if lidar-based localization from start-zone targets can work,
and how big the targets must be.

### The issue we are facing
- The rules ban using the arena **walls** for mapping, localization and collision avoidance, and the
  start position **and heading** are random. Nobody may tell the robot its orientation. So the robot must
  find its own position and heading from something we place: markers or beacons, only around the
  starting zone (max 4, below 60 cm).
- The berm / excavation corner is up to ~9.4 m from the start zone, so a target must be readable at ~10 m.
- The RPLidar A1 has only ~0.25–1° between beams: a thin pole far away can return just 1–2 points,
  and a target standing close to a wall merges with the wall into one blob.
- The lidar does not count as a camera (camera score: 0 cams = 120 pts) and sees 360°, so it doesn't
  need to turn around to see the start zone — *if* targets are visible far enough.

### How this task solves it
- Gives a tool (`target_probe`) that measures exactly what matters on the real lidar: beam spacing,
  points per scan, measured width, range noise, how often the target is seen, plus a PASS/FAIL verdict.
- Predicts the answer beforehand with an A1-like simulation, so we know what target size to build
  before cutting material.

### What we are doing exactly
- **Clustering:** the scan is split into objects wherever the range jumps by more than
  `max(10 cm, 4 × noise)` between neighbouring beams. The object nearest the expected target spot is the
  target. Width = end-to-end span + one beam spacing (edge beams fall up to one spacing inside the edges).
- **Simulation study:** posts of 10–40 cm diameter at 2–10 m, in a 2 m wide corridor with a wall 0.5 m
  behind the post, 60 scans each, random beam phase every turn (real lidars don't hit the same angles
  each rotation), 1 % range noise (datasheet: ~1 % ≤ 3 m, up to 2.5 % further), 2 % dropped returns.
  "Clean target" = ≥ 3 points and correct width.

**Simulated result — mean points per scan / % of scans where it is a clean target**

| Beam spacing | Post Ø | 2 m | 4 m | 6 m | 8 m | 10 m |
|---|---|---|---|---|---|---|
| 1.0° | 0.20 m | 5.5 / 98 % | 2.8 / 82 % | 1.9 / 0 % | 1.5 / 0 % | 1.2 / 0 % |
| 1.0° | 0.30 m | 8.2 / 98 % | 4.1 / 100 % | 2.8 / 82 % | 2.2 / 15 % | 1.7 / 0 % |
| 1.0° | 0.40 m | 10.3 / 92 % | 5.3 / 95 % | 3.7 / 97 % | 2.8 / 82 % | 2.2 / 23 % |
| 0.5° | 0.20 m | 11.2 / 98 % | 5.6 / 95 % | 3.7 / 90 % | 2.8 / 65 % | 2.1 / 8 % |
| 0.5° | 0.30 m | 16.6 / 98 % | 8.1 / 93 % | 5.6 / 95 % | 4.0 / 93 % | 3.3 / 85 % |
| 0.5° | 0.40 m | 22.1 / 98 % | 10.9 / 97 % | 7.5 / 97 % | 5.6 / 95 % | 4.5 / 95 % |
| 0.25° | 0.30 m | 33.4 / 98 % | 16.1 / 92 % | 10.7 / 93 % | 8.1 / 95 % | 6.4 / 97 % |
| 0.25° | 0.40 m | 44.6 / 98 % | 20.6 / 90 % | 14.0 / 92 % | 10.7 / 93 % | 8.4 / 92 % |

(10 cm posts are useless beyond ~4 m at any spacing.)

**Distance from the wall behind (0.30 m post at 8 m):** 0.1 m → 27–40 % · 0.2 m → 80–85 % ·
0.3 m → 88–92 % · 0.5 m → 93–95 % (0.5° / 0.25° beams). At 1° beams it fails regardless (too few points).

**With pessimistic noise (2.5 %)**, a 0.30 m post drops to 33–40 % at 6 m and ≤ 17 % at 8 m — the post
merges with the wall behind it. **The real noise level is the key unknown** → the hallway test measures it.

**Conclusions (to be confirmed by the real test)**
1. Beam spacing decides everything: **≤ 0.5° per beam is needed** for 8–10 m. Check what our A1 delivers
   (`target_probe` prints it; it depends on scan mode and spin speed — a slower spin = more points per turn).
2. **Targets ≥ 0.30 m wide, preferably 0.40 m.** Round (a drum / bucket / matte sheet rolled into a
   cylinder) looks equally wide from every direction; a flat panel gets narrower when seen at an angle.
3. **Stand targets ≥ 0.3–0.5 m in front of any wall** (or rely on the ghost-wall filter to delete wall points).

### Effect on hardware / sensor placement
- **Horizontal lidar:** needs a clear 360° view — no mast, arm, bucket or cable in its scan plane.
  Mount it at a fixed, known height **below ~0.55 m** (targets must be ≤ 60 cm tall and must cross the
  lidar's scan plane). Current URDF height ≈ 0.21 m.
- **Targets:** 0.30–0.40 m wide, matte (rules require non-glare), on tripods / weighted bases along the
  two open sides of the starting zone in an **L-shape (not in one line)**, spread as far apart as allowed,
  at the lidar's scan height, ≥ 0.3–0.5 m from walls. Up to 4 (or 2 beacons + 3 markers).
- **Ask the judges:** do passive lidar targets count as "markers / fiducial targets", and toward the limit of 4?

### Solving process
**Method:** geometry first (exact noise-free checks), then a noisy A1-like simulation, then the real ROS node
fed with simulated `LaserScan` messages over ROS.
1. Wrote the geometry (`scan_geometry.py`) and an A1-like 2D ray-casting simulator (`scan_sim.py`).
2. Noise-free check: 0.30 m post at 8 m with 1° beams → exactly 3 points (first hint that 1° is too coarse).
3. Ran the simulation study (`lidar_probe_study`, table above).
4. Unit tests (`test/test_scan_geometry.py`): 0.30 m post at 8 m is found in ≥ 90 % of scans with 0.5° beams
   and < 50 % with 1° beams; width measured within 3 cm at 2 m. **9/9 tests pass** (shared with Task 3).
5. Ran the real `target_probe` node and published simulated scans (0.5°, 0.30 m post at 8 m, wall 0.5 m behind)
   on `/scan`. Output: `0.50 deg/beam, points/scan mean 4.2 (min 4), width 0.29–0.33 m, noise 4.2–4.6 cm,
   seen 20/20 scans → VERDICT: PASS` ✅.

**Files (new package `teleop_ws/src/lidar_probe`)**
- `lidar_probe/scan_geometry.py` — clustering, target search, tilted-lidar geometry (shared with Task 3)
- `lidar_probe/scan_sim.py` — A1-like simulator (2D hallway + 3D sand)
- `lidar_probe/target_probe_node.py` — the hallway-test node
- `lidar_probe/study.py` — the simulation study (`ros2 run lidar_probe lidar_probe_study`, ~20 s)
- `test/test_scan_geometry.py` — unit tests
- `package.xml`, `setup.py`, `setup.cfg`, `resource/lidar_probe`

### Real hallway test — procedure
```bash
cd ~/Robotics-workspace/teleop_ws && colcon build --symlink-install --packages-select lidar_probe && source install/setup.bash
ros2 launch sllidar_ros2 sllidar_a1_launch.py serial_port:=/dev/lidar          # terminal 1
ros2 run lidar_probe target_probe --ros-args -p expect_range:=8.0 -p target_width:=0.30   # terminal 2
```
1. Target straight in front of the lidar's 0° direction, ≥ 0.5 m in front of the wall behind it.
2. Measure at 2, 4, 6, 8, 10 m with a 0.30 m and a 0.40 m target; change `expect_range` each time.
3. If it says "not found", it lists the nearest objects — fix `expect_bearing_deg` (lidar 0° may not be where you think).
4. Repeat once with `scan_mode:=Standard` in the launch (different beam spacing).
5. Fill in the table below and send it back — I'll set the target size and the localization design from it.

| Target | Distance | deg/beam | points/scan (mean/min) | width measured | noise (std) | seen x/20 | verdict |
|---|---|---|---|---|---|---|---|
| 0.30 m | 4 m | | | | | | |
| 0.30 m | 8 m | | | | | | |
| 0.30 m | 10 m | | | | | | |
| 0.40 m | 8 m | | | | | | |
| 0.40 m | 10 m | | | | | | |

### Still open
- Real hallway numbers (above). The measured noise goes into the `rel_noise` parameter.
- Judges' ruling on passive lidar targets.
- Next step after the test: the actual localization node (find the targets → position + heading in the ghost-wall arena frame).

---

## Task 3 — Sandbox test: can a lidar tilted down see craters and low boulders?

**Date:** 2026-09-30 · **Status:** ✅ test tool built + simulated · 🟡 needs the real sandbox test (procedure below)

### Task
Check whether a 2D lidar tilted down at the sand can detect craters (dips) and boulders too low for the
horizontal lidar, how far ahead, and how to mount it — without any camera.

### The issue we are facing
- The horizontal lidar scans a flat plane ~0.21 m above the sand: it **cannot see craters at all** and misses
  boulders lower than its plane (boulder heights are random). Crossing a crater or touching a rock = −20 pts each.
- A depth camera would cost camera points (1 camera = 60 instead of 120; stereo counts as 2 = 0 pts).
- The robot pitches and rolls on loose sand. A tilted lidar is very sensitive to that: 3° of pitch moves the
  ground reading by several cm — the same size as a shallow crater.

### How this task solves it
- `crater_probe` turns each tilted scan into ground heights, **fits the ground line in every scan** to cancel
  the robot's pitch and roll, and reports groups of ≥ 3 neighbouring points that are > 4 cm below
  (CRATER) or > 5 cm above (OBSTACLE) the ground.
- It also measures the real tilt of the mount on flat sand (calibration mode).
- A simulation predicts detection distance and false alarms for different mounting heights and tilts,
  so we know how to build the mount before the test.

### What we are doing exactly
- Geometry: a beam at angle φ in a plane tilted down by α from height h gives the point
  x = r·cosα·cosφ, y = r·sinφ, z = h − r·sinα·cosφ. On flat ground all hits lie on a line ≈ h/tanα ahead.
- **Key finding:** on flat ground that line sits at a constant distance ahead, so robot **pitch appears as a
  constant height offset** and **roll as a slope across the line**. Fitting z = a + c·y per scan (robust,
  outliers trimmed) removes both exactly.
- Simulation: 3D sand height-field with ±1.5 cm ripples, paraboloid craters 45 cm wide × 5/10/20 cm deep,
  a 30 cm × 10 cm boulder; robot pitch ±3° and roll ±2° re-rolled every scan (harsher than reality); 1 % noise;
  robot drives at the object in 2 cm steps.

**Simulated result (0.5° beams) — first detected X m ahead of the robot / % of scans that report it while the scan line is on it**

| Mount h | Tilt | Scan line ahead | False alarms: with fit / without | Crater 5 cm deep | Crater 10 cm | Crater 20 cm | Boulder 10 cm high |
|---|---|---|---|---|---|---|---|
| 0.30 m | 10° | 1.70 m | 0 % / 83 % | 2.62 m / 8 % | 2.52 m / 100 % | 2.46 m / 75 % | 2.16 m / 100 % |
| 0.30 m | 15° | 1.12 m | 0 % / 80 % | 1.47 m / 40 % | 1.41 m / 60 % | 1.47 m / 100 % | 1.19 m / 100 % |
| 0.30 m | 25° | 0.64 m | 0 % / 46 % | 0.84 m / 78 % | 0.98 m / 100 % | 0.90 m / 100 % | 0.74 m / 78 % |
| 0.45 m | 10° | 2.55 m | 0 % / 96 % | 3.20 m / 50 % | 3.64 m / 80 % | 3.64 m / 100 % | 3.22 m / 83 % |
| **0.45 m** | **15°** | **1.68 m** | **0 % / 93 %** | 2.38 m / 54 % | **2.34 m / 100 %** | **2.22 m / 100 %** | **2.04 m / 100 %** |
| 0.45 m | 25° | 0.97 m | 0 % / 76 % | 1.17 m / 77 % | 1.27 m / 100 % | 1.25 m / 100 % | 1.03 m / 82 % |

With 1° beams the 0.45 m / 15° row is almost the same (craters ≥ 10 cm and the boulder 100 %, 5 cm crater 67 %).

**Conclusions (to be confirmed by the real test)**
1. **The per-scan ground fit is essential:** without it 46–96 % of scans on crater-free sand raise false alarms;
   with it, 0 %.
2. **Recommended mount: ~0.45 m high, ~15° down.** Craters ≥ 10 cm deep and 10 cm boulders are seen in
   100 % of scans, first **~2.0–2.4 m ahead** (≈ 7 s of warning at 0.3 m/s), no false alarms.
   10° is too shallow for low boulders; 25° only looks ~1 m ahead.
3. **Very shallow craters (≈ 5 cm) are marginal** (54–67 % of scans) — still usually caught because many
   scans pass over them. The rules only cap craters at 40–50 cm, so the real ones are probably deeper.
4. **Physics to remember:** a crater is seen when the scan line reaches its **near half** (the beam drops into
   the hole); a boulder is seen once the line is **≥ 10 cm past its middle** (the beam hits its front face).
   The measured depth is always **less than the true depth** (a 20 cm crater reads ~9 cm) because the beam
   comes in at a shallow angle — fine for detection, don't use it to measure depth.

### Effect on hardware / sensor placement
- **Second lidar at the front**, ~**0.45 m** above the sand, scan plane tilted **~15° down**, its 0° direction
  pointing straight forward. The **front ±60° must be unobstructed** — check the bucket/arm in every position
  (raised, lowered, carrying). The rear half of its scan points up / at the robot and is ignored.
- **Rigid bracket** (a fixed wedge or 3D-printed mount) — if the tilt wobbles, the ground reading wobbles.
  Measure the real height to the sand and calibrate the tilt (below).
- **USB:** another A1 → `/dev/lidar_tilted` via `./setup_udev.bash lidar_tilted` (the serial-number match from
  Task 1 is what tells two identical A1s apart). Mind the Pi 5 USB power budget (Task 1).
- **Energy:** a second lidar adds roughly the same power draw as the first one — counts against BCP-energy.
- Stays well inside the 1.5 × 0.75 × 1 m envelope.

### Solving process
**Method:** exact geometry checks → diagnose single scans → noisy simulation → unit tests → real node over ROS.
1. Noise-free checks: flat ground gives z = 0.0 everywhere and the tilt estimate is exactly 15.0°;
   with 3° pitch + 2° roll the raw heights are off by up to 12 cm, and the ground fit brings that to ~0.
2. **First simulation run looked bad for craters** (hit rates 0–75 %). Checked single scans instead of trusting
   the table: the detector was fine — my metric was wrong, because I judged "crater in view" by the *nominal*
   scan line while the random pitch moves the real line by up to ±0.8 m. Fixed the metric to use each scan's
   real line, and found the near-half / past-middle physics above.
3. **One unit test failed** (low boulder not found). Diagnosed by sweeping the scan line across the boulder:
   it's only visible once the line is ≥ 10 cm past its middle; the test had it at 5 cm. Fixed the test and the
   study's boulder window. **9/9 tests pass.**
4. Ran the real `crater_probe` node and published simulated scans on `/scan`:
   - calibration mode on flat sand → `measured tilt 15.00–15.49 deg` ✅
   - driving at a 12 cm-deep crater (0.20 m left) and a 10 cm boulder (0.80 m right):
     `CRATER: 9–10 cm deep, 2.02–2.17 m ahead, +0.24 m left` and
     `OBSTACLE: 8–9 cm high, 1.34–1.63 m ahead, −0.75 m left` ✅ (positions correct; depth under-read as expected)

**Files**
- `teleop_ws/src/lidar_probe/lidar_probe/crater_probe_node.py` — the sandbox-test node (publishes
  `/lidar_probe/ground_points`, PointCloud2 with `resid` and `label`: −1 crater, 0 ground, +1 obstacle)
- shared with Task 2: `scan_geometry.py`, `scan_sim.py`, `study.py`, `test/test_scan_geometry.py`
- `teleop_ws/setup_udev.bash` — `lidar_tilted` device name (Task 1 change)

### Real sandbox test — procedure
You can do this with the lidar you already have, temporarily tilted.
```bash
ros2 launch sllidar_ros2 sllidar_a1_launch.py serial_port:=/dev/lidar            # terminal 1
# 1) calibrate on FLAT sand, lidar 0° pointing forward, measure the real height to the sand:
ros2 run lidar_probe crater_probe --ros-args -p mount_height:=0.45 -p calibrate:=true
# 2) detect (use the tilt printed in step 1):
ros2 run lidar_probe crater_probe --ros-args -p mount_height:=0.45 -p tilt_deg:=15.0
rviz2   # add PointCloud2 /lidar_probe/ground_points, fixed frame base_footprint, colour by "label"
```
1. Flat sand, nothing ahead, push the robot around slowly for 1 min → count false alarms (should be ~0).
2. Dig a crater 40–45 cm wide, 10 cm deep. Start 3 m away, push the robot slowly towards it → note the first
   "CRATER … m ahead". Repeat for 5 cm and 20 cm deep.
3. A rock / brick 10 cm high → note the first "OBSTACLE … m ahead".
4. Repeat 2–3 with the robot rocking on bumpy sand.

| Case | first detected (m ahead) | reported every scan while close? | false alarms / min |
|---|---|---|---|
| flat sand | – | – | |
| crater 45 × 5 cm | | | |
| crater 45 × 10 cm | | | |
| crater 45 × 20 cm | | | |
| rock 10 cm high | | | |

If this works → buy a second A1 and keep all 120 camera points. If not → fall back to a single ToF depth camera (1 camera = 60 pts).

### Still open
- Real sandbox numbers (above) — especially sand reflectivity at a shallow angle, dust, and vibration, which the
  simulation can't model.
- If it passes: feed CRATER/OBSTACLE points into the Nav2 costmap (so the planner routes around them) and
  replace the UDP-based `perception_guard` events with this.

---

## Task 4 — ESP32 firmware for the USB link, bench test, and Pi setup code

**Date:** 2026-09-30 · **Status:** ✅ compiles (all 3 driver types, zero warnings) + parser and bench script tested · 🟡 needs flashing + the wheels-up bench test on the real robot

### Task
Write the ESP32 side of Task 1 (the old firmware isn't in the repo), plus every other piece of code that
lives outside the ROS workspaces: a bench-test script for the Pi, the Pi 5 USB power setting, a manual
udev rule, and the odometry calibration steps. All of it is in this report so it can be copied directly.

### The issue we are facing
- Task 1 made the Pi able to talk USB serial, but the ESP32 still runs the old WiFi firmware, which isn't
  in the repo — nobody can rebuild or review it.
- The current `wifi_bridge` has a "CROSS-WIRE FIX": it swaps and flips the encoder values and sends
  **negative** PWM for forward, to match the old firmware's wiring. A clean new firmware would make the
  odometry mirrored unless it matches that convention.
- There was no way to test the motor/encoder/IMU wiring without starting the whole ROS stack.

### How this task solves it
- **`esp32_rover_base.ino`**: same line protocol as before, over USB. Drives both sides, counts both encoders,
  reads the MPU6050 and sends an orientation quaternion, has its own **500 ms watchdog**, turns **WiFi and
  Bluetooth off**, and supports the three common motor-driver types with one `#define`.
- **`LEGACY_ENCODER_ORDER 1`** makes it send the encoder values in the order the current bridge expects,
  so **no Pi code has to change**.
- **`esp32_bench.py`**: a wheels-up test on the Pi without ROS that tells you exactly which `#define` to
  flip if a direction or sign is wrong, and checks the watchdog.

### What we are doing exactly
- **Motors:** 20 kHz PWM, 8-bit (0–255 = the Pi's range). `DRIVER_TYPE` selects DIR+PWM (Cytron-style),
  BTS7960 (two PWMs, never both on) or L298N (IN1/IN2 + EN). `INVERT_*_MOTOR` fixes direction without rewiring.
- **Encoders:** interrupt on every edge of channel A (×2 decoding), direction from channel B, IRAM-safe
  register reads, counts protected by a spinlock.
- **IMU:** MPU6050 at ±2 g / ±250 °/s (the scale the bridge assumes), 44 Hz filter, gyro bias measured over
  ~1 s at start-up, complementary filter for roll/pitch, yaw from the gyro only (**no magnetometer —
  compasses are banned**). Gyro values are sent with the bias already removed.
- **Protocol:** `M<l>_<r>` in; `E:` and `I:` out at 50 Hz; info lines start with `#` (the bridge ignores them).
  Malformed lines are dropped.
- **Watchdog:** no valid `M` line for 500 ms → both sides stop, `#watchdog stop` is printed.

### Effect on hardware / sensor placement
- **Pins (change them in the config block to match your wiring):**

| Function | Left side | Right side | Notes |
|---|---|---|---|
| PWM (DIR_PWM) / RPWM (BTS7960) / EN (L298N) | GPIO 25 | GPIO 32 | |
| DIR / LPWM / IN1 | GPIO 26 | GPIO 33 | |
| IN2 (L298N only) | GPIO 27 | GPIO 4 | |
| Encoder A / B | GPIO 18 / 19 | GPIO 23 / 13 | must be GPIO < 32; 34–39 have no pull-ups |
| MPU6050 SDA / SCL | GPIO 21 / 22 | | 3.3 V, address 0x68 (0x69 if AD0 high) |

- **Common ground:** ESP32 GND, both motor drivers' logic GND, encoder GND and MPU6050 GND together.
- **Encoders at 5 V:** if they output 5 V, use a level shifter or divider — ESP32 pins are 3.3 V only.
- **MPU6050 placement:** flat, near the robot's centre, Z up, away from motors and motor wires, on a stiff
  mount (vibration = noise). **Correction (found in Task 5):** the current URDF's `imu_link` X axis points
  **backwards** (`base_link` is rotated 180° and `imu_joint` has no rotation, despite its comment). Either
  mount the chip with X pointing **backwards**, or mount it X-forward and change `imu_joint` to
  `rpy="0 0 3.14159"` in `teleop_ws/src/rover_description/urdf/robot.xacro`. The URDF must match the chip.
- **Power:** ESP32 powered from the Pi's USB (see Task 1). The E-stop cuts the motor drivers, not the ESP32.
- **Reset on connect:** most ESP32 boards reset when the Pi opens the USB port. The firmware then
  re-calibrates the gyro for ~1 s — **keep the robot still when launching the bridge**.

### Solving process
**Method:** compile every configuration against the real ESP32 core, then test the logic that can run
without hardware, then test the bench script against a fake ESP32 — including a broken one.
1. Downloaded `arduino-cli` into a scratch folder (no system install) and compiled against the ESP32 core
   installed on this laptop (**esp32:esp32 2.0.17**, board "ESP32 Dev Module").
2. **First compile failed:** `'Side' does not name a type` — the Arduino builder inserts function prototypes
   before the first function, above the `struct`. Fixed by moving the struct to the top.
3. Compiled all 3 driver types and both encoder orders with all warnings on: **0 errors, 0 warnings**,
   66 % flash, 14 % RAM.
4. Compiled the firmware's own `handleLine()` on the laptop (g++) and fed it 10 cases: `M-127_-127`,
   `M255_0`, `M0_0`, `M300_-300` drive; `M12`, `M_5`, `M5_`, `M5_6x`, `X5_6`, empty are ignored → **10/10 pass**.
5. Checked the legacy order by hand: forward → `E:<-R>:<L>` → bridge `dl = ΔL > 0`, `dr = −(−ΔR) > 0` → forward ✅.
6. Ran `esp32_bench.py` against a fake ESP32 on a virtual serial port: correct firmware → `ALL GOOD`;
   firmware with a flipped left encoder and no watchdog → it printed "flip `INVERT_LEFT_ENC`…" and
   "watchdog NOT working" ✅.
7. **Not tested:** the ESP32 core 3.x code paths (only 2.0.17 is installed here), and real hardware.

**Files:** none in the repo changed in this task — all code is below (copy it out). If you'd rather have
them as files, they belong in `firmware/esp32_rover_base/` and `teleop_ws/test_scripts/`.

### Code 1 — ESP32 firmware (`esp32_rover_base/esp32_rover_base.ino`)
Arduino IDE → board **ESP32 Dev Module** → set the pins / `DRIVER_TYPE` → Upload.
```cpp
/*
  esp32_rover_base.ino  -  ESP32 low-level controller, USB-serial link to the Raspberry Pi
  -------------------------------------------------------------------------------------
  Talks to teleop_ws/src/wifi_bridge (launch with esp32_transport:=serial).
  One message per line, '\n' terminated, 115200 baud:

    Pi -> ESP32 : M<left>_<right>      motor PWM -255..255          e.g. "M-127_-127"
    ESP32 -> Pi : E:<-right>:<left>    encoder counts, 50 Hz (legacy order the current
                                       wifi_bridge expects - see LEGACY_ENCODER_ORDER)
                  I:<ax>:<ay>:<az>:<gx>:<gy>:<gz>:<qw>:<qx>:<qy>:<qz>
                                       raw MPU6050 (+-2 g, +-250 deg/s, gyro bias removed)
                                       + orientation quaternion (50 Hz)
                  #...                 info lines (ignored by the Pi)

  Safety: no valid M line for 500 ms -> both sides stop (covers Pi crash / cable pulled).
  WiFi and Bluetooth are switched OFF.

  Hardware assumed: 2 motor drivers (each drives the 2 wheels of one side in parallel),
  1 quadrature encoder per side, MPU6050 on I2C (SDA 21, SCL 22). Set the pins below.
  Keep the robot STILL for ~1 s after power-up / after the Pi opens the port (gyro calibration).
*/
#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <math.h>
#include "soc/gpio_reg.h"
#if __has_include("esp_arduino_version.h")
#include "esp_arduino_version.h"
#endif
#ifndef ESP_ARDUINO_VERSION_MAJOR
#define ESP_ARDUINO_VERSION_MAJOR 1
#endif

// ============================== USER CONFIG ==============================
#define SERIAL_BAUD      115200
#define CMD_TIMEOUT_MS   500      // stop motors if no M line for this long
#define TELEMETRY_MS     20       // 50 Hz E: and I: lines

// Motor driver type - pick ONE:
#define DRIVER_DIR_PWM   1        // DIR pin + PWM pin per side (Cytron MD10C / MDD10A, ...)
#define DRIVER_BTS7960   2        // RPWM (forward) + LPWM (reverse) per side, R_EN/L_EN tied to 3.3 V
#define DRIVER_L298N     3        // IN1 + IN2 + EN(PWM) per side
#define DRIVER_TYPE      DRIVER_DIR_PWM

// Left side (both left wheels)       DIR_PWM      BTS7960     L298N
#define L_PWM_PIN   25            //  PWM          RPWM        EN
#define L_DIR_PIN   26            //  DIR          LPWM        IN1
#define L_DIR2_PIN  27            //  -            -           IN2
// Right side (both right wheels)
#define R_PWM_PIN   32
#define R_DIR_PIN   33
#define R_DIR2_PIN  4

#define INVERT_LEFT_MOTOR   false  // flip if "w" spins this side backwards
#define INVERT_RIGHT_MOTOR  false

// Encoders: channel A + B per side. Must be GPIO < 32 (fast ISR read).
// GPIO 34-39 have NO internal pull-ups - avoid them for open-collector encoders.
#define L_ENC_A  18
#define L_ENC_B  19
#define R_ENC_A  23
#define R_ENC_B  13
#define INVERT_LEFT_ENC   false    // flip so that driving forward makes the count go UP
#define INVERT_RIGHT_ENC  false

// The current wifi_bridge was tuned for the OLD firmware and un-crosses the encoders itself
// ("CROSS-WIRE FIX" in update_odometry): it reads E:<a>:<b> as left = b, right = -a.
// 1 = send "E:<-right>:<left>" so the bridge works unchanged. 0 = plain "E:<left>:<right>"
// (only if you also remove the swap in wifi_bridge).
#define LEGACY_ENCODER_ORDER  1
// Note: the bridge also sends NEGATIVE PWM for forward (old wiring). Set INVERT_*_MOTOR so
// that "M-80_-80" drives the robot FORWARD.

// MPU6050
#define I2C_SDA   21
#define I2C_SCL   22
#define MPU_ADDR  0x68             // 0x69 if AD0 is pulled high

#define PWM_FREQ  20000            // 20 kHz: silent, fine for most drivers (L298N: try 1000)
#define PWM_BITS  8                // 0..255 duty = the Pi's PWM range
// =========================================================================

// Types must come before the first function: the Arduino builder inserts
// function prototypes there, and they need to know `Side`.
struct Side {
  uint8_t pwmPin, dirPin, dir2Pin, chA, chB;
  bool invert;
};
static const Side LEFT  = {L_PWM_PIN, L_DIR_PIN, L_DIR2_PIN, 0, 1, INVERT_LEFT_MOTOR};
static const Side RIGHT = {R_PWM_PIN, R_DIR_PIN, R_DIR2_PIN, 2, 3, INVERT_RIGHT_MOTOR};

// ---------------- PWM (works on ESP32 Arduino core 1.x/2.x and 3.x) ----------------
static void pwmAttach(uint8_t pin, uint8_t channel) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  (void)channel;
  ledcAttach(pin, PWM_FREQ, PWM_BITS);
#else
  ledcSetup(channel, PWM_FREQ, PWM_BITS);
  ledcAttachPin(pin, channel);
#endif
}

static void pwmWrite(uint8_t pin, uint8_t channel, uint32_t duty) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  (void)channel;
  ledcWrite(pin, duty);
#else
  (void)pin;
  ledcWrite(channel, duty);
#endif
}

// ---------------- Motors ----------------

static void setupSide(const Side &s) {
#if DRIVER_TYPE == DRIVER_BTS7960
  pwmAttach(s.pwmPin, s.chA);
  pwmAttach(s.dirPin, s.chB);
#elif DRIVER_TYPE == DRIVER_L298N
  pinMode(s.dirPin, OUTPUT);
  pinMode(s.dir2Pin, OUTPUT);
  pwmAttach(s.pwmPin, s.chA);
#else
  pinMode(s.dirPin, OUTPUT);
  pwmAttach(s.pwmPin, s.chA);
#endif
}

static void driveSide(const Side &s, long cmd) {
  cmd = constrain(cmd, -255L, 255L);
  if (s.invert) cmd = -cmd;
  uint32_t duty = (uint32_t)labs(cmd);
#if DRIVER_TYPE == DRIVER_BTS7960
  if (cmd >= 0) { pwmWrite(s.dirPin, s.chB, 0);  pwmWrite(s.pwmPin, s.chA, duty); }   // never both on
  else          { pwmWrite(s.pwmPin, s.chA, 0);  pwmWrite(s.dirPin, s.chB, duty); }
#elif DRIVER_TYPE == DRIVER_L298N
  digitalWrite(s.dirPin,  cmd > 0 ? HIGH : LOW);
  digitalWrite(s.dir2Pin, cmd < 0 ? HIGH : LOW);
  pwmWrite(s.pwmPin, s.chA, duty);
#else
  digitalWrite(s.dirPin, cmd >= 0 ? HIGH : LOW);
  pwmWrite(s.pwmPin, s.chA, duty);
#endif
}

static void stopMotors() {
  driveSide(LEFT, 0);
  driveSide(RIGHT, 0);
}

// ---------------- Encoders (x2 decoding: every edge of channel A) ----------------
static volatile int32_t encLeft = 0, encRight = 0;
static portMUX_TYPE encMux = portMUX_INITIALIZER_UNLOCKED;

static inline int IRAM_ATTR fastRead(uint8_t pin) {   // IRAM-safe GPIO read, pins 0..31
  return (REG_READ(GPIO_IN_REG) >> pin) & 1;
}

static void IRAM_ATTR isrLeft() {
  int step = (fastRead(L_ENC_A) == fastRead(L_ENC_B)) ? 1 : -1;
  portENTER_CRITICAL_ISR(&encMux);
  encLeft += INVERT_LEFT_ENC ? -step : step;
  portEXIT_CRITICAL_ISR(&encMux);
}

static void IRAM_ATTR isrRight() {
  int step = (fastRead(R_ENC_A) == fastRead(R_ENC_B)) ? 1 : -1;
  portENTER_CRITICAL_ISR(&encMux);
  encRight += INVERT_RIGHT_ENC ? -step : step;
  portEXIT_CRITICAL_ISR(&encMux);
}

// ---------------- MPU6050 + orientation filter ----------------
static bool mpuOk = false;
static float biasGx = 0, biasGy = 0, biasGz = 0;           // raw LSB
static float roll = 0, pitch = 0, yaw = 0;                 // rad
static uint32_t lastImuUs = 0;

static bool mpuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

// v = ax, ay, az, temp, gx, gy, gz (raw)
static bool mpuRead(int16_t v[7]) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint8_t)MPU_ADDR, (uint8_t)14) != 14) return false;
  for (int i = 0; i < 7; i++) {
    uint8_t hi = Wire.read();          // two statements: evaluation order matters
    uint8_t lo = Wire.read();
    v[i] = (int16_t)((hi << 8) | lo);
  }
  return true;
}

static bool mpuSetup() {
  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(400000);
  if (!mpuWrite(0x6B, 0x00)) return false;   // wake up
  mpuWrite(0x1A, 0x03);                      // DLPF ~44 Hz
  mpuWrite(0x1B, 0x00);                      // gyro  +-250 deg/s -> 131 LSB/(deg/s)
  mpuWrite(0x1C, 0x00);                      // accel +-2 g       -> 16384 LSB/g
  delay(100);

  // Gyro bias: robot must be still
  const int N = 500;
  double sx = 0, sy = 0, sz = 0;
  int16_t v[7];
  int got = 0;
  for (int i = 0; i < N; i++) {
    if (mpuRead(v)) { sx += v[4]; sy += v[5]; sz += v[6]; got++; }
    delay(2);
  }
  if (got < N / 2) return false;
  biasGx = sx / got; biasGy = sy / got; biasGz = sz / got;
  lastImuUs = micros();
  return true;
}

// Complementary filter: roll/pitch from gravity + gyro, yaw = integrated gyro (no compass - rules!)
static void imuUpdateAndSend() {
  int16_t v[7];
  if (!mpuRead(v)) {
    static uint32_t lastWarn = 0;
    if (millis() - lastWarn > 1000) { Serial.println("#imu_read_error"); lastWarn = millis(); }
    return;
  }
  uint32_t now = micros();
  float dt = (now - lastImuUs) * 1e-6f;
  lastImuUs = now;
  if (dt <= 0 || dt > 0.2f) dt = TELEMETRY_MS * 1e-3f;

  float gx = v[4] - biasGx, gy = v[5] - biasGy, gz = v[6] - biasGz;   // raw LSB, bias removed
  const float LSB2RAD = (PI / 180.0f) / 131.0f;
  float ax = v[0], ay = v[1], az = v[2];

  float accRoll  = atan2f(ay, az);
  float accPitch = atan2f(-ax, sqrtf(ay * ay + az * az));
  const float K = 0.98f;
  roll  = K * (roll  + gx * LSB2RAD * dt) + (1 - K) * accRoll;
  pitch = K * (pitch + gy * LSB2RAD * dt) + (1 - K) * accPitch;
  yaw  += gz * LSB2RAD * dt;
  if (yaw > PI) yaw -= 2 * PI;
  if (yaw < -PI) yaw += 2 * PI;

  float cr = cosf(roll * 0.5f), sr = sinf(roll * 0.5f);
  float cp = cosf(pitch * 0.5f), sp = sinf(pitch * 0.5f);
  float cy = cosf(yaw * 0.5f), sy = sinf(yaw * 0.5f);
  float qw = cr * cp * cy + sr * sp * sy;
  float qx = sr * cp * cy - cr * sp * sy;
  float qy = cr * sp * cy + sr * cp * sy;
  float qz = cr * cp * sy - sr * sp * cy;

  Serial.printf("I:%d:%d:%d:%d:%d:%d:%.4f:%.4f:%.4f:%.4f\n",
                v[0], v[1], v[2], (int)lroundf(gx), (int)lroundf(gy), (int)lroundf(gz),
                qw, qx, qy, qz);
}

// ---------------- Serial command parser ----------------
static uint32_t lastCmdMs = 0;
static bool motorsStopped = true;
static char lineBuf[40];
static uint8_t lineLen = 0;

static void handleLine(char *s) {
  if (s[0] == 'M') {                         // M<left>_<right>
    char *end;
    long l = strtol(s + 1, &end, 10);
    if (end == s + 1 || *end != '_') return;
    char *start = end + 1;
    long r = strtol(start, &end, 10);
    if (end == start || *end != '\0') return;
    driveSide(LEFT, l);
    driveSide(RIGHT, r);
    lastCmdMs = millis();
    motorsStopped = (l == 0 && r == 0);
  }
  // Add more commands here later (e.g. arm/bucket "A<joint>_<bucket>")
}

static void readSerial() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (lineLen > 0) {
        lineBuf[lineLen] = '\0';
        handleLine(lineBuf);
        lineLen = 0;
      }
    } else if (lineLen < sizeof(lineBuf) - 1) {
      lineBuf[lineLen++] = c;
    } else {
      lineLen = 0;                           // garbage / overflow: drop the line
    }
  }
}

// ---------------- setup / loop ----------------
void setup() {
  // Motors first, so they are stopped as early as possible after reset
  setupSide(LEFT);
  setupSide(RIGHT);
  stopMotors();

  WiFi.mode(WIFI_OFF);                       // motor link is USB now; save power + 2.4 GHz airtime
  btStop();

  Serial.begin(SERIAL_BAUD);

  pinMode(L_ENC_A, INPUT_PULLUP);
  pinMode(L_ENC_B, INPUT_PULLUP);
  pinMode(R_ENC_A, INPUT_PULLUP);
  pinMode(R_ENC_B, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(L_ENC_A), isrLeft, CHANGE);
  attachInterrupt(digitalPinToInterrupt(R_ENC_A), isrRight, CHANGE);

  Serial.println("#esp32_rover_base: calibrating gyro, keep the robot still...");
  mpuOk = mpuSetup();
  Serial.println(mpuOk ? "#imu ok" : "#imu NOT found - check wiring / MPU_ADDR");
  Serial.println("#ready");
}

void loop() {
  readSerial();

  // Watchdog: Pi silent -> stop
  if (!motorsStopped && millis() - lastCmdMs > CMD_TIMEOUT_MS) {
    stopMotors();
    motorsStopped = true;
    Serial.println("#watchdog stop");
  }

  static uint32_t lastTx = 0;
  if (millis() - lastTx >= TELEMETRY_MS) {
    lastTx = millis();
    int32_t l, r;
    portENTER_CRITICAL(&encMux);
    l = encLeft;
    r = encRight;
    portEXIT_CRITICAL(&encMux);
#if LEGACY_ENCODER_ORDER
    Serial.printf("E:%ld:%ld\n", -(long)r, (long)l);
#else
    Serial.printf("E:%ld:%ld\n", (long)l, (long)r);
#endif
    if (mpuOk) imuUpdateAndSend();
  }
}
```

### Code 2 — Wheels-up bench test on the Pi (`esp32_bench.py`, no ROS)
```python
#!/usr/bin/env python3
"""
Wheels-up bench test for esp32_rover_base.ino - no ROS needed.
    python3 esp32_bench.py [/dev/esp32]
Put the robot on a box (wheels off the ground) before running.
"""
import sys
import time

import serial

PORT = sys.argv[1] if len(sys.argv) > 1 else '/dev/esp32'
LEGACY_ENCODER_ORDER = True   # must match the firmware setting
PWM = 80

ser = serial.Serial(PORT, 115200, timeout=0.05)
print("Waiting 2.5 s (the ESP32 resets when the port opens, then calibrates the gyro - keep still)")
time.sleep(2.5)
buf = b""
last = {}


def pump(duration, send=None):
    """Read lines for `duration` s; if `send` is given, repeat it at 10 Hz like the Pi does."""
    global buf
    end, next_tx = time.time() + duration, 0.0
    while time.time() < end:
        if send and time.time() >= next_tx:
            ser.write((send + "\n").encode())
            next_tx = time.time() + 0.1
        buf += ser.read(512)
        while b"\n" in buf:
            raw, buf = buf.split(b"\n", 1)
            line = raw.decode(errors="replace").strip()
            if line.startswith("E:"):
                last['E'] = line
            elif line.startswith("I:"):
                last['I'] = line
            elif line.startswith("#"):
                print("   ESP32:", line)


def counts():
    """(left, right) wheel counts, forward = up (undoes the legacy order)."""
    _, a, b = last.get('E', 'E:0:0').split(':')
    a, b = int(a), int(b)
    return (b, -a) if LEGACY_ENCODER_ORDER else (a, b)


pump(0.5)
if 'E' not in last:
    sys.exit("No E: lines - wrong port/baud, or the firmware isn't running")
print("IMU:", last.get('I', "NO I: lines - check MPU6050 wiring / MPU_ADDR"))

ok = True
tests = [  # the Pi sends NEGATIVE PWM for forward
    ("FORWARD (both)", f"M-{PWM}_-{PWM}", (+1, +1)),
    ("left side only", f"M-{PWM}_0", (+1, 0)),
    ("right side only", f"M0_-{PWM}", (0, +1)),
]
for name, cmd, expect in tests:
    input(f"\n>> {name}: watch the wheels, press Enter...")
    a = counts()
    pump(1.5, cmd)
    b = counts()
    d = (b[0] - a[0], b[1] - a[1])
    print(f"   sent {cmd}: left counts {d[0]:+d}, right counts {d[1]:+d}")
    for side, got, want in (("left", d[0], expect[0]), ("right", d[1], expect[1])):
        if want > 0 and got <= 0:
            ok = False
            print(f"   !! {side} count should go UP. If that {side} wheel spun FORWARD -> flip "
                  f"INVERT_{side.upper()}_ENC; if it spun BACKWARD -> flip INVERT_{side.upper()}_MOTOR")
        if want == 0 and abs(got) > 20:
            ok = False
            print(f"   !! {side} moved but shouldn't -> left/right motor or encoder wiring is swapped")
    # stop sending: the firmware watchdog must stop the wheels within 0.5 s
    pump(0.8)
    c = counts()
    pump(0.5)
    e = counts()
    still = abs(e[0] - c[0]) + abs(e[1] - c[1]) <= 5
    ok &= still
    print(f"   after the Pi went silent: {'wheels stopped (watchdog OK)' if still else '!! wheels still turning - watchdog NOT working'}")

print("\nALL GOOD - robot ready for ROS" if ok else "\nFix the items marked !! and run again")
```
Run: `python3 esp32_bench.py /dev/esp32` with the robot on a box. Fix every `!!`, re-flash, repeat until `ALL GOOD`.

### Code 3 — Pi 5 USB power (`/boot/firmware/config.txt`)
Only if the Pi runs from a supply that can really deliver **5 V / 5 A** (official PSU or an equivalent
buck converter). Without it the Pi 5 limits all USB devices together to ~600 mA — not enough for the ESP32
plus two RPLidars.
```ini
# /boot/firmware/config.txt  (add at the end, then reboot)
usb_max_current_enable=1
```
If the supply can't do 5 A: leave this out and use a **powered USB hub** for the lidars instead.

### Code 4 — udev rules written by hand (alternative to `setup_udev.bash`)
Find each device's IDs: `udevadm info --name=/dev/ttyUSB0 --attribute-walk | grep -E 'idVendor|idProduct|serial' | head -3`
```bash
# /etc/udev/rules.d/99-rover.rules  - replace the serial numbers with yours
KERNEL=="ttyUSB*|ttyACM*", ATTRS{idVendor}=="10c4", ATTRS{idProduct}=="ea60", ATTRS{serial}=="0001", SYMLINK+="lidar",        MODE="0666"
KERNEL=="ttyUSB*|ttyACM*", ATTRS{idVendor}=="10c4", ATTRS{idProduct}=="ea60", ATTRS{serial}=="0002", SYMLINK+="lidar_tilted", MODE="0666"
KERNEL=="ttyUSB*|ttyACM*", ATTRS{idVendor}=="10c4", ATTRS{idProduct}=="ea60", ATTRS{serial}=="0003", SYMLINK+="esp32",        MODE="0666"
```
Then: `sudo udevadm control --reload-rules && sudo udevadm trigger && ls -l /dev/lidar* /dev/esp32`.
If two identical boards have **no** serial number, use fixed ports instead: `ls -l /dev/serial/by-path/`.

### Code 5 — Odometry calibration after flashing
The new firmware counts both edges of encoder channel A; the old one may have counted differently, so
`ticks_per_rev` (currently 1500) must be checked:
```bash
ros2 launch rover_bringup verify_odom.launch.py esp32_transport:=serial
ros2 topic echo /odom --field pose.pose.position      # second terminal
```
1. Mark the floor, push/drive the robot **exactly 2.00 m** straight forward, read `x` from `/odom`.
2. New value: `ticks_per_rev_new = 1500 × x_odom / 2.00`
   (odom says 1.00 m → 750; says 4.00 m → 3000).
3. Set it in the launch file's `wifi_bridge` parameters (`'ticks_per_rev': <value>`) and re-check.
4. Turn the robot 360° on the spot: `/odom` yaw should come back to the start. If it over/under-shoots,
   adjust `wheel_base` (0.49) the same way — skid-steer on sand usually needs a larger "effective" value.

### Still open
- Flash the firmware, run the bench test, calibrate odometry (Code 5) — then the on-robot WiFi-drop test from Task 1.
- Arm / bucket: `laptop_ws` `arm_teleop` publishes `/arm_command` (`A<joint>_<bucket>`) but nothing forwards
  it to the ESP32 yet, and the arm hardware (servo / motor type, pins) is unknown. `handleLine()` has a marked
  spot for the `A` command — tell me the arm hardware and I'll add both ends.

---

## Task 5 — Full check of the robot's control stack

**Date:** 2026-09-30 · **Status:** ✅ 5 bugs fixed and verified in a closed-loop simulation · 🟡 calibration + 3 physical checks on the real robot

### Task
Check that the robot's control is correct end to end: laptop teleop → `twist_mux` → `perception_guard` →
`wifi_bridge` → ESP32, the odometry and EKF that the controller relies on, the robot model (URDF/TF),
and the autonomous path (Nav2 → motors) — by **running** the real launch files, not just reading them.

### The issue we are facing
Nothing in the stack had been tested together without the real robot, and several parts fail **silently**
in ROS 2: a wrong parameter name is just ignored, and topics with different message types are simply never
connected. Such bugs only show up as "the robot doesn't move" on competition day.

### How this task solves it
- A **fake robot** (`fake_robot_esp32.py`) that behaves like the real one on a virtual serial port: motor lag,
  skid-steer motion, encoders in the firmware's order, an MPU6050 (mountable chip-X forward or backward),
  the 500 ms watchdog, and it records the **true** position.
- A **closed-loop check** (`control_check.py`) that runs the real `verify_odom.launch.py` against it, drives
  forward / left / right / reverse like the laptop does, and compares true motion with `/odom` and the EKF.
- A **Nav2 check**: the real `real_hardware.launch.py slam:=True` with the fake robot and a fake lidar
  (a 6 × 4 m room ray-cast from the true pose), sending a real navigation goal.

### What we are doing exactly — results

**What was already correct ✅**
- Teleop drives the right way: forward/reverse and left/right turns all move the (fake) robot correctly;
  the encoder cross-wire fix, negative-PWM convention and odometry signs are consistent end to end.
- `/odom` and the EKF track the true motion within ~2 cm and 0.1°.
- The robot stops every time commands stop (Task 1 fix, 0.22 s).
- `odom → base_footprint` TF is published by the EKF.

**Bugs found and fixed 🔧**

| # | Bug | Effect | Fix |
|---|---|---|---|
| 1 | Nav2 publishes `Twist`, `twist_mux` expects `TwistStamped`. The config's "CRITICAL JAZZY FIX" used `use_stamped_vel` / `cmd_vel_topic`, which **don't exist in Jazzy** (checked in the installed Nav2 libraries: the real name is `enable_stamped_cmd_vel`) | **Nav2 could never drive the robot** — its commands were silently dropped | `enable_stamped_cmd_vel: true` on controller, behaviours, velocity smoother, collision monitor, docking |
| 2 | `twist_mux` listened to the controller's raw output (`cmd_vel_nav`); Nav2's smoothed, collision-checked output (`/cmd_vel`) had **no subscriber** | even with #1 fixed, the velocity smoother and collision monitor would be bypassed | collision monitor now outputs `cmd_vel_nav_safe`; `twist_mux` reads that. Not plain `/cmd_vel`: `teleop.launch.py` publishes there and would drive as "navigation" |
| 3 | EKF at 5 Hz → robot pose in TF up to **200 ms** old; controller and collision monitor accept only 0.1 s | goals aborted: *"Lookup would require extrapolation into the future"*, collision monitor "invalid source → stop" | EKF `frequency: 30.0` |
| 4 | SLAM got `params_file`, but slam_toolbox's argument is `slam_params_file` | **your SLAM config was never loaded** — it ran on defaults (20 m range etc.) | renamed the argument; the default-settings warning is gone |
| 5 | Nav2 footprint 0.44 × 0.36 m and collision stop zone 0.5 × 0.4 m, but the robot is ~0.51 × 0.59 m (wheel envelope, teleop_ws URDF) | planner routes the wheels into rocks (−20 pts each); stop zone smaller than the robot | footprint = wheel envelope; stop zone 5 cm outside it. **Add the bucket/arm when mounted** |

Also added (no behaviour change unless you set them):
- `wifi_bridge` parameters `max_wheel_speed` (m/s at PWM 255, default 1.0 = the old hidden assumption) and
  `turn_gain` (default 4.0 = old hard-coded value), plus launch arguments for them and for `esp32_port`.
- A `velocity_smoother` section (it had none) matching the controller limits (0.3 m/s, 1.0 rad/s).

**Found, NOT changed — needs you / the real robot ⚠️**

| # | Finding | Why it matters | What to do |
|---|---|---|---|
| A | **Speed is open-loop and uncalibrated.** PWM = m/s × 255 assumes full PWM = exactly 1 m/s, and turns are ×4. On the fake robot (0.5 m/s motors) the robot drove at **52 %** of the commanded speed and turned at **229 %** of the commanded rate | Nav2 limits, smoother and controller tuning don't mean what they say; turning 2× too fast overshoots | Calibrate `max_wheel_speed` and `turn_gain` (procedure below). With correct values the fake robot achieved **106 %** / **114 %** (the extra is the 0.3 s stop coast) |
| B | **IMU frame points backwards** in the URDF: `imu_link` X = robot's −X. The joint comment says it was rotated to face forward, but `rpy="0 0 0"` | if the chip is mounted X-forward, the EKF fuses forward acceleration with the wrong sign (small in simulation: 0.50 m vs 0.48 m true) | check the chip; match the URDF (see the Task 4 correction) |
| C | **Lidar is 0.23 m BEHIND the robot centre** in the URDF (driving frame) | if it is physically at the front, every scan and obstacle is placed ~0.46 m wrong | measure where it really is; fix `lidar_joint` if needed |
| D | Two nodes publish `/joint_states` (`joint_state_publisher` zeros + `wifi_bridge`) | wheels flicker in RViz only | drop `joint_state_publisher` from the real-robot description launch when convenient |
| E | EKF fuses **absolute** x, y, yaw from wheel odometry **and** absolute yaw from the IMU | on sand, wheel odometry slips and its yaw disagrees with the IMU; the filter averages two wrong-ish answers | after real driving data: fuse wheel **velocities** (vx, vyaw) + IMU yaw/yaw rate instead |
| F | Lidar self-hits (can't test in simulation) | if the lidar sees the robot's own body or mast inside the stop zone, the collision monitor stops the robot forever | `ros2 topic echo /scan` on the robot: no returns closer than ~0.35 m; otherwise add a `laser_filters` box filter |
| G | `slam:=False` mode = AMCL on `blank_map.yaml` | cannot localize; also relies on walls (banned) | use `slam:=True` for now; the ghost-wall + target localization replaces it later |
| H | `rover_bringup/launch/teleop.launch.py` (teleop_twist_keyboard on `/cmd_vel`) | not connected to anything — harmless, but won't drive | use the laptop `custom_teleop` |

### Effect on hardware / sensor placement
- **Lidar:** measure where it really sits relative to the robot centre and driving direction; the URDF currently
  says 0.23 m **behind** the centre, 0.21 m high. Keep its scan plane free of the robot's own body (finding F).
- **IMU:** the chip's X axis direction must match `imu_link` (finding B).
- **Footprint:** when the bucket/arm is mounted, measure the new outline (all positions) and put it in
  `nav2_params_real.yaml` (both costmaps) + the collision-monitor zone.

### Solving process
**Method:** reproduce with the real launch files and a physically simulated robot, find the root cause in the logs
or the installed libraries, fix, then rerun every earlier test (regression).
1. Built all of teleop_ws + laptop_ws (all packages OK) and computed every URDF frame relative to
   `base_footprint` → findings B and C, and `camera_link` is not in the model (unused, low priority).
2. Wrote the fake robot + `control_check.py`. First run flagged "turned the WRONG way" — **that was my check's
   bug** (a 182° turn wraps to −177.5°), not the robot's. Shortened turns and added the commanded-vs-achieved
   printout → finding A. Ran with the IMU chip both ways → finding B's effect.
3. Nav2 test: goal accepted, **aborted after 1 s**, robot didn't move. Launch log: TF extrapolation errors.
   Measured TF age (EKF link up to 200 ms) → bug 3. My first attempts to list topics with the `ros2` CLI
   returned nothing — also my mistake (a fresh CLI process hadn't discovered the graph yet); listed them from
   inside the test node instead → bugs 1 and 2 (the type mismatch and the orphaned `/cmd_vel`).
4. Verified the correct parameter name by searching the installed Jazzy Nav2 libraries: `enable_stamped_cmd_vel`
   exists in the controller, smoother, collision monitor, spin/backup/wait/drive-on-heading behaviours and
   docking; `use_stamped_vel` exists nowhere.
5. After the fixes: all velocity topics connected, all `TwistStamped`
   (controller → smoother → collision monitor → `cmd_vel_nav_safe` → twist_mux → guard → wifi_bridge), and
   **the Nav2 goal succeeded: the robot drove 1.40 m to the 1.5 m goal (within the 0.10 m tolerance) in 14 s**.
6. The launch log then showed SLAM warning about a 20 m range while the config says 11 m → bug 4. Fixed; warning
   gone; Nav2 goal still succeeds.
7. Regression after all changes: stop test **PASS** (0.22 s), control check with defaults **PASS** (identical to
   before), control check calibrated **PASS** (106 % / 114 %), Nav2 goal **SUCCEEDED**.

**Results (fake robot, IMU chip X backward = matches current URDF)**

| Phase (command) | True motion | `/odom` | EKF | Stopped after? |
|---|---|---|---|---|
| forward 0.3 m/s, 3 s | +0.47 m | +0.47 m | +0.47 m | yes |
| left 0.5 rad/s, 1.5 s | +98.4° | +98.4° | +98.4° | yes |
| right 0.5 rad/s, 1.5 s | −98.4° | −98.4° | −98.4° | yes |
| reverse 0.2 m/s, 3 s | −0.31 m | −0.31 m | −0.30 m | yes |
| **same, calibrated** `max_wheel_speed:=0.5 turn_gain:=1.0` | +0.95 m / +48.9° / −49.5° / −0.63 m | identical | identical | yes |

**Files changed**
- `teleop_ws/src/rover_bringup/config/nav2_params_real.yaml` — `enable_stamped_cmd_vel` everywhere, collision monitor → `cmd_vel_nav_safe`, new `velocity_smoother` section, footprint + stop zone
- `teleop_ws/src/rover_bringup/config/twist_mux.yaml` — navigation input `cmd_vel_nav_safe`
- `teleop_ws/src/rover_bringup/config/ekf.yaml` — 5 → 30 Hz
- `teleop_ws/src/rover_bringup/launch/real_hardware.launch.py` — `slam_params_file`; `esp32_port`, `max_wheel_speed`, `turn_gain` arguments
- `teleop_ws/src/rover_bringup/launch/verify_odom.launch.py` — `esp32_port`, `max_wheel_speed`, `turn_gain` arguments
- `teleop_ws/src/wifi_bridge/wifi_bridge/wifi_bridge.py` — `max_wheel_speed` and `turn_gain` parameters (defaults = old behaviour)
- **new** `teleop_ws/test_scripts/fake_robot_esp32.py` — simulated robot on a virtual serial port
- **new** `teleop_ws/test_scripts/control_check.py` — closed-loop control check
- `report.md` — Task 4 IMU note corrected

### Code — Nav2 check (not in the repo; save as `teleop_ws/test_scripts/nav_check.py` if you want it)
Runs the real `real_hardware.launch.py slam:=True` with the fake robot and a fake lidar, prints the velocity-topic
graph, and sends a navigation goal 1.5 m ahead. Needs `lidar_probe` built (it uses its simulator).
```python
"""Nav2 path check: fake robot + fake lidar (room ray-cast from TRUE pose) + real real_hardware.launch.py slam:=True."""
import json, math, os, signal, subprocess, sys, tempfile, time
import numpy as np, rclpy
from rclpy.action import ActionClient
from sensor_msgs.msg import LaserScan
from nav2_msgs.action import NavigateToPose
from lidar_probe.scan_sim import HorizontalScene, a1_angles
os.environ['ROS_DOMAIN_ID'] = '94'
WS = '/home/mohanarangan-t-r/Robotics-workspace/teleop_ws'
truth = os.path.join(tempfile.mkdtemp(), 'truth.json')
robot = subprocess.Popen([sys.executable, f'{WS}/test_scripts/fake_robot_esp32.py', '--truth-file', truth, '--imu-x', 'backward'],
                         stdout=subprocess.PIPE, text=True, start_new_session=True)
port = robot.stdout.readline().strip()
log = open(os.path.join(os.path.dirname(truth), 'launch.log'), 'w')
stack = subprocess.Popen(['ros2', 'launch', 'rover_bringup', 'real_hardware.launch.py', 'slam:=True',
                          'esp32_transport:=serial', f'esp32_port:={port}'], stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
print("launch log:", log.name, flush=True)
room = HorizontalScene()
for w in [(-2, -2, 4, -2), (4, -2, 4, 2), (4, 2, -2, 2), (-2, 2, -2, -2)]: room.add_wall(*w)
room.add_post(1.0, 1.2, 0.4); room.add_post(2.5, -1.0, 0.4)          # some features for SLAM
amin, inc, n = a1_angles(0.5); rng = np.random.default_rng(0)
rclpy.init(); node = rclpy.create_node('nav_check')
scan_pub = node.create_publisher(LaserScan, '/scan', 10)
def pub_scan():
    t = json.load(open(truth)); c, s = math.cos(t['yaw']), math.sin(t['yaw'])
    lx, ly = t['x'] + c * -0.23 - s * 0.01, t['y'] + s * -0.23 + c * 0.01   # lidar_link in base_footprint
    m = LaserScan(); m.header.stamp = node.get_clock().now().to_msg(); m.header.frame_id = 'lidar_link'
    m.angle_min, m.angle_increment, m.angle_max = amin, inc, amin + inc * (n - 1)
    m.range_min, m.range_max, m.scan_time = 0.15, 12.0, 0.14
    m.ranges = [float(v) for v in room.scan(lx, ly, t['yaw'], amin, inc, n, rng=rng, rel_noise=0.005)]
    scan_pub.publish(m)
node.create_timer(0.14, pub_scan)
def spin(sec):
    end = time.time() + sec
    while time.time() < end: rclpy.spin_once(node, timeout_sec=0.02)
try:
    spin(25.0)
    for topic, _ in sorted(node.get_topic_names_and_types()):
        if 'cmd_vel' not in topic: continue
        pubs = [f"{p.node_name}({p.topic_type.split('/')[-1]})" for p in node.get_publishers_info_by_topic(topic)]
        subs = [f"{p.node_name}({p.topic_type.split('/')[-1]})" for p in node.get_subscriptions_info_by_topic(topic)]
        print(f"{topic:20s} PUB: {', '.join(pubs) or '-':62s} SUB: {', '.join(subs) or '-'}", flush=True)
    ac = ActionClient(node, NavigateToPose, 'navigate_to_pose')
    print("nav2 action server up:", ac.wait_for_server(timeout_sec=20.0), flush=True)
    start = json.load(open(truth))
    g = NavigateToPose.Goal(); g.pose.header.frame_id = 'map'; g.pose.pose.position.x = 1.5; g.pose.pose.orientation.w = 1.0
    fut = ac.send_goal_async(g)
    rclpy.spin_until_future_complete(node, fut, timeout_sec=10.0)
    gh = fut.result(); print("goal accepted:", bool(gh and gh.accepted), flush=True)
    t0 = time.time(); res = None
    if gh and gh.accepted:
        rf = gh.get_result_async()
        while time.time() - t0 < 60 and not rf.done(): spin(0.5)
        res = rf.result().status if rf.done() else 'timeout'
    end = json.load(open(truth))
    print(f"goal result status: {res} (4 = SUCCEEDED)   robot moved from x={start['x']:.2f} to x={end['x']:.2f}, y={end['y']:.2f}, yaw={math.degrees(end['yaw']):.0f} deg in {time.time()-t0:.0f} s")
finally:
    for p in (stack, robot):
        try: os.killpg(p.pid, signal.SIGINT)
        except ProcessLookupError: pass
    time.sleep(4)
    for p in (stack, robot):
        try: os.killpg(p.pid, signal.SIGKILL)
        except ProcessLookupError: pass
```

### How to rerun everything
```bash
cd ~/Robotics-workspace/teleop_ws
source /opt/ros/jazzy/setup.bash && colcon build --symlink-install && source install/setup.bash
python3 test_scripts/test_cmd_safety_chain.py                     # stops when commands stop
python3 test_scripts/control_check.py --imu-x backward            # directions, odometry, EKF
python3 test_scripts/nav_check.py                                  # Nav2 drives the robot (code above)
```

### Calibration on the real robot (finding A) — after the firmware + odometry calibration of Task 4
```bash
ros2 launch rover_bringup verify_odom.launch.py esp32_transport:=serial
```
1. **Speed:** on the ground, drive straight at a fixed command for 5 s and read `/odom`:
   `ros2 topic pub -r 10 /cmd_vel_teleop geometry_msgs/msg/TwistStamped "{header: {frame_id: base_footprint}, twist: {linear: {x: 0.3}}}"`
   (Ctrl-C after 5 s — the robot stops by itself). Real speed = distance / 5 s.
   `max_wheel_speed_new = 1.0 × real_speed / 0.3`.
2. **Turning:** same with `angular: {z: 0.5}` for 5 s; real rate = yaw change (rad) / 5 s.
   `turn_gain_new = 4.0 × 0.5 / real_rate`. On sand, do this **on sand** — slip changes it a lot.
3. Launch with the values: `ros2 launch rover_bringup real_hardware.launch.py slam:=True esp32_transport:=serial max_wheel_speed:=<v> turn_gain:=<g>`
   and check again: achieved ≈ commanded.

### Still open
- Calibration A on the real robot; checks B (IMU direction), C (lidar position) and F (lidar self-hits).
- Tidy-ups D, E, G, H when convenient.
- Closed-loop wheel speed control (PID on the encoders in the ESP32) would replace the open-loop calibration
  and hold speed on sand — worth doing once the firmware is running.

---

## Decisions log / future ideas (keep for later)

### Driving controls (agreed)
- **Hold-to-move, not latch.** A single tap = ~1 s of motion (teleop keeps publishing for
  `KEY_HOLD_TIMEOUT = 0.6 s`, then the ESP32 failsafe adds ~0.4 s). Holding the key keeps the
  10 Hz command stream alive -> continuous motion. This is the deadman switch; a latching mode
  would let a stuck key run the rover away, which is unacceptable without encoders/IMU.
- **Direction changes need no extra dead time.** The ESP32 ramp decelerates 255 -> 0 in ~40 ms,
  forces one tick at zero, then accelerates 0 -> 255 in ~160 ms (ACCEL_STEP 8 / DECEL_STEP 32
  at 5 ms per tick). A `w` -> `d` reversal is therefore a ~200 ms S-curve, not a slam.
  To soften it further, lower `ACCEL_STEP` (8 -> 4 = 320 ms) instead of adding a pause.

### Turning (agreed for now)
- Current behaviour is **tank turn / pivot in place** (left side one way, right side the other):
  `L` in the bench sketch, and `a`/`d` through the Pi (`M255_-255` / `M-255_255`).
- Pivoting at 100 % duty scrubs all four wheels sideways, draws the highest current of any
  manoeuvre and heats the BTS7960s, so turn duty is deliberately reduced:
  bench `L`/`R` = `TURN_PCT 70`; Pi `a`/`d` = launch arg `turn_gain:=1.5` (~73 % duty) instead of
  the default 4.0 (which saturates to 255 = 100 % and makes the laptop `turn` value meaningless).

### Future: arc turns with diagonal keys  (do AFTER odometry works)
- Idea: `w`+`a` = gentle left arc, `w`+`d` = gentle right arc, instead of a full pivot.
  Inner wheels keep turning forward, just slower -> no wheel scrub, less current, smoother video.
- Deliberately deferred: with no encoders and no IMU fused yet, the rover cannot measure how far it
  actually turned, so an arc command would be open-loop guesswork (same reason `turn_gain` is a
  fudge factor today). Revisit once wheel odometry + EKF are trustworthy.
- Needs: teleop that can publish linear and angular together (today one key at a time), and a
  `turn_gain`/arc factor that has been measured, not guessed.

---

## Depth camera — handed off (Nov 2026)

- An actual depth (RGB-D) camera is now available; it is **not** a stereo pair.
- All depth-camera integration work is owned by the teammate: driver package
  (realsense2_camera / depthai_ros_driver / zed_wrapper), topics, calibration,
  and any point-cloud / obstacle pipeline that feeds perception_guard or SLAM.
- The owner of this repo is focusing on rover bring-up and teleop testing; do not
  block on depth-camera tasks.
- The only camera-related file in this repo today is
  `teleop_ws/src/rover_bringup/launch/camera.launch.py` (a v4l2 RGB-only node on
  /dev/video2, 640x480 MJPG, 15 fps). The teammate will replace or extend this
  with the depth driver; the rest of the stack (twist_mux, perception_guard,
  wifi_bridge, EKF) does not depend on it.
