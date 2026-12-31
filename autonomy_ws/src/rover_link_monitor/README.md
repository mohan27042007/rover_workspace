# rover_link_monitor — receiver-side link checks

Runs on the machine that receives the camera data: the brain Pi on the
rover (or the laptop while testing). It shows whether the camera Pi's data
arrives complete, on time, and over the cable.

## Run

    ros2 run rover_link_monitor link_monitor
    rviz2 -d $(ros2 pkg prefix rover_link_monitor)/share/rover_link_monitor/rviz/camera_link.rviz

Watch only some topics:

    ros2 run rover_link_monitor link_monitor --ros-args \
        -p topics:="['/camera/camera/gyro/sample','/camera/points_lite']"

Parameters: `topics`, `period` (s, default 2), `gap_factor` (default 3),
`reliable` (default false = best effort), `interfaces` (default: all except
lo/docker), `csv_dir` (default `~/rover_link_logs`), `clock_offset_ms`
(sender clock minus this clock; subtracted from latency, default 0).

### Pinning (not needed any more)

By default the monitor is **not** pinned: it listens on all interfaces,
exactly like Nav2 on the brain. The camera Pi already keeps camera traffic
on the cable (Fast DDS netmask filter), so this is safe. History: before that
filter, an unpinned receiver also advertised its Wi-Fi address and the link
fell to 1 Hz (2026-12-29); now Wi-Fi carries 0.0 MB (2026-12-30, Pi to Pi).

`--link-ip IP` still pins if you want it (the cable must be up first, or Fast
DDS refuses to start the node):

    ros2 run rover_link_monitor link_monitor --link-ip 10.10.0.1

## Brain Pi setup

`scripts/setup_brain_pi.sh` (run once, uses sudo): cable profile `rover-link`
= 10.10.0.1/24 kept even without a link, chrony = internet time + serves the
camera Pi, bigger network buffers (`rover_camera/config/sysctl`),
fake-hwclock, iperf3, imu-tools, builds this package.

## Measured Pi to Pi (2026-12-30, fake D435i on the camera Pi, 3 min)

| Stream on the brain | Rate | Latency p50 | Gaps |
|---|---|---|---|
| depth image 480×270 | 15.0 Hz, 31 Mbit/s | 7 ms | 0 |
| points_lite / obstacles / drops | 15.0 Hz | 11 ms | 0 |
| gyro / accel | 199 / 100 Hz | 1–2 ms | ≤2 short |
| Wi-Fi | 0.0 MB | | |

Cable: iperf3 946 / 873 Mbit/s, ping 0.23 ms; clocks within 0.1 ms. Before
the buffer fix the depth image lost 9 % of frames (UdpRcvbufErrors).

## Stopping it

Press Ctrl-C in its terminal; it prints the whole-run summary. From a
script, signal the monitor process itself (signalling only `ros2 run` leaves
it running):

    pkill -INT -f lib/rover_link_monitor/link_monitor

## What the columns mean

- **Hz / Mbit/s**: how often messages arrive and how much data that is.
- **lat ms / p95 / max**: arrival time minus the time stamp the camera Pi put
  on the message. It includes any clock difference between the machines, so
  sync the clocks first (chrony). A steady offset means a clock offset. A
  growing number means a queue is backing up.
- **gap ms**: longest silence between two messages in the window, or since
  the last message if the topic stopped.
- **gaps**: how many silences were longer than 3× the normal spacing (lost frames).
- **received per interface**: proves the data uses the cable (`eno1`/`eth0`)
  and not Wi-Fi (`wlo1`/`wlan0`).

Each report is appended to `~/rover_link_logs/link_<date>_<time>.csv`, and
Ctrl-C prints a summary of the whole run.
