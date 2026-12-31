#!/usr/bin/env bash
# One-shot setup of the CAMERA Pi (Pi 4, Ubuntu Server 24.04, ROS 2 Jazzy).
# Safe to re-run: every step checks first, and anything replaced is backed up.
#
#   ~/camera_ws/src/rover_camera/scripts/setup_camera_pi.sh            # full setup, start camera
#   ~/camera_ws/src/rover_camera/scripts/setup_camera_pi.sh --no-start # set up, don't start
#
# Needs (installed beforehand, see README "Camera Pi from a fresh SD card"):
#   ros-jazzy-ros-base ros-jazzy-realsense2-camera chrony python3-numpy
#   python3-opencv v4l-utils   (rear Pi camera)
#   python3-colcon-common-extensions
#
# What it does:
#   1. udev rule so the D435i (depth + IMU) is usable without root
#   2. chrony: take time only from the brain Pi (10.10.0.1) over the cable
#   3. netplan: eth0 = 10.10.0.2/24, no gateway, kept even when unplugged
#   4. builds rover_camera in the workspace
#   5. systemd service rover-camera: starts the camera at every boot
set -euo pipefail

START=1
[ "${1:-}" = "--no-start" ] && START=0

PKG="$(cd "$(dirname "$(readlink -f "$0")")/.." && pwd)"     # .../src/rover_camera
WS="$(cd "$PKG/../.." && pwd)"                               # .../camera_ws
USER_NAME="$(id -un)"
[ "$USER_NAME" = root ] && { echo "run as the normal user (it uses sudo itself)"; exit 1; }
[ -f /opt/ros/jazzy/setup.bash ] || { echo "ROS 2 Jazzy is not installed"; exit 1; }
echo "package: $PKG"; echo "workspace: $WS"; echo "user: $USER_NAME"

step() { echo; echo "== $*"; }

# No clock battery, and chrony replaced timesyncd: without fake-hwclock the Pi
# boots offline with a date months off (seen on the brain, 2026-12-30).
dpkg -s fake-hwclock >/dev/null 2>&1 || sudo DEBIAN_FRONTEND=noninteractive apt-get install -y -q --no-install-recommends fake-hwclock >/dev/null || echo "WARNING: fake-hwclock not installed (no internet?)"

# Bigger network buffers (a 260 KB depth frame overflows Linux's 208 KB default).
sudo install -m 644 "$PKG/config/sysctl/60-rover-dds.conf" /etc/sysctl.d/60-rover-dds.conf
sudo sysctl -q -p /etc/sysctl.d/60-rover-dds.conf

# Keep /dev/shm when the last SSH login ends; otherwise the camera nodes' shared-memory
# channels are deleted and they silently stop talking (2026-12-31).
sudo install -D -m 644 "$PKG/config/logind/90-rover-keep-ipc.conf" /etc/systemd/logind.conf.d/90-rover-keep-ipc.conf
sudo systemctl reload systemd-logind

# Rear Pi camera: the user needs the video group for /dev/video* and the
# sensor controls (the systemd service runs as this user).
id -nG "$USER_NAME" | tr ' ' '\n' | grep -qx video || sudo usermod -aG video "$USER_NAME"

step "1/5 udev rule for the D435i"
sudo install -m 644 "$PKG/config/99-realsense-d435i.rules" /etc/udev/rules.d/99-realsense-d435i.rules
sudo udevadm control --reload-rules && sudo udevadm trigger
echo ok

step "2/5 chrony follows the brain Pi"
[ -f /etc/chrony/chrony.conf.orig ] || sudo cp /etc/chrony/chrony.conf /etc/chrony/chrony.conf.orig
sudo install -m 644 "$PKG/config/chrony/camera-pi.conf" /etc/chrony/chrony.conf
sudo systemctl enable chrony >/dev/null 2>&1
sudo systemctl restart chrony
echo "ok (original kept at /etc/chrony/chrony.conf.orig)"

step "3/5 cable address 10.10.0.2"
sudo install -m 600 "$PKG/config/netplan/60-rover-link.yaml" /etc/netplan/60-rover-link.yaml
# Stop cloud-init from rewriting the network config on later boots.
echo 'network: {config: disabled}' | sudo tee /etc/cloud/cloud.cfg.d/99-disable-network-config.cfg >/dev/null
sudo netplan generate
sudo netplan apply
sleep 2
ip -br addr show eth0

step "4/5 build rover_camera"
cd "$WS"
set +u; source /opt/ros/jazzy/setup.bash; set -u
colcon build --symlink-install --packages-select rover_camera 2>&1 | grep -E "Finished|Failed|rror" || true
[ -f "$WS/install/rover_camera/share/rover_camera/package.xml" ] || { echo "build failed"; exit 1; }

step "5/5 autostart service rover-camera"
# A camera started by hand with the old camera_ctl.sh would fight the service.
if [ -f "$WS/camera_run.pgid" ] && kill -0 -- "-$(cat "$WS/camera_run.pgid")" 2>/dev/null; then
  kill -INT -- "-$(cat "$WS/camera_run.pgid")"; sleep 5; rm -f "$WS/camera_run.pgid"
fi
sed -e "s|@USER@|$USER_NAME|g" -e "s|@WS@|$WS|g" "$PKG/config/rover-camera.service" \
  | sudo tee /etc/systemd/system/rover-camera.service >/dev/null
sudo systemctl daemon-reload
sudo systemctl enable rover-camera >/dev/null 2>&1
if [ "$START" = 1 ]; then
  # --no-block: the service waits for the cable before it counts as started,
  # so a plain restart would hang here while the brain is not connected.
  sudo systemctl restart --no-block rover-camera
  sleep 8
  systemctl --no-pager --lines=0 status rover-camera | head -4 || true
else
  echo "enabled, not started (--no-start)"
fi

grep -q 'jazzy/setup.bash' ~/.bashrc || echo 'source /opt/ros/jazzy/setup.bash' >> ~/.bashrc
grep -q "$WS/install/setup.bash" ~/.bashrc || echo "[ -f $WS/install/setup.bash ] && source $WS/install/setup.bash" >> ~/.bashrc
grep -q 'ROS_DOMAIN_ID' ~/.bashrc || echo 'export ROS_DOMAIN_ID=7' >> ~/.bashrc

echo
echo "Camera Pi set up. The camera now starts at every boot."
echo "  status / logs : $PKG/scripts/camera_ctl.sh status | log"
echo "  time sync     : chronyc sources   (want '^* 10.10.0.1' once the brain is connected)"
