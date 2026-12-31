#!/usr/bin/env bash
# One-shot setup of the BRAIN Pi's side of the camera link (Pi 4 4 GB, Ubuntu
# 24.04 + NetworkManager, ROS 2 Jazzy). Safe to re-run; originals are backed up.
#
#   <this package>/scripts/setup_brain_pi.sh
#
# What it does:
#   1. installs the few packages the camera link needs on the brain
#   2. cable profile rover-link: eth0 = 10.10.0.1/24, no gateway, and the
#      address is kept even when the cable has no link (see below)
#   3. chrony: normal internet time when there is internet, AND serve time to
#      the camera Pi on the cable, also with no internet (competition)
#   4. builds rover_link_monitor (camera link checker) in the workspace
#
# The brain needs NO Fast DDS setting: the camera Pi only sends on the cable's
# subnet (netmask filter), measured 2026-12-29.
set -euo pipefail

PKG="$(cd "$(dirname "$(readlink -f "$0")")/.." && pwd)"     # .../src/rover_link_monitor
WS="$(cd "$PKG/../.." && pwd)"
CHRONY_DROPIN="$WS/src/rover_camera/config/chrony/main-pi.conf"
[ "$(id -un)" = root ] && { echo "run as the normal user (it uses sudo itself)"; exit 1; }
step() { echo; echo "== $*"; }

step "1/4 packages"
# Some third-party apt sources on this Pi can fail 'update'; that must not stop us.
sudo apt-get update -qq || true
sudo DEBIAN_FRONTEND=noninteractive NEEDRESTART_MODE=a apt-get install -y -q --no-install-recommends \
    chrony iperf3 ethtool ros-jazzy-imu-tools fake-hwclock >/dev/null
# fake-hwclock: the Pi has no clock battery and chrony replaced timesyncd, so
# without it the Pi boots offline with a date months off (seen 2026-12-30).
# Bigger network buffers: a 260 KB depth frame arriving at 1 Gbit/s overflowed
# Linux's 208 KB default and the brain dropped 9 % of frames (2026-12-30).
sudo install -m 644 "$WS/src/rover_camera/config/sysctl/60-rover-dds.conf" /etc/sysctl.d/60-rover-dds.conf
sudo sysctl -q -p /etc/sysctl.d/60-rover-dds.conf
# Keep /dev/shm when the last login ends (ROS nodes' shared-memory channels live there).
sudo install -D -m 644 "$WS/src/rover_camera/config/logind/90-rover-keep-ipc.conf" /etc/systemd/logind.conf.d/90-rover-keep-ipc.conf
sudo systemctl reload systemd-logind
# Wi-Fi power saving off for good ("zz" so it is read after Ubuntu's default file).
sudo install -m 644 "$PKG/config/networkmanager/zz-rover-wifi-powersave-off.conf" /etc/NetworkManager/conf.d/zz-rover-wifi-powersave-off.conf
sudo rm -f /etc/NetworkManager/conf.d/99-rover-wifi-powersave-off.conf
/usr/sbin/iwconfig wlan0 2>/dev/null | grep -q "Power Management:on" && sudo /usr/sbin/iwconfig wlan0 power off || true
echo ok

step "2/4 cable profile rover-link = 10.10.0.1/24"
if nmcli -t -f NAME con show | grep -qx rover-link; then
  sudo nmcli con mod rover-link connection.interface-name eth0 ipv4.method manual \
      ipv4.addresses 10.10.0.1/24 ipv4.gateway '' ipv4.never-default yes ipv6.method link-local \
      connection.autoconnect yes connection.autoconnect-priority 10
else
  sudo nmcli con add type ethernet ifname eth0 con-name rover-link ipv4.method manual \
      ipv4.addresses 10.10.0.1/24 ipv4.never-default yes ipv6.method link-local \
      connection.autoconnect yes connection.autoconnect-priority 10 >/dev/null
fi
# Keep 10.10.0.1 on eth0 even with no link. Otherwise NetworkManager drops the
# address whenever the cable blips, and ROS programs started meanwhile never
# advertise the cable address, so the camera (cable-only) can't reach them.
printf '[device-rover-link]\nmatch-device=interface-name:eth0\nignore-carrier=yes\n' \
  | sudo tee /etc/NetworkManager/conf.d/90-rover-link-ignore-carrier.conf >/dev/null
sudo systemctl reload NetworkManager
sudo nmcli con up rover-link >/dev/null 2>&1 || true
sleep 2
ip -br addr show eth0

step "3/4 chrony: internet time + serve the camera Pi"
# An earlier test made this Pi follow the cable like a camera Pi; undo that.
if [ -f /etc/chrony/chrony.conf.orig ] && grep -q '^server 10.10.0.1' /etc/chrony/chrony.conf; then
  sudo cp /etc/chrony/chrony.conf /etc/chrony/chrony.conf.camera-test
  sudo cp /etc/chrony/chrony.conf.orig /etc/chrony/chrony.conf
  echo "restored Ubuntu's chrony.conf (test version kept as chrony.conf.camera-test)"
fi
sudo install -m 644 "$CHRONY_DROPIN" /etc/chrony/conf.d/rover-link.conf
sudo systemctl enable chrony >/dev/null 2>&1
sudo systemctl restart chrony
echo ok

step "4/4 build rover_link_monitor"
cd "$WS"
set +u; source /opt/ros/jazzy/setup.bash; set -u
colcon build --symlink-install --packages-select rover_link_monitor 2>&1 | grep -E "Finished|Failed" || true
grep -q 'ROS_DOMAIN_ID' ~/.bashrc || echo 'export ROS_DOMAIN_ID=7' >> ~/.bashrc

echo
echo "Brain Pi set up for the camera link."
echo "  cable  : ip -br addr show eth0          (10.10.0.1/24)"
echo "  time   : chronyc clients                (camera Pi 10.10.0.2 appears once connected)"
echo "  check  : ros2 run rover_link_monitor link_monitor"
