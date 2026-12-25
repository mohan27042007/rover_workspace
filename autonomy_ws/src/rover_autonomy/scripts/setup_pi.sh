#!/usr/bin/env bash
# ONE-TIME setup on the Raspberry Pi. Run from inside the rover_autonomy folder:
#   cd ~/rover_ws/src/rover_autonomy && bash scripts/setup_pi.sh
set -e

if [ -z "$ROS_DISTRO" ]; then
  ROS_DISTRO=$(ls /opt/ros | head -n1)
fi
if [ -z "$ROS_DISTRO" ]; then
  echo "ERROR: ROS 2 not found in /opt/ros. Install ROS 2 first."; exit 1
fi
echo "==> Using ROS 2 $ROS_DISTRO"
source /opt/ros/$ROS_DISTRO/setup.bash

echo "==> Installing packages"
sudo apt update
sudo apt install -y python3-serial python3-numpy python3-colcon-common-extensions \
  ros-$ROS_DISTRO-xacro ros-$ROS_DISTRO-robot-state-publisher \
  ros-$ROS_DISTRO-slam-toolbox ros-$ROS_DISTRO-navigation2 ros-$ROS_DISTRO-nav2-bringup \
  ros-$ROS_DISTRO-rplidar-ros ros-$ROS_DISTRO-teleop-twist-keyboard ros-$ROS_DISTRO-tf2-tools \
  ros-$ROS_DISTRO-foxglove-bridge

echo "==> Serial port permission"
sudo usermod -aG dialout "$USER"

echo "==> Building workspace"
cd ~/rover_ws
colcon build --symlink-install --parallel-workers 2

grep -q "rover_ws/install/setup.bash" ~/.bashrc || {
  echo "source /opt/ros/$ROS_DISTRO/setup.bash" >> ~/.bashrc
  echo "source ~/rover_ws/install/setup.bash" >> ~/.bashrc
  echo "export ROS_DOMAIN_ID=7" >> ~/.bashrc
}
mkdir -p ~/maps

echo
echo "==> Plugged-in serial devices (copy these into scripts/start_rover.sh):"
ls -l /dev/serial/by-id/ 2>/dev/null || echo "  none found - plug in the ESP32 and the lidar"
echo
echo "DONE. Now REBOOT the Pi (needed for the serial permission): sudo reboot"
