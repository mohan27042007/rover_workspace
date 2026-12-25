#!/usr/bin/env bash
# Start the rover. Usage:
#   ./start_rover.sh test              hardware only: lidar + motors + odometry (drive with teleop)
#   ./start_rover.sh map               live mapping, you click goals in RViz
#   ./start_rover.sh explore           live mapping, rover explores ON ITS OWN
#   ./start_rover.sh nav ~/maps/home   navigate in a saved map

# ===== EDIT THESE 3 LINES (from: ls -l /dev/serial/by-id/) =====
ESP_PORT="/dev/serial/by-path/platform-fd500000.pcie-pci-0000:01:00.0-usb-0:1.2:1.0-port0"
LIDAR_PORT="/dev/serial/by-path/platform-fd500000.pcie-pci-0000:01:00.0-usb-0:1.1:1.0-port0"
LIDAR_BAUD=115200
# ===============================================================

source /opt/ros/${ROS_DISTRO:-$(ls /opt/ros | head -n1)}/setup.bash
source ~/rover_ws/install/setup.bash

for p in "$ESP_PORT" "$LIDAR_PORT"; do
  if [ ! -e "$p" ]; then
    echo "ERROR: $p not found. Edit the top of this script. Devices now:"
    ls -l /dev/serial/by-id/ 2>/dev/null
    exit 1
  fi
done

# Foxglove bridge (lets the Foxglove app on your laptop see the rover: ws://rover.local:8765)
if ros2 pkg prefix foxglove_bridge >/dev/null 2>&1; then
  ros2 launch foxglove_bridge foxglove_bridge_launch.xml port:=8765 > /tmp/foxglove_bridge.log 2>&1 &
  FOX_PID=$!
  trap 'kill $FOX_PID 2>/dev/null' EXIT
fi

PORTS="esp_port:=$ESP_PORT lidar_port:=$LIDAR_PORT lidar_baud:=$LIDAR_BAUD"

case "$1" in
  test)    ros2 launch rover_autonomy bringup.launch.py $PORTS ;;
  map)     ros2 launch rover_autonomy autonomy.launch.py $PORTS explore:=false ;;
  explore) ros2 launch rover_autonomy autonomy.launch.py $PORTS explore:=true ;;
  nav)
    [ -z "$2" ] && { echo "Usage: $0 nav ~/maps/home"; exit 1; }
    ros2 launch rover_autonomy autonomy.launch.py $PORTS mode:=localization map:="$2" ;;
  *) echo "Usage: $0 {test|map|explore|nav <map>}"; exit 1 ;;
esac
