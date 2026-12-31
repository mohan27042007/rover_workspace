#!/bin/bash
# Run on the LAPTOP:   bash tools/brain_usb/install_usb_names.sh [user@brain]
# Makes the brain name its USB devices by what they are, not by which port:
#   /dev/esp32  and  /dev/lidar   (the names teleop_ws and the teleop app use)
# Asks for the brain's sudo password once. Safe to run again.
set -e
BRAIN=${1:-trishul@trishul-main-pc.local}
HERE=$(cd "$(dirname "$0")" && pwd)

echo "Copying to $BRAIN ..."
scp -q "$HERE/rover-usb-id" "$HERE/99-rover-usb.rules" "$BRAIN:/tmp/"

ssh -t "$BRAIN" 'set -e
for d in /dev/ttyUSB* /dev/ttyACM*; do
  [ -e "$d" ] || continue
  if fuser "$d" >/dev/null 2>&1; then
    echo "!! $d is in use by: $(ps -o cmd= -p $(fuser $d 2>/dev/null) | cut -c1-80)"
    echo "!! Stop the rover software first, then run this again."; exit 1
  fi
done
sudo install -m 755 /tmp/rover-usb-id /usr/local/bin/rover-usb-id
# The old rules named devices by USB port; keep them, but out of the way.
sudo mkdir -p /etc/udev/rover-rules-backup
for f in 99-rover-esp32.rules 99-rover-lidar.rules; do
  [ -e /etc/udev/rules.d/$f ] && sudo mv /etc/udev/rules.d/$f /etc/udev/rover-rules-backup/ && echo "old rule $f moved to /etc/udev/rover-rules-backup/"
done
sudo install -m 644 /tmp/99-rover-usb.rules /etc/udev/rules.d/99-rover-usb.rules
rm -f /tmp/rover-usb-id /tmp/99-rover-usb.rules
sudo udevadm control --reload
echo "Identifying the plugged-in devices (a few seconds) ..."
sudo udevadm trigger --action=add --subsystem-match=tty --sysname-match="ttyUSB*"
sudo udevadm trigger --action=add --subsystem-match=tty --sysname-match="ttyACM*"
sudo udevadm settle --timeout=20
echo
for n in esp32 lidar; do
  if [ -e /dev/$n ]; then echo "  /dev/$n -> $(readlink /dev/$n)"; else echo "  /dev/$n: NOT FOUND (plugged in? powered?)"; fi
done
echo "Done. From now on, plug them into any USB port."'
