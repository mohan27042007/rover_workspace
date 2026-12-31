#!/bin/bash
# Run once on the LAPTOP:   bash tools/rover_teleop/install.sh
# Adds "Rover Control" to the app menu and the Desktop. Installs nothing else
# (it only needs python3-tk and ssh, which Ubuntu already has).
set -e
HERE=$(cd "$(dirname "$0")" && pwd)
APP="$HERE/rover_teleop.py"
chmod +x "$APP"
python3 -c 'import tkinter' 2>/dev/null || { echo "Missing tkinter: sudo apt install python3-tk"; exit 1; }

mkdir -p ~/.local/share/applications
cat > ~/.local/share/applications/rover-teleop.desktop <<EOF
[Desktop Entry]
Type=Application
Name=Rover Control
Comment=Drive the rover and its excavation arm
Exec=/usr/bin/python3 "$APP"
Icon=$HERE/rover-teleop.svg
Terminal=false
Categories=Utility;
StartupWMClass=Rover-teleop
EOF
chmod +x ~/.local/share/applications/rover-teleop.desktop

DESK=$(xdg-user-dir DESKTOP 2>/dev/null || echo ~/Desktop)
if [ -d "$DESK" ]; then
  cp ~/.local/share/applications/rover-teleop.desktop "$DESK/"
  chmod +x "$DESK/rover-teleop.desktop"
  gio set "$DESK/rover-teleop.desktop" metadata::trusted true 2>/dev/null || true
fi
update-desktop-database ~/.local/share/applications 2>/dev/null || true

# The app logs in to the brain with an SSH key (no password prompt in a window).
B=trishul@trishul-main-pc.local
if ssh -o BatchMode=yes -o ConnectTimeout=5 "$B" true 2>/dev/null; then
  echo "SSH key login to the brain: OK"
else
  echo "Could not log in to $B with a key (brain off or not on this Wi-Fi?)."
  echo "When it is reachable, run once:  ssh-copy-id $B"
fi
echo "Installed. Open 'Rover Control' from the app menu or the Desktop."
echo "To pin it: open it, right-click its icon in the dock, 'Pin to Dash'."
