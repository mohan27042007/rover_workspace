#!/bin/bash
# Usage: ./setup_udev.bash [name]      (default name: lidar)
#   ./setup_udev.bash lidar         -> /dev/lidar         (horizontal RPLidar)
#   ./setup_udev.bash esp32         -> /dev/esp32         (ESP32 over USB serial)
#   ./setup_udev.bash lidar_tilted  -> /dev/lidar_tilted  (second, downward RPLidar)
# Run once per device, with ONLY that device being plugged/unplugged.

NAME="${1:-lidar}"

echo "--------------------------------------------------------"
echo "       ROS 2 TELEOP ROBOT - USB PERSISTENCE SETUP       "
echo "--------------------------------------------------------"
echo "This script will help you assign a permanent name to your device."
echo "No matter which port you plug it into, it will be: /dev/$NAME"
echo ""

# 1. Detect device
echo "🔌 Step 1: Unplug the $NAME from the USB port."
read -p "Press Enter when it is UNPLUGGED..."

echo "Scanning current devices..."
ls /dev/ttyUSB* /dev/ttyACM* > /tmp/usb_before 2>/dev/null

echo ""
echo "🔌 Step 2: PLUG IN the $NAME now."
read -p "Press Enter after you have plugged it in..."

ls /dev/ttyUSB* /dev/ttyACM* > /tmp/usb_after 2>/dev/null
NEW_DEV=$(comm -13 /tmp/usb_before /tmp/usb_after)

if [ -z "$NEW_DEV" ]; then
    echo "❌ Error: No new device detected!"
    echo "Did you plug it in? Is the cable good? Try running the script again."
    exit 1
fi

echo "✅ Detected new device: $NEW_DEV"

# 2. Get Attributes
echo "🔍 Analyzing device..."
# Get ID_VENDOR and ID_PRODUCT_ID
ID_VENDOR=$(udevadm info --name=$NEW_DEV --attribute-walk | grep "ATTRS{idVendor}" | head -n 1 | cut -d '"' -f 2)
ID_PRODUCT=$(udevadm info --name=$NEW_DEV --attribute-walk | grep "ATTRS{idProduct}" | head -n 1 | cut -d '"' -f 2)

if [ -z "$ID_VENDOR" ] || [ -z "$ID_PRODUCT" ]; then
    echo "❌ Error: Could not read Vendor/Product ID."
    exit 1
fi

# The RPLidar A1 and many ESP32 boards use the SAME USB chip (CP2102, 10c4:ea60),
# so vendor/product alone can't tell them apart. Add the chip's serial number.
ID_SERIAL=$(udevadm info --name=$NEW_DEV --attribute-walk | grep "ATTRS{serial}" | head -n 1 | cut -d '"' -f 2)

echo "   Vendor ID:  $ID_VENDOR"
echo "   Product ID: $ID_PRODUCT"
echo "   Serial:     ${ID_SERIAL:-<none>}"

# 3. Write Rule
RULE_FILE="/etc/udev/rules.d/99-rover-$NAME.rules"
echo ""
echo "📝 Creating Rule File: $RULE_FILE"

# Create the rule line
SERIAL_MATCH=""
if [ -n "$ID_SERIAL" ]; then
    SERIAL_MATCH=", ATTRS{serial}==\"$ID_SERIAL\""
else
    echo "⚠️  No USB serial number: if another device has the same Vendor/Product ID,"
    echo "    plug them into FIXED ports (or use /dev/serial/by-path/) instead."
fi
RULE_LINE="KERNEL==\"ttyUSB*|ttyACM*\", ATTRS{idVendor}==\"$ID_VENDOR\", ATTRS{idProduct}==\"$ID_PRODUCT\"$SERIAL_MATCH, SYMLINK+=\"$NAME\", MODE=\"0666\""

echo "   Writing: $RULE_LINE"
echo "$RULE_LINE" | sudo tee $RULE_FILE > /dev/null

# 4. Reload
echo "🔄 Reloading udev rules..."
sudo udevadm control --reload-rules
sudo udevadm trigger

echo ""
echo "--------------------------------------------------------"
echo "✅ SUCCESS! Your $NAME is now: /dev/$NAME"
echo "--------------------------------------------------------"
echo "ℹ️  Use /dev/$NAME in your launch files instead of /dev/ttyUSB0 / /dev/ttyACM0."
