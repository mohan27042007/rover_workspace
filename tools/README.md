# Rover tools

## Rover Control (laptop app): drive the rover and the arm

A desktop window. It logs in to the brain Pi over SSH and talks straight to
the ESP32 on the brain's USB. No ROS needed and nothing installed on the brain.

**Install once (laptop):**

```bash
bash ~/Robotics-workspace/tools/rover_teleop/install.sh
```

Then open **Rover Control** from the app menu or the Desktop icon. To pin it,
right-click its icon in the dock and choose *Pin to Dash*. It connects by itself.

| Key | Does |
|---|---|
| W A S D or arrows (hold) | drive: forward, spin left, back, spin right (W+A = curve) |
| Q / Z | speed up / down (10 % steps; also the slider) |
| E / C | turn power up / down (10 % steps; also the slider) |
| F / R (hold) | arm up / down (press **ARM ON** first; **ARM OFF** glides it fully back, then lets go) |
| G / B (hold) | bucket scoop / dump |
| Space or Esc | STOP everything (wheels off, arm and bucket freeze) |

**Cameras:** the right-hand column shows the front view (D435i colour, 15 fps)
and the rear view (bucket, 10 fps), about 1.5 Mbit/s together. The pictures
use their own SSH link, so they never delay the driving. **Cameras: ON/OFF**
in the top bar stops them. They need the cable between the Pis.

The sliders with **Go** send the arm (0 = fully back, 90 = up) or the bucket
(20 = scoop end, 160 = dump end) to an exact angle.

**Safety:** the wheels only turn while a key is held. Let go, click outside the
window, close it, or lose Wi-Fi, and the ESP32 stops the wheels within 0.5 s by
itself. The arm and bucket hold where they are. The red E-stop always wins.

**Messages you may see:**
- *Wheels are not turning*: the E-stop is pressed, or the motor battery is off.
- *ROVER Wi-Fi page is in charge*: a phone or laptop has the ESP32's own page
  open. Close it.
- *in use by ...*: the autonomy software (esp32_bridge) has the ESP32. Stop it
  first. Only one program can drive the ESP32 at a time.
- *SSH login failed*: run `ssh-copy-id trishul@trishul-main-pc.local` once.

The brain's address and user are in **Settings**. Change them for the
competition router.

## Fixed USB names on the brain: plug into any port

The ESP32 and the RPLIDAR have identical USB chips (CP2102, same serial number
"0001"), so the brain can't tell them apart by ID. These rules make the brain
*ask* each device what it is when it's plugged in:

- `/dev/esp32`: the device that sends the ESP32 firmware's `E` lines
- `/dev/lidar`: the device that answers the RPLIDAR's GET_INFO request

**Install once (from the laptop, asks for the brain's password):**

```bash
bash ~/Robotics-workspace/tools/brain_usb/install_usb_names.sh
```

This replaces the old port-based rules (`99-rover-esp32.rules`,
`99-rover-lidar.rules`, which only worked if each cable went back into its own
USB port). They're kept in `/etc/udev/rover-rules-backup/`. Undo:

```bash
ssh -t trishul@trishul-main-pc.local 'sudo rm /etc/udev/rules.d/99-rover-usb.rules && sudo mv /etc/udev/rover-rules-backup/*.rules /etc/udev/rules.d/ && sudo udevadm control --reload'
```

The rover_autonomy launch files still default to `/dev/ttyUSB0` and
`/dev/ttyUSB1`. Start them with `esp_port:=/dev/esp32 lidar_port:=/dev/lidar`
to use the fixed names.
