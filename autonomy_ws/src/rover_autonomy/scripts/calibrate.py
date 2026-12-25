#!/usr/bin/env python3
"""
calibrate.py - guided measurement + calibration for the rover. Run ON THE PI:

    python3 ~/rover_ws/src/rover_autonomy/scripts/calibrate.py

It asks for your tape-measure numbers, runs the motor tests through the ESP32,
and writes everything into robot.yaml, rover.urdf.xacro and nav2_params.yaml.

Before running: nothing else may use the ESP32 (stop start_rover.sh first),
the rover firmware must be on the ESP32, and the motor battery must be ON.
"""
import math
import os
import re
import sys
import threading
import time

try:
    import serial
except ImportError:
    sys.exit("Missing pyserial. Run: sudo apt install -y python3-serial")

PKG = os.path.expanduser('~/rover_ws/src/rover_autonomy')
ROBOT_YAML = os.path.join(PKG, 'config', 'robot.yaml')
URDF = os.path.join(PKG, 'urdf', 'rover.urdf.xacro')
NAV2 = os.path.join(PKG, 'config', 'nav2_params.yaml')
START = os.path.join(PKG, 'scripts', 'start_rover.sh')


# ----------------------------------------------------------------- helpers
def ask_float(prompt, lo, hi):
    while True:
        txt = input(f"  {prompt}: ").strip().replace(',', '.')
        try:
            v = float(txt)
            if lo <= v <= hi:
                return v
        except ValueError:
            pass
        print(f"    Please type a number between {lo} and {hi}.")


def ask_yes(prompt):
    return input(f"  {prompt} (y/n): ").strip().lower().startswith('y')


def pause(msg):
    input(f"\n>>> {msg}\n    Press Enter when ready...")


def esp_port_from_start_script():
    try:
        m = re.search(r'^ESP_PORT="([^"]+)"', open(START).read(), re.M)
        if m and 'PUT-ESP32' not in m.group(1):
            return m.group(1)
    except OSError:
        pass
    return None


class Esp:
    def __init__(self, port):
        self.s = serial.Serial(port, 115200, timeout=0.05)
        print("  Connecting to ESP32 (it restarts when the port opens)...")
        time.sleep(2.5)
        self.s.reset_input_buffer()
        self.l = self.r = None
        self.boots = 0
        self.lock = threading.Lock()
        threading.Thread(target=self._reader, daemon=True).start()
        t0 = time.time()
        while self.l is None and time.time() - t0 < 3:
            time.sleep(0.05)
        if self.l is None:
            sys.exit("  No data from the ESP32. Is the rover firmware flashed and the port right?")
        print("  ESP32 OK.")

    def _reader(self):
        buf = b''
        while True:
            try:
                buf += self.s.read(256)
            except serial.SerialException:
                return
            while b'\n' in buf:
                line, buf = buf.split(b'\n', 1)
                p = line.decode('ascii', 'ignore').split()
                if p and p[0] == 'READY':
                    self.boots += 1
                if len(p) == 4 and p[0] == 'E':
                    try:
                        l, r = int(p[1]), int(p[2])
                    except ValueError:
                        continue
                    with self.lock:
                        self.l, self.r = l, r

    def counts(self):
        with self.lock:
            return self.l, self.r

    def hold(self, left, right, secs):
        """Keep sending a raw PWM command (the firmware stops after 0.5 s of silence)."""
        t0 = time.time()
        while time.time() - t0 < secs:
            self.s.write(f"P {int(left)} {int(right)}\n".encode())
            time.sleep(0.1)
        self.s.write(b"S\n")
        time.sleep(0.3)


def write_number(path, pattern, value, count=1):
    txt = open(path).read()
    new, n = re.subn(pattern, lambda m: m.group(1) + value, txt, flags=re.M)
    if n < count:
        print(f"  WARNING: could not find '{pattern}' in {os.path.basename(path)}")
    open(path, 'w').write(new)


# ----------------------------------------------------------------- steps
def tape_measurements():
    print("\n=== PART A: tape measure (in CENTIMETRES) ===")
    print("  'Centre point' = the spot midway between all four wheels. Mark it on the chassis.")
    m = {}
    m['length'] = ask_float("1. Rover total LENGTH, front-most to rear-most point (cm)", 5, 200)
    m['width'] = ask_float("2. Rover total WIDTH at its widest point, usually across the wheels (cm)", 5, 200)
    m['track'] = ask_float("3. TRACK: centre of left wheel to centre of right wheel (cm)", 5, 200)
    m['wheelbase'] = ask_float("4. WHEELBASE: front axle to rear axle (cm)", 2, 200)
    m['diameter'] = ask_float("5. WHEEL DIAMETER (cm)", 2, 50)
    print("  6. LIDAR position, measured from the centre point:")
    m['lx'] = ask_float("   a) how far FORWARD of the centre point is the lidar's middle? (behind = negative) (cm)", -100, 100)
    m['ly'] = ask_float("   b) how far LEFT of the centre line? (right = negative, usually 0) (cm)", -100, 100)
    m['lz'] = ask_float("   c) height of the lidar's spinning top above the FLOOR (cm)", 2, 150)
    return m


def encoder_test(esp, wheel_radius):
    print("\n=== PART B1: encoders and ticks per wheel turn ===")
    pause("Motor battery may be off for this. Put a marker line on the REAR-LEFT and REAR-RIGHT tyres.")
    l0, r0 = esp.counts()
    done = threading.Event()
    print("  Now turn the REAR-LEFT wheel exactly 10 turns FORWARD, then the REAR-RIGHT wheel")
    print("  exactly 10 turns FORWARD. Press Enter when finished.")
    threading.Thread(target=lambda: (input(), done.set()), daemon=True).start()
    while not done.is_set():
        l, r = esp.counts()
        print(f"\r    left: {l - l0:7d}   right: {r - r0:7d}   ", end='', flush=True)
        time.sleep(0.1)
    l, r = esp.counts()
    dl, dr = l - l0, r - r0
    print()
    ok = True
    for name, d, flag in (('LEFT', dl, 'L_ENC_INVERT'), ('RIGHT', dr, 'R_ENC_INVERT')):
        if d == 0:
            print(f"  PROBLEM: {name} encoder did not count at all. Check its C1/C2/3V3/GND wires.")
            ok = False
        elif d < 0:
            print(f"  PROBLEM: {name} counted DOWN. Flip {flag} in rover_esp32.ino and re-flash.")
            ok = False
    if not ok:
        sys.exit("  Fix the encoder problem, then run this script again.")
    tl, tr = dl / 10.0, dr / 10.0
    print(f"  Ticks per wheel turn: left {tl:.0f}, right {tr:.0f}")
    if abs(tl - tr) > 0.1 * max(tl, tr):
        print("  NOTE: left and right differ by more than 10%. Did you turn each exactly 10 times?")
        if not ask_yes("Use the average anyway?"):
            sys.exit("  Run the script again and count the turns carefully.")
    return (tl + tr) / 2.0


def direction_test(esp):
    print("\n=== PART B2: motor directions ===")
    pause("Motor battery ON, rover ON A BOX with all wheels in the air.")
    l0, r0 = esp.counts()
    boots0 = esp.boots
    print("  Driving all wheels FORWARD for 2 seconds...")
    esp.hold(120, 120, 2.0)
    l, r = esp.counts()
    if esp.boots > boots0:
        sys.exit("  The ESP32 RESTARTED while the motors ran. That's the power/noise problem:\n"
                 "  add 0.1uF capacitors across each motor and a 470-1000uF capacitor across\n"
                 "  B+/B- of each driver, then try again.")
    if not ask_yes("Did ALL FOUR wheels spin FORWARD?"):
        print("  Flip L_MOTOR_INVERT and/or R_MOTOR_INVERT in rover_esp32.ino for the side that")
        sys.exit("  spun backward (or didn't spin), re-flash, and run this script again.")
    if l - l0 <= 0 or r - r0 <= 0:
        sys.exit(f"  Encoders did not count up while driving forward (left {l - l0}, right {r - r0}).\n"
                 "  Fix the encoder direction first.")
    print("  Directions OK.")


def top_speed_test(esp, ticks_per_rev, wheel_radius):
    print("\n=== PART B3: top speed ===")
    pause("Rover still ON THE BOX, wheels in the air. Wheels will spin at FULL power for 3 seconds.")
    t_end = time.time() + 3.0
    samples = []
    while time.time() < t_end:
        esp.s.write(b"P 255 255\n")
        samples.append((time.time(),) + esp.counts())
        time.sleep(0.1)
    esp.s.write(b"S\n")
    time.sleep(0.3)
    # use the last 1.5 s (after spin-up)
    t_cut = samples[-1][0] - 1.5
    s = [x for x in samples if x[0] >= t_cut]
    dt = s[-1][0] - s[0][0]
    tl = (s[-1][1] - s[0][1]) / dt
    tr = (s[-1][2] - s[0][2]) / dt
    tps = min(tl, tr)
    mps = tps / ticks_per_rev * 2 * math.pi * wheel_radius
    print(f"  Ticks/s: left {tl:.0f}, right {tr:.0f}  ->  max wheel speed {mps:.2f} m/s")
    if mps <= 0.05:
        sys.exit("  That's too slow to be right. Is the motor battery on?")
    return round(mps * 0.9, 2)   # 10% margin: wheels are slower on the floor


def pwm_min_test(esp):
    print("\n=== PART B4: smallest power that turns the rover ===")
    pause("Put the rover ON THE FLOOR with ~1 m of free space around it. "
          "It will try to turn in place with more power each time.")
    for pwm in range(40, 256, 10):
        print(f"  Trying power {pwm}...")
        esp.hold(-pwm, pwm, 1.5)
        if ask_yes(f"Did it TURN smoothly at power {pwm}?"):
            val = min(pwm + 5, 200)
            print(f"  pwm_min = {val}")
            return val
    sys.exit("  Even full power didn't turn it. Check battery voltage and motor wiring.")


# ----------------------------------------------------------------- main
def main():
    for f in (ROBOT_YAML, URDF, NAV2):
        if not os.path.exists(f):
            sys.exit(f"Missing {f}. Is the package in ~/rover_ws/src/rover_autonomy ?")

    port = sys.argv[1] if len(sys.argv) > 1 else esp_port_from_start_script()
    if not port:
        sys.exit("Set ESP_PORT in scripts/start_rover.sh first (or pass the port as an argument).")

    print("Rover calibration. Answer the questions; nothing is saved until the end.")
    m = tape_measurements()
    wheel_radius = m['diameter'] / 200.0          # cm diameter -> m radius

    esp = Esp(port)
    ticks_per_rev = encoder_test(esp, wheel_radius)
    direction_test(esp)
    max_speed = top_speed_test(esp, ticks_per_rev, wheel_radius)
    pwm_min = pwm_min_test(esp)

    track = m['track'] / 100.0
    half_l = m['length'] / 200.0 + 0.02
    half_w = m['width'] / 200.0 + 0.02
    sep = round(track * 1.5, 3)
    fp = f'"[[{half_l:.2f}, {half_w:.2f}], [{half_l:.2f}, {-half_w:.2f}], [{-half_l:.2f}, {-half_w:.2f}], [{-half_l:.2f}, {half_w:.2f}]]"'

    print("\n=== RESULTS ===")
    print(f"  ticks_per_rev     {ticks_per_rev:.1f}")
    print(f"  wheel_radius      {wheel_radius:.4f} m")
    print(f"  max_wheel_speed   {max_speed:.2f} m/s")
    print(f"  pwm_min           {pwm_min}")
    print(f"  wheel_separation  {sep:.3f} m  (starting guess; fine-tune in the drive test)")
    print(f"  footprint         {fp}")
    print(f"  lidar             x={m['lx'] / 100:.3f}  y={m['ly'] / 100:.3f}  z={m['lz'] / 100:.3f} m")

    if not ask_yes("\nWrite these into the config files now?"):
        print("Nothing written.")
        return

    write_number(ROBOT_YAML, r'^(\s*ticks_per_rev:\s*)[-\d.]+', f"{ticks_per_rev:.1f}")
    write_number(ROBOT_YAML, r'^(\s*wheel_radius:\s*)[-\d.]+', f"{wheel_radius:.4f}")
    write_number(ROBOT_YAML, r'^(\s*max_wheel_speed:\s*)[-\d.]+', f"{max_speed:.2f}")
    write_number(ROBOT_YAML, r'^(\s*pwm_min:\s*)[-\d.]+', f"{pwm_min}")
    write_number(ROBOT_YAML, r'^(\s*wheel_separation:\s*)[-\d.]+', f"{sep:.3f}")

    props = {'body_length': m['length'] / 100, 'body_width': m['width'] / 100,
             'wheel_radius': wheel_radius, 'wheel_base': m['wheelbase'] / 100,
             'track': track, 'laser_x': m['lx'] / 100, 'laser_y': m['ly'] / 100,
             'laser_z': m['lz'] / 100}
    for name, val in props.items():
        write_number(URDF, rf'(<xacro:property name="{name}"\s+value=")[^"]*', f"{val:.4f}")

    write_number(NAV2, r'^(\s*footprint:\s*)"[^"]*"', fp, count=2)

    print("\nSaved. Now rebuild:")
    print("  cd ~/rover_ws && colcon build --symlink-install && source install/setup.bash")


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        print("\nStopped. Nothing written.")
