#!/usr/bin/env python3
"""Rover Control: drive the rover and its excavation arm from the laptop.

Opens a window. It connects to the brain Pi over SSH and talks straight to the
ESP32 on the brain's USB (no ROS needed, nothing installed on the brain).

  W A S D / arrows  drive (hold)          SPACE / Esc  STOP everything
  F  arm up         R  arm down (hold)    Q / Z        speed up / down
  G  bucket scoop   B  bucket dump (hold)  E / C        turn power up / down

Cameras: the front (D435i colour) and rear (bucket) views come from the camera
Pi through the brain, on their own SSH link so they never delay the driving.

With the autonomy running (travel.sh), the wheel bridge has the ESP32's USB port:
the app then shares it through the bridge (ROS). The mission bar shows what the
autonomy is doing; at the excavation zone it says DIG NOW (arm, bucket and wheels
are yours), then CONTINUE hands back; at the construction zone it says DUMP NOW.
While the autonomy drives, your driving keys are ignored: STOP pauses it (wheels
held, you can drive), RESUME hands back. The status panel shows every sensor.

Safety: wheels move only while a key is held. Let go, click outside the window,
close it, or lose Wi-Fi and the ESP32 stops the wheels within 0.5 s by itself.
The arm and bucket stop and hold where they are. The red E-stop always wins.
"""
import base64, io, json, os, queue, subprocess, sys, threading, time
import tkinter as tk
from tkinter import ttk, messagebox
try:
    from PIL import Image, ImageTk           # Ubuntu: python3-pil, python3-pil.imagetk
except ImportError:
    Image = ImageTk = None
    # Started with another Python (e.g. a self-built 3.14 in /usr/local) that lacks
    # Ubuntu's PIL: restart with Ubuntu's own, which has it (cameras need it).
    if os.path.realpath(sys.executable) != os.path.realpath('/usr/bin/python3') \
            and os.path.exists('/usr/bin/python3') and not os.environ.get('ROVER_TELEOP_REEXEC'):
        os.environ['ROVER_TELEOP_REEXEC'] = '1'
        os.execv('/usr/bin/python3', ['/usr/bin/python3', os.path.abspath(__file__)] + sys.argv[1:])

CONFIG = os.path.expanduser('~/.config/rover-teleop/settings.json')
# Same as ARM_LOWEST in firmware/rover_esp32_final: the arm never goes below this
# (the bucket would dig into the sand with the rover on the ground).
ARM_LOWEST = 30                 # 15 -> 30 on 2027-01-02 (bucket clear of the ground)
DEFAULTS = {'host': 'trishul-main-pc.local', 'user': 'trishul', 'speed': 35, 'turn': 50}

# Runs on the brain (sent over SSH each time, so nothing is installed there).
# Finds the ESP32 by what it says, then passes lines both ways.
RELAY = r'''
import glob, os, subprocess, sys, threading, time
try:
    import serial
except ImportError:
    print("ERROR pyserial missing on the brain: sudo apt install python3-serial", flush=True); sys.exit(1)
def users(d):
    pids = subprocess.run(["fuser", d], capture_output=True, text=True).stdout.split()
    out = []
    for p in pids:
        try: out.append(open("/proc/%s/cmdline" % p, "rb").read().replace(b"\0", b" ").decode())
        except OSError: pass
    return out
esp = os.path.realpath("/dev/esp32") if os.path.exists("/dev/esp32") else None
if esp and any("esp32_bridge" in u for u in users(esp)):
    # The autonomy's wheel bridge has the ESP32: share it through ROS (the bridge decides
    # whether hand driving is allowed right now; arm and bucket always pass).
    try:
        import rclpy
        from rclpy.qos import DurabilityPolicy, QoSProfile
        from std_msgs.msg import Bool, String
        from std_srvs.srv import Trigger
    except ImportError as e:
        print("NOESP32 the autonomy has the ESP32, but ROS is missing here: %s" % e, flush=True); sys.exit(2)
    rclpy.init(); node = rclpy.create_node("rover_control_link")
    lock = threading.Lock()
    def say(t):
        with lock: sys.stdout.write(t + "\n"); sys.stdout.flush()
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    tx = node.create_publisher(String, "/esp32/tx", 20)
    node.create_subscription(String, "/esp32/rx", lambda m: say(m.data), 50)
    node.create_subscription(String, "/travel_mission/status", lambda m: say("MISSION " + m.data), latched)
    node.create_subscription(Bool, "/esp32/paused", lambda m: say("PAUSED %d" % m.data), latched)
    clients = {"START": node.create_client(Trigger, "/travel_mission/start"),
               "CONTINUE": node.create_client(Trigger, "/travel_mission/continue")}
    def read_app():
        for line in sys.stdin:
            line = line.strip()
            if line in clients:
                if clients[line].service_is_ready():
                    clients[line].call_async(Trigger.Request()); say("NOTE %s sent to the mission" % line)
                else:
                    say("NOTE %s: the mission is not running" % line)
            elif line and line != "X":                    # X = the app closing: leave the autonomy be
                tx.publish(String(data=line))
        tx.publish(String(data="S")); time.sleep(0.3); os._exit(0)
    threading.Thread(target=read_app, daemon=True).start()
    say("PORT shared esp32_bridge")
    try:
        rclpy.spin(node)
    except Exception:
        os._exit(0)
names = {}
for n in ("/dev/esp32", "/dev/lidar"):
    if os.path.exists(n): names[os.path.realpath(n)] = n
devs = sorted(glob.glob("/dev/ttyUSB*") + glob.glob("/dev/ttyACM*"))
devs.sort(key=lambda d: names.get(d) != "/dev/esp32")       # the named ESP32 first
problems, s = [], None
for d in devs:
    u = users(d)
    if u: problems.append("%s is in use by: %s" % (d, u[0][:70])); continue
    try: c = serial.Serial(d, 115200, timeout=0.1)
    except Exception as e: problems.append("%s: %s" % (d, e)); continue
    t, buf = time.time(), b""
    while time.time() - t < 1.5:
        buf += c.read(2048)
        if buf.count(b"\nE ") >= 3: s = c; break
    if s: break
    c.close()
if not s:
    print("NOESP32 " + (" | ".join(problems) or "no USB serial device answered like the ESP32"), flush=True); sys.exit(2)
print("PORT %s %s" % (d, names.get(d, "-")), flush=True)
out = sys.stdout.buffer
def pump():
    try:
        while True:
            data = s.read(4096)
            if data: out.write(data); out.flush()
    except Exception as e:
        out.write(("\nLOST %s\n" % e).encode()); out.flush(); os._exit(3)
threading.Thread(target=pump, daemon=True).start()
try:
    for line in sys.stdin.buffer:
        s.write(line)
finally:
    try: s.write(b"X\n"); s.flush()
    except Exception: pass
'''

# Runs on the brain: counts the sensor topics (STAT line every second: rates,
# brain temperature and load) and, with argument 1, subscribes to the camera
# Pi's two picture topics (only while watched) and passes the JPEGs on as
# "IMG <name> <bytes>" + the bytes.
CAM_RELAY = r'''
import json, os, sys, threading, time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import CompressedImage, Imu, LaserScan, PointCloud2
rclpy.init()
node = Node("rover_control_viewer")
out, lock = sys.stdout.buffer, threading.Lock()
from rclpy.serialization import deserialize_message
def forward(name, max_fps):
    last = [0.0]
    def cb(raw):                     # raw bytes: unpacked only when sent (keeps the brain free)
        now = time.time()
        if now - last[0] < 1.0 / max_fps:
            return
        last[0] = now
        data = bytes(deserialize_message(raw, CompressedImage).data)
        with lock:
            out.write(b"IMG %s %d\n" % (name, len(data))); out.write(data); out.flush()
    return cb
if sys.argv[1:] == ["1"]:
    node.create_subscription(CompressedImage, "/camera/camera/color/image_raw/compressed", forward(b"front", 8), qos_profile_sensor_data, raw=True)
    node.create_subscription(CompressedImage, "/rear_camera/image/compressed", forward(b"rear", 5), qos_profile_sensor_data, raw=True)
counts, t_last = {}, [time.time()]
def count(name):
    counts[name] = 0
    def cb(msg):
        counts[name] += 1
    return cb
for name, typ, topic in (("lidar", LaserScan, "/scan"), ("depth", PointCloud2, "/camera/obstacles"),
                         ("gyro", Imu, "/imu/gyro"), ("wheels", Odometry, "/odom"),
                         ("ekf", Odometry, "/odometry/filtered")):
    node.create_subscription(typ, topic, count(name), qos_profile_sensor_data, raw=True)   # count only
def stat():
    now = time.time(); dt = max(1e-3, now - t_last[0]); t_last[0] = now
    st = {k: round(v / dt, 1) for k, v in counts.items()}
    for k in counts: counts[k] = 0
    try: st["temp"] = int(open("/sys/class/thermal/thermal_zone0/temp").read()) / 1000
    except Exception: pass
    st["load"] = round(os.getloadavg()[0], 1)
    with lock:
        out.write(b"STAT " + json.dumps(st).encode() + b"\n"); out.flush()
node.create_timer(1.0, stat)
threading.Thread(target=lambda: (sys.stdin.read(), os._exit(0)), daemon=True).start()   # app closed
try:
    rclpy.spin(node)
except Exception:
    os._exit(0)
'''

BG, PANEL, FG, DIM = '#1d2126', '#272c33', '#e8e8e8', '#8b939c'
GOOD, WARN, BAD, KEY_OFF, KEY_ON = '#3fb950', '#d29922', '#f85149', '#39414b', '#2f81f7'


class Link:
    """SSH to the brain + the relay. Lines from the ESP32 go into a queue."""
    def __init__(self, q):
        self.q, self.p = q, None

    def start(self, user, host):
        self.stop()
        code = base64.b64encode(RELAY.encode()).decode()
        cmd = ['ssh', '-T', '-o', 'BatchMode=yes', '-o', 'ConnectTimeout=6',
               '-o', 'ServerAliveInterval=2', '-o', 'ServerAliveCountMax=3', f'{user}@{host}',
               '. /opt/ros/jazzy/setup.bash && export ROS_DOMAIN_ID=7 && '
               f'exec python3 -u -c "import base64;exec(base64.b64decode(\'{code}\'))"']
        self.p = subprocess.Popen(cmd, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                  stderr=subprocess.PIPE)
        p = self.p
        def out():
            for raw in p.stdout:
                self.q.put(('line', raw.decode('ascii', 'replace').strip(), p))
            self.q.put(('end', p.wait(), p))
        def err():
            for raw in p.stderr:
                t = raw.decode('utf-8', 'replace').strip()
                if t and 'setlocale' not in t:
                    self.q.put(('err', t, p))
        threading.Thread(target=out, daemon=True).start()
        threading.Thread(target=err, daemon=True).start()

    def send(self, cmd):
        if self.p and self.p.poll() is None:
            try:
                self.p.stdin.write((cmd + '\n').encode()); self.p.stdin.flush()
            except (BrokenPipeError, OSError):
                pass

    def stop(self):
        p, self.p = self.p, None          # messages from p are ignored from now on
        if p and p.poll() is None:
            try:
                p.stdin.write(b'X\n'); p.stdin.flush()
                p.stdin.close()
                p.wait(timeout=2)
            except Exception:
                p.kill()


class CamLink:
    """Second SSH link: JPEG pictures from the camera Pi, via the brain's ROS."""
    def __init__(self):
        self.p, self.lock, self.latest, self.counts, self.error = None, threading.Lock(), {}, {}, ''
        self.stat = (0.0, {})                 # (time, rates etc.) from the brain

    def start(self, user, host, cameras):
        self.stop()
        code = base64.b64encode(CAM_RELAY.encode()).decode()
        cmd = ['ssh', '-T', '-o', 'BatchMode=yes', '-o', 'ConnectTimeout=6',
               '-o', 'ServerAliveInterval=2', '-o', 'ServerAliveCountMax=3', f'{user}@{host}',
               '. /opt/ros/jazzy/setup.bash && export ROS_DOMAIN_ID=7 && '
               f'exec python3 -u -c "import base64;exec(base64.b64decode(\'{code}\'))" {int(cameras)}']
        p = self.p = subprocess.Popen(cmd, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                      stderr=subprocess.PIPE)
        threading.Thread(target=self.read, args=(p,), daemon=True).start()
        threading.Thread(target=self.read_err, args=(p,), daemon=True).start()

    def read(self, p):
        while True:
            head = p.stdout.readline()
            if not head or p is not self.p:
                return
            if head.startswith(b'STAT '):
                try:
                    self.stat = (time.time(), json.loads(head[5:]))
                except ValueError:
                    pass
                continue
            part = head.split()
            if len(part) != 3 or part[0] != b'IMG':
                continue
            data = p.stdout.read(int(part[2]))
            try:
                img = Image.open(io.BytesIO(data)); img.load()      # decode here, not in the window
            except Exception:
                continue
            name = part[1].decode()
            with self.lock:
                self.latest[name] = img
                self.counts[name] = self.counts.get(name, 0) + 1

    def read_err(self, p):
        for raw in p.stderr:
            t = raw.decode('utf-8', 'replace').strip()
            if t and 'setlocale' not in t:
                self.error = t[:120]

    def take(self, name):
        with self.lock:
            return self.latest.pop(name, None)

    def stop(self):
        p, self.p = self.p, None
        if p and p.poll() is None:
            try:
                p.stdin.close(); p.wait(timeout=2)
            except Exception:
                p.kill()


class App:
    DRIVE = {'w': 'W', 'Up': 'W', 's': 'S', 'Down': 'S', 'a': 'A', 'Left': 'A', 'd': 'D', 'Right': 'D'}
    ARM = {'f': 'F', 'r': 'R', 'g': 'G', 'b': 'B'}

    def __init__(self, root):
        self.root = root
        self.cfg = dict(DEFAULTS)
        try:
            self.cfg.update(json.load(open(CONFIG)))
        except Exception:
            pass
        self.q = queue.Queue()
        self.link = Link(self.q)
        self.cams = CamLink()
        self.cams_on = bool(self.cfg.get('cameras', True)) and Image is not None
        self.cam_seen = {'front': 0.0, 'rear': 0.0}
        self.cam_fps = {'front': 0.0, 'rear': 0.0}
        self.cam_counted = {'front': (0, time.time()), 'rear': (0, time.time())}
        self.state = 'off'                    # off | connecting | on
        self.held = set()                     # W A S D F R G B currently held
        self.pending_release = {}
        self.last_drive = (0, 0)
        self.enc, self.enc_t, self.enc_rate = [0, 0], None, [0.0, 0.0]
        self.last_e = 0.0
        self.arm = {'arm': 0.0, 'bucket': 0.0, 'on': False, 'moving': False, 'manual': False}
        self.have_j = False
        self.drive_since, self.enc_at_drive = None, None
        self.shared = False                   # True: through the autonomy's wheel bridge
        self.mission, self.paused = '', False
        self.campi = (0.0, None, '')          # (time, temp C, throttled) of the camera Pi
        threading.Thread(target=self.campi_loop, daemon=True).start()
        self.build()
        self.root.after(50, self.poll)
        self.root.after(100, self.tick)
        self.root.after(300, self.connect)
        self.root.after(200, self.root.focus_force)

    # ---------- window ----------
    def build(self):
        r = self.root
        r.title('Rover Control')
        r.configure(bg=BG)
        r.minsize(1560, 700)
        st = ttk.Style(r)
        st.theme_use('clam')
        st.configure('TScale', background=PANEL, troughcolor=KEY_OFF)
        st.configure('Horizontal.TProgressbar', background=KEY_ON, troughcolor=KEY_OFF,
                     bordercolor=PANEL, lightcolor=KEY_ON, darkcolor=KEY_ON)
        big = ('Sans', 13, 'bold'); self.f_small = ('Sans', 10)

        top = tk.Frame(r, bg=BG); top.pack(fill='x', padx=14, pady=(12, 6))
        self.dot = tk.Label(top, text='●', fg=DIM, bg=BG, font=('Sans', 18)); self.dot.pack(side='left')
        self.status = tk.Label(top, text='Not connected', fg=FG, bg=BG, font=big); self.status.pack(side='left', padx=6)
        tk.Button(top, text='Settings', command=self.settings, bg=KEY_OFF, fg=FG, relief='flat',
                  activebackground=KEY_ON, padx=10, takefocus=0).pack(side='right', padx=4)
        self.btn_conn = tk.Button(top, text='Connect', command=self.toggle_connect, bg=KEY_OFF, fg=FG,
                                  relief='flat', activebackground=KEY_ON, padx=10, takefocus=0)
        self.btn_conn.pack(side='right', padx=4)
        self.btn_cams = tk.Button(top, text='', command=self.toggle_cams, bg=KEY_OFF, fg=FG, relief='flat',
                                  activebackground=KEY_ON, padx=10, takefocus=0)
        self.btn_cams.pack(side='right', padx=4)
        self.warn = tk.Label(r, text='', fg=WARN, bg=BG, font=('Sans', 11, 'bold'), anchor='w')
        self.warn.pack(fill='x', padx=16)
        bar = tk.Frame(r, bg=PANEL); bar.pack(fill='x', padx=15, pady=(2, 0))
        self.l_mission = tk.Label(bar, text='', fg=FG, bg=PANEL, font=('Sans', 15, 'bold'), anchor='w')
        self.l_mission.pack(side='left', fill='x', expand=True, padx=10, pady=8)
        self.mbtn = {}
        for key, text, cmd in (('pause', 'PAUSE', self.toggle_pause), ('continue', 'CONTINUE', lambda: self.mission_cmd('CONTINUE')),
                               ('start', 'START', lambda: self.mission_cmd('START'))):
            b = tk.Button(bar, text=text, command=cmd, bg=KEY_OFF, fg=FG, relief='flat', font=big,
                          activebackground=KEY_ON, padx=14, takefocus=0, state='disabled')
            b.pack(side='right', padx=6, pady=6); self.mbtn[key] = b

        body = tk.Frame(r, bg=BG); body.pack(fill='both', expand=True, padx=10, pady=6)
        cams = tk.Frame(body, bg=PANEL); cams.pack(side='right', fill='y', padx=5)
        self.cam_view, self.cam_title = {}, {}
        for name, title in (('front', 'FRONT  (D435i colour)'), ('rear', 'REAR  (bucket)')):
            self.cam_title[name] = tk.Label(cams, text=title, fg=DIM, bg=PANEL, font=('Sans', 10, 'bold'))
            self.cam_title[name].pack(anchor='w', padx=10, pady=(8, 2))
            self.cam_view[name] = tk.Label(cams, bg='#111418', fg=DIM, font=('Sans', 11), compound='center')
            self.cam_view[name].pack(padx=10)
        self.blank = {}
        drive = self.panel(body, 'DRIVE'); arm = self.panel(body, 'ARM & BUCKET'); side = self.panel(body, 'KEYS PRESSED')

        # drive keys
        self.caps = {}
        g = tk.Frame(drive, bg=PANEL); g.pack(pady=8)
        self.cap(g, 'W', 'W\nforward', 0, 1); self.cap(g, 'A', 'A\nleft', 1, 0)
        self.cap(g, 'S', 'S\nback', 1, 1); self.cap(g, 'D', 'D\nright', 1, 2)
        self.v_speed = tk.IntVar(value=int(self.cfg['speed'])); self.v_turn = tk.IntVar(value=int(self.cfg['turn']))
        self.slider(drive, 'Speed  (Q / Z)', self.v_speed, 10, 100)
        self.slider(drive, 'Turn power  (E / C)', self.v_turn, 10, 100)
        self.l_cmd = self.readout(drive, 'Wheel power')
        self.l_enc = self.readout(drive, 'Rear encoders')

        # arm + bucket
        row = tk.Frame(arm, bg=PANEL); row.pack(fill='x', pady=(6, 2))
        self.btn_arm = tk.Button(row, text='ARM ON', command=self.arm_on, bg=KEY_OFF, fg=FG, relief='flat',
                                 font=big, activebackground=KEY_ON, padx=14, takefocus=0)
        self.btn_arm.pack(side='left', padx=8)
        self.l_armstate = tk.Label(row, text='arm: off', fg=DIM, bg=PANEL, font=self.f_small); self.l_armstate.pack(side='left')

        self.arm_bar, self.l_arm = self.gauge(arm, f'Arm   {ARM_LOWEST} = lowest safe, 90 = up', 90)
        g2 = tk.Frame(arm, bg=PANEL); g2.pack(pady=4)
        self.cap(g2, 'F', 'F\narm up', 0, 0); self.cap(g2, 'R', 'R\narm down', 0, 1)
        self.v_armgo = tk.IntVar(value=ARM_LOWEST); self.goto(arm, self.v_armgo, ARM_LOWEST, 90, lambda: self.send(f'A {self.v_armgo.get()}'))

        self.bucket_bar, self.l_bucket = self.gauge(arm, 'Bucket   20 = scoop end, 160 = dump end', 160)
        g3 = tk.Frame(arm, bg=PANEL); g3.pack(pady=4)
        self.cap(g3, 'G', 'G\nscoop', 0, 0); self.cap(g3, 'B', 'B\ndump', 0, 1)
        self.v_bucketgo = tk.IntVar(value=90); self.goto(arm, self.v_bucketgo, 20, 160, lambda: self.send(f'B {self.v_bucketgo.get()}'))

        # side: STOP + key log
        tk.Button(side, text='STOP\n(Space)', command=self.stop_all, bg=BAD, fg='white', relief='flat',
                  font=('Sans', 16, 'bold'), activebackground='#ff7b72', height=3, takefocus=0).pack(fill='x', padx=10, pady=8)
        tk.Label(side, text='ROVER STATUS', fg=DIM, bg=PANEL, font=('Sans', 10, 'bold')).pack(anchor='w', padx=10)
        sg = tk.Frame(side, bg=PANEL); sg.pack(fill='x', padx=10, pady=(0, 8))
        self.l_stat = {}
        for i, (key, label) in enumerate((('brain', 'Brain Pi'), ('campi', 'Camera Pi'), ('esp', 'ESP32'),
                                          ('lidar', 'Lidar'), ('depth', 'Depth camera'), ('front', 'Front camera'),
                                          ('rear', 'Rear Pi camera'), ('gyro', 'Gyro'), ('ekf', 'Position (EKF)'))):
            tk.Label(sg, text=label, fg=DIM, bg=PANEL, font=self.f_small, anchor='w').grid(row=i, column=0, sticky='w')
            self.l_stat[key] = tk.Label(sg, text='-', fg=DIM, bg=PANEL, font=('Monospace', 10), anchor='w')
            self.l_stat[key].grid(row=i, column=1, sticky='w', padx=(8, 0))
        self.log = tk.Listbox(side, bg=BG, fg=FG, font=('Monospace', 10), height=7, borderwidth=0,
                              highlightthickness=0, activestyle='none', takefocus=0)
        self.log.pack(fill='both', expand=True, padx=10, pady=(0, 10))

        tk.Label(r, text='Keys work while this window is selected. Let go, or click outside it, and the wheels stop.'
                 '   The red E-stop on the rover always wins.', fg=DIM, bg=BG, font=self.f_small).pack(pady=(0, 8))

        for seq in ('<KeyPress>', '<KeyRelease>'):
            r.bind_all(seq, self.on_key)
        r.bind('<FocusOut>', lambda e: self.release_all('window not selected') if e.widget is r else None)
        r.protocol('WM_DELETE_WINDOW', self.quit)
        for name in self.cam_view:
            self.show_blank(name, 'cameras off' if not self.cams_on else 'waiting for pictures ...')
        self.btn_cams.config(text='Cameras: ON' if self.cams_on else 'Cameras: OFF')
        if Image is None:
            self.btn_cams.config(text='Cameras: need python3-pil.imagetk', state='disabled')

    CAM_SIZE = (512, 290)                          # each view, in the window

    def show_blank(self, name, text):
        if Image is None:
            self.cam_view[name].config(text=text, width=60, height=16); return
        if 'img' not in self.blank:
            self.blank['img'] = ImageTk.PhotoImage(Image.new('RGB', self.CAM_SIZE, '#111418'))
        self.cam_view[name].config(image=self.blank['img'], text=text)
        self.cam_view[name].image = self.blank['img']

    def toggle_cams(self):
        self.cams_on = not self.cams_on
        self.cfg['cameras'] = self.cams_on
        self.btn_cams.config(text='Cameras: ON' if self.cams_on else 'Cameras: OFF')
        if self.state != 'off':                    # restart the viewer (it also sends the status)
            self.cams.start(self.cfg['user'], self.cfg['host'], self.cams_on)
        if not self.cams_on:
            for name in self.cam_view:
                self.show_blank(name, 'cameras off')
        self.root.focus_set()

    def update_cams(self):
        now = time.time()
        for name, view in self.cam_view.items():
            img = self.cams.take(name)
            if img is not None:
                w, h = self.CAM_SIZE
                scale = min(w / img.width, h / img.height)
                img = img.resize((int(img.width * scale), int(img.height * scale)), Image.BILINEAR)
                photo = ImageTk.PhotoImage(img)
                view.config(image=photo, text=''); view.image = photo
                self.cam_seen[name] = now
            n0, t0 = self.cam_counted[name]
            if now - t0 >= 1.0:
                n = self.cams.counts.get(name, 0)
                self.cam_fps[name] = (n - n0) / (now - t0)
                self.cam_counted[name] = (n, now)
                base = 'FRONT  (D435i colour)' if name == 'front' else 'REAR  (bucket)'
                self.cam_title[name].config(text=f'{base}   {self.cam_fps[name]:.0f} fps' if self.cams_on else base)
            if self.cams_on and self.state != 'off' and now - self.cam_seen[name] > 3.0 and \
                    view.cget('text') == '':
                self.show_blank(name, 'no picture: cable to the camera Pi? camera service running?')
            elif self.cams_on and self.state != 'off' and now - self.cam_seen[name] > 3.0 and self.cams.error:
                view.config(text='brain: ' + self.cams.error[:70])

    def panel(self, parent, title):
        f = tk.Frame(parent, bg=PANEL); f.pack(side='left', fill='both', expand=True, padx=5)
        tk.Label(f, text=title, fg=DIM, bg=PANEL, font=('Sans', 10, 'bold')).pack(anchor='w', padx=10, pady=(8, 0))
        return f

    def cap(self, parent, key, text, row, col):
        l = tk.Label(parent, text=text, width=10, height=3, bg=KEY_OFF, fg=FG, font=('Sans', 11, 'bold'))
        l.grid(row=row, column=col, padx=4, pady=4)
        self.caps[key] = l

    def slider(self, parent, label, var, lo, hi):
        f = tk.Frame(parent, bg=PANEL); f.pack(fill='x', padx=12, pady=3)
        tk.Label(f, text=label, fg=FG, bg=PANEL, font=self.f_small).pack(anchor='w')
        row = tk.Frame(f, bg=PANEL); row.pack(fill='x')
        val = tk.Label(row, text=f'{var.get()} %', fg=FG, bg=PANEL, width=6, font=self.f_small); val.pack(side='right')
        ttk.Scale(row, from_=lo, to=hi, variable=var, takefocus=0,
                  command=lambda v: var.set(int(float(v)))).pack(side='left', fill='x', expand=True)
        var.trace_add('write', lambda *a: val.config(text=f'{var.get()} %'))

    def readout(self, parent, label):
        f = tk.Frame(parent, bg=PANEL); f.pack(fill='x', padx=12, pady=4)
        tk.Label(f, text=label, fg=DIM, bg=PANEL, font=self.f_small).pack(anchor='w')
        l = tk.Label(f, text='-', fg=FG, bg=PANEL, font=('Monospace', 11), justify='left'); l.pack(anchor='w')
        return l

    def gauge(self, parent, label, hi):
        f = tk.Frame(parent, bg=PANEL); f.pack(fill='x', padx=12, pady=(10, 0))
        tk.Label(f, text=label, fg=DIM, bg=PANEL, font=self.f_small).pack(anchor='w')
        row = tk.Frame(f, bg=PANEL); row.pack(fill='x')
        val = tk.Label(row, text='-', fg=FG, bg=PANEL, width=7, font=('Monospace', 12, 'bold')); val.pack(side='right')
        bar = ttk.Progressbar(row, maximum=hi, style='Horizontal.TProgressbar'); bar.pack(side='left', fill='x', expand=True)
        return bar, val

    def goto(self, parent, var, lo, hi, go):
        f = tk.Frame(parent, bg=PANEL); f.pack(fill='x', padx=12, pady=(0, 4))
        val = tk.Label(f, text=str(var.get()), fg=FG, bg=PANEL, width=4, font=self.f_small)
        ttk.Scale(f, from_=lo, to=hi, variable=var, takefocus=0,
                  command=lambda v: var.set(int(float(v)))).pack(side='left', fill='x', expand=True)
        var.trace_add('write', lambda *a: val.config(text=str(var.get())))
        val.pack(side='left')
        tk.Button(f, text='Go', command=lambda: (go(), self.root.focus_set()), bg=KEY_OFF, fg=FG, relief='flat',
                  takefocus=0, activebackground=KEY_ON).pack(side='left', padx=4)

    def note(self, text):
        self.log.insert(0, time.strftime('%H:%M:%S  ') + text)
        self.log.delete(60, 'end')

    # ---------- connection ----------
    def toggle_connect(self):
        if self.state == 'off':
            self.connect()
        else:
            self.disconnect('disconnected')
        self.root.focus_set()

    def connect(self):
        self.set_status('connecting', f"Connecting to {self.cfg['host']} ...", WARN)
        self.have_j = False
        self.shared, self.mission, self.paused = False, '', False
        self.link.start(self.cfg['user'], self.cfg['host'])
        self.cams.start(self.cfg['user'], self.cfg['host'], self.cams_on)
        self.btn_conn.config(text='Disconnect')

    def disconnect(self, why):
        self.release_all(None)
        self.link.stop()
        self.cams.stop()
        self.set_status('off', f'Not connected ({why})', DIM)
        self.btn_conn.config(text='Connect')

    def set_status(self, state, text, colour):
        self.state = state
        self.status.config(text=text); self.dot.config(fg=colour)

    def send(self, cmd):
        if self.state == 'on':
            self.link.send(cmd)

    # ---------- keys ----------
    def on_key(self, e):
        if isinstance(e.widget, tk.Entry):           # typing in Settings
            return
        k = e.keysym if e.keysym in self.DRIVE else e.keysym.lower()
        if e.type == tk.EventType.KeyPress:
            if k in self.pending_release:            # X11 auto-repeat: ignore the fake release
                self.root.after_cancel(self.pending_release.pop(k))
                return
            if k in ('space', 'escape'):
                self.stop_all(); return
            if k in ('q', 'z'):
                self.v_speed.set(max(10, min(100, self.v_speed.get() + (10 if k == 'q' else -10))))
                self.note(f"speed {self.v_speed.get()} %"); return
            if k in ('e', 'c'):
                self.v_turn.set(max(10, min(100, self.v_turn.get() + (10 if k == 'e' else -10))))
                self.note(f"turn power {self.v_turn.get()} %"); return
            name = self.DRIVE.get(k) or self.ARM.get(k)
            if name and name not in self.held:
                self.held.add(name); self.caps[name].config(bg=KEY_ON)
                self.note(f'{name} pressed')
        else:
            if k not in self.pending_release:
                self.pending_release[k] = self.root.after(60, lambda: self.release(k))

    def release(self, k):
        self.pending_release.pop(k, None)
        name = self.DRIVE.get(k) or self.ARM.get(k)
        if name in self.held:
            self.held.discard(name); self.caps[name].config(bg=KEY_OFF)
            self.note(f'{name} released')
            if name in 'FR' and self.arm['on']:
                self.send(f"A {self.arm['arm']:.1f}")     # stop where it is now
            if name in 'GB':
                self.send(f"B {self.arm['bucket']:.1f}")

    def release_all(self, why):
        had = bool(self.held)
        for name in list(self.held):
            self.caps[name].config(bg=KEY_OFF)
        self.held.clear()
        for after_id in self.pending_release.values():
            self.root.after_cancel(after_id)
        self.pending_release.clear()
        if self.last_drive != (0, 0):
            self.send('S'); self.last_drive = (0, 0)
        if had and why:
            self.note(f'all keys released ({why})')

    def stop_all(self):
        self.release_all(None)
        if self.shared:                              # wheels held, the autonomy waits for RESUME
            self.send('PAUSE'); self.note('STOP: autonomy PAUSED (press RESUME to hand back)')
        else:
            self.send('X'); self.note('STOP')

    # ---------- the autonomy (only through the shared link) ----------
    def hand_ok(self):
        """Same rule as esp32_bridge: hand driving only while the autonomy is not driving."""
        m = self.mission
        return not self.shared or self.paused or not m or m.startswith(('DIGGING', 'DONE', 'FAILED'))

    def toggle_pause(self):
        if self.shared:
            self.send('RESUME' if self.paused else 'PAUSE')
            self.note('RESUME sent' if self.paused else 'PAUSE sent')
        self.root.focus_set()

    def mission_cmd(self, what):
        if what == 'CONTINUE' and not messagebox.askokcancel(
                'Hand back to the autonomy?', 'The rover will drive to the construction zone by itself.\n\n'
                'Arm and bucket in the carry position? Everyone clear?'):
            self.root.focus_set(); return
        self.send(what); self.root.focus_set()

    MISSION_TEXT = (   # status prefix -> (text, colour)
        ('WAITING_LOCK', ('Autonomy: waiting for the arena lock-in', WARN)),
        ('WAITING_GYRO', ('Autonomy: measuring the gyro: keep the rover still', WARN)),
        ('WAITING_NAV2', ('Autonomy: starting the navigation ...', WARN)),
        ('WAITING_START', ('Autonomy READY: press START', GOOD)),
        ('LOOK_AROUND', ('Autonomy: looking around (one slow turn)', KEY_ON)),
        ('TO_EXCAVATION', ('Autonomy: driving to the EXCAVATION zone', KEY_ON)),
        ('DIGGING (operator', ('AT THE EXCAVATION ZONE: DIG NOW (arm, bucket, wheels are yours), then CONTINUE', WARN)),
        ('DIGGING', ('Autonomy: digging stand-in (5 s)', KEY_ON)),
        ('TO_CONSTRUCTION', ('Autonomy: driving to the CONSTRUCTION zone', KEY_ON)),
        ('DONE', ('AT THE CONSTRUCTION ZONE: DUMP NOW (arm, bucket, wheels are yours)', GOOD)),
        ('FAILED', ('Autonomy FAILED', BAD)),
    )

    def update_mission_bar(self):
        m = self.mission
        if self.state != 'on':
            text, col = '', DIM
        elif not self.shared:
            text, col = 'Autonomy not running: you drive (the app has the ESP32 to itself)', DIM
        elif self.paused:
            text, col = 'PAUSED by you: wheels held, you can drive. RESUME hands back to the autonomy', BAD
        elif not m:
            text, col = 'Autonomy bridge running, no mission', DIM
        else:
            text, col = m[:90], FG
            for prefix, (t, c) in self.MISSION_TEXT:
                if m.startswith(prefix):
                    text, col = (t + m[len('FAILED'):][:60] + '  (you can drive)') if prefix == 'FAILED' else t, c
                    break
        self.l_mission.config(text=text, fg=col)
        on = self.state == 'on' and self.shared
        self.mbtn['start'].config(state='normal' if on and m.startswith('WAITING_START') else 'disabled')
        self.mbtn['continue'].config(state='normal' if on and m.startswith('DIGGING (operator') else 'disabled')
        self.mbtn['pause'].config(state='normal' if on else 'disabled', text='RESUME' if self.paused else 'PAUSE',
                                  bg=BAD if self.paused else KEY_OFF)

    # ---------- status panel ----------
    def campi_loop(self):
        """Every 5 s: the camera Pi's temperature and power flags, through the brain."""
        while True:
            time.sleep(5)
            if self.state != 'on':
                continue
            try:
                r = subprocess.run(['ssh', '-T', '-o', 'BatchMode=yes', '-o', 'ConnectTimeout=5',
                                    '-o', 'HostKeyAlias=trishul-cam-pi.local', '-o', 'StrictHostKeyChecking=accept-new',
                                    '-J', f"{self.cfg['user']}@{self.cfg['host']}", 'ubuntu@10.10.0.2',
                                    'cat /sys/class/thermal/thermal_zone0/temp; vcgencmd get_throttled'],
                                   capture_output=True, text=True, timeout=12)
                lines = r.stdout.split()
                self.campi = (time.time(), int(lines[0]) / 1000, lines[1].split('=')[-1] if len(lines) > 1 else '?')
            except Exception:
                pass

    def update_status(self):
        now = time.time()
        L = self.l_stat
        def put(key, text, col):
            L[key].config(text=text, fg=col)
        def rate(key, hz, good):             # green = normal, red = abnormal
            if hz is None:
                put(key, 'no data', BAD)
            else:
                put(key, f'{hz:5.1f} /s', GOOD if hz >= good else BAD)
        if self.state != 'on':
            for k in L:
                put(k, '-', DIM)
            return
        t, st = self.cams.stat
        fresh = now - t < 3
        if fresh and 'temp' in st:
            # 4 cores; the travel stack alone keeps the load at 7-9 and Nav2 still never
            # misses its 10 Hz loop (2027-01-02): red from 10 = really falling behind
            c, ld = st['temp'], st.get('load', 0)
            put('brain', f"{c:4.0f} C  load {ld:.1f}", GOOD if c < 70 and ld < 10 else BAD)
        else:
            put('brain', 'no status from the brain', BAD)
        t2, c2, thr = self.campi
        if now - t2 < 15 and c2 is not None:
            ok = thr in ('0x0', '0')
            put('campi', f"{c2:4.0f} C  {'power OK' if ok else 'POWER/HEAT FLAG ' + thr}",
                GOOD if c2 < 70 and ok else BAD)
        else:
            put('campi', 'not reachable', BAD)
        age = now - self.last_e
        put('esp', 'OK' + ('  (shared)' if self.shared else '') if age < 0.6 else 'NO DATA', GOOD if age < 0.6 else BAD)
        for key, good in (('lidar', 5), ('depth', 10), ('gyro', 40)):   # normal: 7, 15, 50
            rate(key, st.get(key) if fresh else None, good)
        if fresh and st.get('ekf'):
            rate('ekf', st['ekf'], 20)                     # normal: 30
        else:
            put('ekf', 'autonomy off' if not self.shared else 'no data', DIM if not self.shared else BAD)
        for key in ('front', 'rear'):
            if not self.cams_on:
                put(key, 'not watched', DIM)
            else:
                rate(key, self.cam_fps[key], 5 if key == 'front' else 2)   # sent at 8 and 5 /s

    def arm_on(self):
        if self.state != 'on':
            return
        if self.arm['on']:                          # button reads ARM OFF
            self.send('K'); self.note(f'ARM OFF sent: gliding to {ARM_LOWEST} deg, then limp')
            self.root.focus_set(); return
        if messagebox.askokcancel('Switch the arm on?',
                f'The arm moves straight up to {ARM_LOWEST} deg (its lowest safe angle)\n'
                'and holds there.\n\n'
                'Is everyone clear of the arm?'):
            self.send('O'); self.note('ARM ON sent')
        self.root.focus_set()

    # ---------- every 100 ms ----------
    def tick(self):
        self.root.after(100, self.tick)
        self.update_mission_bar(); self.update_status()
        if self.state != 'on':
            return
        h = self.held
        f = ('W' in h) - ('S' in h)
        t = ('D' in h) - ('A' in h)                  # +1 = turn right
        p, q = 255 * self.v_speed.get() / 100, 255 * self.v_turn.get() / 100
        if f == 0:
            left, right = t * q, -t * q              # spin on the spot
        else:
            left, right = f * p + t * q * 0.5, f * p - t * q * 0.5
        cmd = (int(max(-255, min(255, left))), int(max(-255, min(255, right))))
        if cmd != (0, 0):
            self.send(f'P {cmd[0]} {cmd[1]}')        # repeated: the ESP32 stops 0.5 s after the last
            if self.drive_since is None:
                self.drive_since, self.enc_at_drive = time.time(), list(self.enc)
        else:
            if self.last_drive != (0, 0):
                self.send('S')
            self.drive_since = None
        self.last_drive = cmd
        self.l_cmd.config(text=f'L {cmd[0]:+4d}   R {cmd[1]:+4d}   (of 255)')

        a = self.arm
        armdir = ('F' in h) - ('R' in h)
        if armdir and a['on']:
            self.send(f"A {max(float(ARM_LOWEST), min(90.0, a['arm'] + armdir * 8)):.1f}")
        # checked on the rover 2027-01-02: a HIGHER servo angle dumps (the app showed G raising
        # the angle while the bucket dumped), so G = lower angle = scoop, B = higher = dump
        bdir = ('B' in h) - ('G' in h)
        if bdir:
            self.send(f"B {max(20.0, min(160.0, a['bucket'] + bdir * 10)):.1f}")

        w = ''
        if cmd != (0, 0) and not self.hand_ok():
            w = 'The autonomy is driving: your driving keys are ignored (STOP / PAUSE to take over).'
        elif time.time() - self.last_e > 0.6:
            w = 'No data from the ESP32 (USB cable? ESP32 powered?)'
        elif a['manual']:
            w = 'The ROVER Wi-Fi page is in charge: close it, or this app is ignored.'
        elif self.drive_since and time.time() - self.drive_since > 1.0 and \
                max(abs(self.enc[0] - self.enc_at_drive[0]), abs(self.enc[1] - self.enc_at_drive[1])) < 5:
            w = 'Wheels are not turning: E-stop pressed, or motor battery off?'
        elif armdir and not a['on']:
            w = 'Arm is off: press ARM ON first (the bucket works without it).'
        self.warn.config(text=w)

    # ---------- data from the brain ----------
    def poll(self):
        self.root.after(50, self.poll)
        self.update_cams()
        while True:
            try:
                kind, v, src = self.q.get_nowait()
            except queue.Empty:
                break
            if src is not self.link.p:              # from an older connection
                continue
            if kind == 'err':
                self.note('brain: ' + v[:80])
                if 'Permission denied' in v or 'Host key' in v:
                    self.set_status('connecting', 'SSH login to the brain failed (see README)', BAD)
                elif 'Could not resolve' in v or 'timed out' in v or 'No route' in v:
                    self.set_status('connecting', f"Can't reach {self.cfg['host']} (same Wi-Fi?)", BAD)
            elif kind == 'end':
                if self.state != 'off':
                    self.release_all(None)
                    self.cams.stop()
                    if self.state == 'on':
                        self.set_status('off', 'Connection lost: press Connect to retry', BAD)
                    else:
                        self.state = 'off'
                    self.btn_conn.config(text='Connect')
                    self.link.p = None
            else:
                self.handle(v)

    def handle(self, line):
        p = line.split()
        if not p:
            return
        if p[0] == 'E' and len(p) == 4:
            try:
                l, r, ms = int(p[1]), int(p[2]), int(p[3])
            except ValueError:
                return
            if self.enc_t is not None and ms > self.enc_t:
                dt = (ms - self.enc_t) / 1000
                self.enc_rate = [0.8 * self.enc_rate[0] + 0.2 * (l - self.enc[0]) / dt,
                                 0.8 * self.enc_rate[1] + 0.2 * (r - self.enc[1]) / dt]
            self.enc, self.enc_t, self.last_e = [l, r], ms, time.time()
            self.l_enc.config(text=f'L {l:7d}  ({self.enc_rate[0]:+5.0f}/s)\nR {r:7d}  ({self.enc_rate[1]:+5.0f}/s)')
        elif p[0] == 'J' and len(p) == 6:
            try:
                a = {'arm': float(p[1]), 'bucket': float(p[2]), 'on': p[3] == '1',
                     'moving': p[4] == '1', 'manual': p[5] == '1'}
            except ValueError:
                return
            if not self.have_j:                      # start the Go sliders where things are
                self.have_j = True
                self.v_bucketgo.set(int(a['bucket'])); self.v_armgo.set(max(ARM_LOWEST, int(a['arm'])))
            self.arm = a
            self.arm_bar['value'] = a['arm']; self.l_arm.config(text=f"{a['arm']:5.1f}°")
            self.bucket_bar['value'] = a['bucket']; self.l_bucket.config(text=f"{a['bucket']:5.1f}°")
            self.l_armstate.config(text=('arm: ON' if a['on'] else 'arm: off') + ('  (moving)' if a['moving'] else ''),
                                   fg=GOOD if a['on'] else DIM)
            self.btn_arm.config(text='ARM OFF' if a['on'] else 'ARM ON')
        elif p[0] == 'MISSION':
            text = line[8:]
            if text != self.mission:
                self.note('mission: ' + text[:60])
            self.mission = text
        elif p[0] == 'PAUSED' and len(p) == 2:
            self.paused = p[1] == '1'
        elif p[0] == 'NOTE':
            self.note(line[5:][:80])
        elif p[0] == 'PORT' and p[1] == 'shared':
            self.shared = True
            self.set_status('on', 'Connected through the autonomy (ESP32 shared with its wheel bridge)', GOOD)
            self.last_e = time.time()
            self.note('connected, sharing the ESP32 with the autonomy')
            if self.cams_on:
                # the pictures cost the brain ~half a core while it drives: off by
                # default here (not saved: a solo connection still starts with them)
                self.cams_on = False
                self.btn_cams.config(text='Cameras: OFF')
                self.cams.start(self.cfg['user'], self.cfg['host'], False)
                for name in self.cam_view:
                    self.show_blank(name, 'cameras off: press Cameras to look')
                self.note('cameras off to spare the brain (press Cameras to look)')
        elif p[0] == 'PORT':
            self.set_status('on', f"Connected: ESP32 on {p[1]}" + (f" ({p[2]})" if p[2] != '-' else ''), GOOD)
            self.last_e = time.time()
            self.note(f'connected, ESP32 on {p[1]}')
        elif p[0] == 'NOESP32':
            self.set_status('connecting', 'Brain reached, but no ESP32 found', BAD)
            self.note(line[8:][:80])
            messagebox.showwarning('No ESP32', line[8:] or 'The ESP32 did not answer.')
        elif p[0] in ('READY', 'CFG'):
            self.note('ESP32: ' + line[:60])
        elif p[0] in ('LOST', 'ERROR'):
            self.note(line[:80])

    # ---------- settings ----------
    def settings(self):
        d = tk.Toplevel(self.root, bg=PANEL); d.title('Settings'); d.transient(self.root); d.resizable(False, False)
        vals = {}
        for i, (k, label) in enumerate((('host', 'Brain Pi address'), ('user', 'Brain Pi user'))):
            tk.Label(d, text=label, fg=FG, bg=PANEL).grid(row=i, column=0, sticky='w', padx=10, pady=6)
            v = tk.StringVar(value=self.cfg[k]); vals[k] = v
            tk.Entry(d, textvariable=v, width=28).grid(row=i, column=1, padx=10, pady=6)
        tk.Label(d, text='Speed and turn sliders are saved when you close the app.', fg=DIM, bg=PANEL,
                 font=self.f_small).grid(row=2, column=0, columnspan=2, padx=10)
        def save():
            for k, v in vals.items():
                self.cfg[k] = v.get().strip()
            self.save_cfg(); d.destroy()
            self.disconnect('settings changed'); self.connect()
        tk.Button(d, text='Save and reconnect', command=save, bg=KEY_ON, fg='white', relief='flat').grid(
            row=3, column=0, columnspan=2, pady=10)

    def save_cfg(self):
        self.cfg['speed'], self.cfg['turn'] = self.v_speed.get(), self.v_turn.get()
        os.makedirs(os.path.dirname(CONFIG), exist_ok=True)
        with open(CONFIG, 'w') as fh:
            json.dump(self.cfg, fh, indent=1)

    def quit(self):
        self.save_cfg()
        self.release_all(None)
        self.link.stop()
        self.cams.stop()
        self.root.destroy()


if __name__ == '__main__':
    root = tk.Tk(className='rover-teleop')
    App(root)
    root.mainloop()
