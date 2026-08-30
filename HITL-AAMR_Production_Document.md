# HITL-AAMR — Production Document
**Human-in-the-Loop Autonomous Adaptive MineRover**
SIH 2026 · PS 26039 · Team Trishul

---

## 0. Purpose of this document

This is the build reference for the whole system, with the **operator dashboard (UI) specified in full detail**, since that's the piece being built from scratch. Hardware/comms/software sections are summarized from the architecture already frozen across prior design sessions — use them as the checklist, not as new decisions.

Anything marked **[OPEN]** is not locked yet and needs a team decision before it's built.

---

## 1. System Recap

### 1.1 Hardware stack

| Layer | Component | Notes |
|---|---|---|
| Mobility | 4-wheel rocker-bogie chassis | 4× PG36M555-99.5K motors, encoders built into motors |
| Motor control | 2× BTS7960 driver | **[OPEN]** — one driver per motor pair confirmed with mech lead; current wiring diagram shows only one board for 4 motors, verify |
| Navigation sensing | RPLiDAR A1 | 2D LiDAR, `/scan`, primary geometry/SLAM sensor |
| Visual perception | Intel RealSense D435i (RGB-D) | RGB + depth, primary AI detection input |
| Night vision | Raspberry Pi NoIR Camera | Dedicated low-light sensor — not the same job as thermal |
| Thermal | MLX90640 | Heat-signature confirmation, not primary detector |
| Motion sensing | MPU9250 (IMU) | Wired to Pi 5 only (I2C), not ESP32 — avoids dual-master bus conflict |
| Gas/hazard sensing | MQ-9 (CO + combustible/CH₄) | Confirm MQ-4 is dropped, redundant with MQ-9 |
| O₂ sensing | Electrochemical O₂ sensor | **[OPEN]** — cost (~₹5–6k) vs. scoping out of prototype, pending team call |
| Environmental | DHT22 (temp/humidity) | |
| Low-level controller | ESP32 | Encoders, gas/env sensors, motor driver commands — talks to Pi over UART |
| Edge compute | Raspberry Pi 5 (8GB) | ROS 2, SLAM, perception, edge AI, dashboard backend |
| Comms hardware | WiFi/4G/Mesh module + LoRa module + optional relay node | WiFi = high-bandwidth in-range; LoRa = long-range/low-bandwidth critical alerts |
| Power | 12V 25Ah Li-ion + DC-DC converter + 5V regulator | Runtime **[OPEN]** — not yet calculated from real load |

### 1.2 Software stack

| Layer | Tech |
|---|---|
| OS | Ubuntu 24.04 LTS |
| Robotics middleware | ROS 2 Jazzy Jalisco |
| Simulation | Gazebo Harmonic |
| Visualization (dev/debug) | RViz2 |
| SLAM | SLAM Toolbox |
| Navigation | Nav2 |
| Localization | robot_localization + TF2 |
| Hardware abstraction | ros2_control |
| Perception | OpenCV + ONNX Runtime / TensorRT-class model (pretrained detector, e.g. YOLO-family) |
| Robot description | URDF/Xacro |

### 1.3 Communication architecture (recap)

```
DATA PRIORITY CLASSIFIER
  Critical  → gas alerts, victim detection, e-stop      (instant, bypasses queue)
  Important → map updates, pose, risk status             (sent when link allows)
  Bulk      → video, depth, thermal feed, logs            (sent when bandwidth allows)
        ↓
BANDWIDTH MANAGER → High / Medium / Low / Disconnected
        ↓
STORE-AND-FORWARD → local buffer on link loss, priority sync on reconnect
        ↓
NETWORK → Prototype: direct WiFi LAN
          Deployment: LoRa (long-range/low-bandwidth) + WiFi (in-range) + relay nodes
```

**Key point to hold onto (already agreed):** adaptive bandwidth does not solve underground range — it decides *what* gets sent given whatever link exists. Range is a connectivity-infrastructure problem (relay/mesh), which is architecturally separate from the priority/bandwidth logic.

---

## 2. Multi-Rover Mesh — how control actually works

This is currently a **target architecture, not a prototype requirement** (SIH demo = Rover 01 only). Documenting it now so the dashboard's data model doesn't have to be rebuilt later if a second rover is added.

### 2.1 Topology

```
        SURFACE / MISSION CONTROL (dashboard)
                    │
             Surface Gateway
             /              \
        Relay Node        Relay Node
            │                  │
        ROVER 01           ROVER 02
       (physical,          (future,
        prototype)        explorer/relay)
```

### 2.2 How multiple rovers are controlled without complexity explosion

- **Each rover publishes to its own namespaced ROS 2 topic set** — e.g. `/rover01/scan`, `/rover01/odom`, `/rover02/scan`, etc. This is the standard ROS 2 multi-robot pattern; the dashboard subscribes to whichever namespace is active.
- **The surface gateway aggregates all rovers into one shared Mine World Model** — hazard maps, victim detections, and route risk status are merged across rovers into a single spatial map, not shown as separate maps per rover. This is what lets the operator reason about the mine, not about individual robots.
- **The operator controls one rover at a time via an active-rover selector** in the dashboard (see UI spec below) — you do not want simultaneous joystick control of two rovers from one operator; that's a recipe for accidents. Switching "active" rover just changes which rover's `/cmd_vel` the teleop panel publishes to.
- **A rover can be flagged as a relay** — meaning it prioritizes forwarding Rover 02's data over its own bulk data (video) when acting in that role. This is a data-priority classifier setting, not a separate piece of software.
- **This is why the namespace + shared-world-model pattern matters**: it means adding Rover 02 later is a config change (new namespace subscription) not a UI rebuild — worth designing the dashboard's data layer this way from day one even though only one rover exists for the demo.

---

## 3. THE UI / OPERATOR DASHBOARD — Full Spec

### 3.1 Purpose & who uses it

Single operator (rescue team member) supervising the rover during a mission. Not a public-facing app — one authenticated session, one physical location (the surface control station laptop), during an active incident. This shapes almost every decision below: **favor clarity and reliability over polish or scale.**

### 3.2 Recommended tech stack

| Layer | Recommendation | Why |
|---|---|---|
| Frontend framework | **React + Vite** | You already use this exact combination for the Safe Journey admin dashboard — same stack, no new learning curve, and it's a legitimate, defensible choice to state in the PPT/demo (not picked arbitrarily) |
| Styling | **Tailwind CSS + shadcn/ui** | Fast to build a clean, consistent industrial-style UI without a design team; shadcn's components (cards, badges, sliders) map directly onto what this dashboard needs (status badges, gauges, panels) |
| ROS ↔ browser bridge | **rosbridge_suite + roslibjs** | The standard, well-documented Robot Web Tools pairing for ROS 2 ↔ browser communication over WebSocket (`ws://<pi-ip>:9090`). Actively maintained, huge community precedent, exactly what most hackathon/research rover dashboards use |
| Video streaming | **web_video_server** (MJPEG-over-HTTP) for the prototype | Zero extra infrastructure — installs as a ROS 2 package, serves each camera topic as an HTTP MJPEG stream your `<img>` tag can just point at. Good enough latency for a LAN demo, far simpler than WebRTC to get working reliably before a deadline |
| Video streaming (target/future) | **WebRTC** (gstreamer + webrtcbin, or Foxglove's approach) | Lower latency (~100–200ms vs MJPEG's higher lag), proper choice for a real deployment over degraded links — note this as "target architecture" in the PPT, don't try to build it under time pressure unless it's already working |
| Maps/spatial UI | Custom canvas/SVG rendering of `/map` (occupancy grid) + risk overlay, OR a lightweight library like **react-konva** | You don't need a full GIS library (Leaflet/Mapbox) — this is a local occupancy grid, not a real-world map; a canvas element rendering the grid + colored risk zones + rover pose icon is enough and keeps the bundle light |
| Backend (if needed beyond rosbridge) | **FastAPI** (Python) for anything rosbridge can't do directly (e.g. alert history, auth) | You already know FastAPI; only add this layer if you need persistence/auth beyond what ROS topics give you — don't add complexity you don't need |

**One honest caveat:** rosbridge_suite has no built-in authentication beyond a weak MAC-token scheme (rosauth), and by default exposes *every* topic/service to any connected client — meaning anyone on the WiFi network could technically publish to `/cmd_vel`. For a demo on an isolated hackathon WiFi network this is an acceptable risk; **don't present this as production-secure** if asked — say plainly it's a known limitation you'd address with an authenticated reverse proxy or topic allowlist for a real deployment.

### 3.3 System architecture (how the pieces connect)

```
Raspberry Pi 5 (rover)
  ├── ROS 2 nodes (SLAM, perception, risk engine, etc.)
  ├── rosbridge_websocket  → ws://<pi-ip>:9090
  └── web_video_server     → http://<pi-ip>:8080/stream?topic=/camera/image

           │  (WiFi LAN, or surface gateway/relay in deployment)
           ▼

Surface Laptop (browser)
  └── React app (Vite dev server or built static build)
        ├── roslibjs client → connects to ws://<pi-ip>:9090
        │     subscribes: /rover01/map, /odom, /gas/*, /risk_status, /alerts
        │     publishes:  /rover01/cmd_vel, /waypoint, /mode
        └── <img> tags → http://<pi-ip>:8080/stream?topic=/rover01/camera/image
                                                    /rover01/thermal/image
                                                    /rover01/nightvision/image
```

### 3.4 Screens / Layout

One primary screen — this is a mission-control dashboard, not a multi-page app. Structure as a fixed grid, not scrollable panels (operator should never have to scroll during a mission):

```
┌─────────────────────────────────────────────────────────────────┐
│  HEADER: Rover selector | Link status (High/Med/Low/Lost) |     │
│          Battery % | Mission timer                              │
├──────────────────────────┬────────────────────────────────────┤
│                          │                                    │
│   MINE MAP               │   LIVE CAMERA FEED                │
│   (occupancy grid +      │   [tab: RGB | Thermal | Night]    │
│    risk overlay +        │                                    │
│    rover position +      │                                    │
│    victim/hazard pins)   │                                    │
│                          │                                    │
├──────────────────────────┼────────────────────────────────────┤
│  GAS & ENVIRONMENT       │   TELEOP CONTROLS                 │
│  CH4/CO bar · O2 bar ·   │   [joystick / WASD] [speed slider] │
│  Temp · Humidity         │   [waypoint mode toggle]           │
│  Risk badge (color-coded)│   [E-STOP — large, always visible] │
├──────────────────────────┴────────────────────────────────────┤
│  ALERTS FEED (scrolling list, most recent on top,               │
│  color-coded by severity: 🔴 critical  🟡 caution  ⚪ info)      │
└─────────────────────────────────────────────────────────────────┘
```

**Non-negotiable UI rule:** the E-STOP button is visually distinct (large, red, fixed position, never moves) and its click handler should be as simple/direct as possible — publish directly to a dedicated stop topic, not routed through any other UI state. This mirrors the hardware e-stop's independence principle: the software path to stopping the rover should have as few points of failure as the design allows.

### 3.5 Visual style guide

Given the domain (mine safety, hazard monitoring, low-light usage in a demo room), lean **dark theme, high-contrast, industrial** — not a bright consumer-app look:

- **Background:** near-black / dark slate (`#0f1115` – `#1a1d24` range)
- **Primary text:** off-white / light gray, not pure white (reduces eye strain on a dark panel)
- **Status colors** (use consistently everywhere — map risk zones, alert badges, gas bars):
  - Green (`#22c55e`-ish) = Normal / Low risk
  - Amber (`#eab308`-ish) = Caution
  - Red (`#ef4444`-ish) = Critical / Restricted
  - Gray/Black (`#4b5563`-ish) = Unassessed / Unknown — **important**: don't default unassessed zones to green, that's exactly the "false safe" claim the risk-status system was designed to avoid
- **Accent (links, active states):** a single accent color, e.g. cyan or amber — pick one, use sparingly, don't rainbow the UI
- **Typography:** a monospace or semi-mono font (e.g. JetBrains Mono, IBM Plex Mono) for telemetry numbers/topic data reinforces the "engineering console" feel and is genuinely easier to scan for numeric data than a proportional font
- **Icons:** simple line icons (lucide-react, which is already available in this kind of React setup) — signal bars for link quality, a flame/gas icon for hazard, a person icon for victim detection

### 3.6 Multi-rover UI element (build the data layer now, UI element can be minimal)

Even with one physical rover, add a **rover selector dropdown/tabs in the header** now (`Rover 01` visible, `Rover 02` grayed out/"Future") — costs almost nothing to build alongside the namespaced topic structure from §2.2, and visually communicates the scalable architecture during the demo without needing a second rover to exist.

### 3.7 Hosting — does localhost work, or is something else needed?

**Short answer: yes, running it locally is not just acceptable, it's the correct choice — but "localhost" specifically is the wrong term for what you actually want.**

- `localhost` (127.0.0.1) only works if the dashboard and the ROS 2 stack are running on the *same machine*. In your setup they're not — the Pi 5 runs ROS 2, the laptop runs the browser. So the browser needs to connect to the **Pi's local network IP** (e.g. `ws://192.168.1.42:9090`), not `localhost`.
- For a hackathon demo, this is exactly the right architecture: **rover and laptop on the same WiFi network (or WiFi router carried with the rover setup), dashboard served from a dev server or a simple static build on the laptop, connecting to the Pi's LAN IP.** No public hosting, no cloud deployment, no domain name needed — judges are watching a live local demo, not accessing it remotely.
- If you want it to look more "production" without actually adding real infrastructure: run `npm run build` and serve the static build with a simple local server (`vite preview`, or `serve -s dist`) instead of the dev server — this is a 2-minute step that makes the app load faster and look more finished, with zero added complexity.
- **Don't reach for cloud hosting** (Vercel/Netlify/etc.) for this — it would need the rover's ROS 2 WebSocket to be internet-reachable, which means port-forwarding or a tunnel (ngrok, Tailscale) into a robot control interface with no built-in auth. That's a real security exposure for zero benefit in a local demo context, and adds a network dependency (internet reachability) that a mine-rescue system's own philosophy explicitly argues against relying on.

**Bottom line for the PPT/pitch:** state plainly that the dashboard runs as a local web application on the surface station laptop, connected to the rover over the local network/relay link — this is not a limitation, it's the architecturally correct choice for a system whose entire premise is working without dependable internet connectivity.

### 3.8 Build order (suggested milestones)

1. Get rosbridge_suite running on the Pi, confirm you can echo a topic from a bare HTML page with roslibjs (proves the pipe works before any UI exists)
2. Build the static layout (React + Tailwind grid from §3.4) with dummy/mock data — get the visual right first
3. Wire teleop controls to `/cmd_vel` — simplest possible control loop, test with real motors early
4. Wire live telemetry (gas, battery, link status) to real topics
5. Add web_video_server streams for camera feeds
6. Add the map + risk overlay rendering (hardest UI piece — do this after the rest works, so you have a working fallback demo even if the map view isn't finished)
7. Add alerts feed + E-STOP as the final safety-critical wiring, test it explicitly and repeatedly before demo day

---

## 4. Open decisions log (carry these into your next team sync)

- [ ] MQ-4 vs MQ-9 — confirm MQ-4 is dropped from BOM/diagram (redundant with MQ-9)
- [ ] O₂ sensor — keep at ~₹5–6k electrochemical cost, or scope out of physical prototype
- [ ] Motor driver count — confirm 2× BTS7960 actually appears in the wiring diagram (currently shows one board for 4 motors)
- [ ] Battery runtime — calculate from measured peak/nominal current draw once components are mounted
- [ ] Team ID field on Slide 1 — currently blank in one deck version, filled as SIH1343 in the other; confirm final ID before submission
