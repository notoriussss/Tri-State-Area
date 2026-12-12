# 03 — Control Panel and Project Ecosystem

This document specifies how the refactored collector control panels (`:8081`) integrate with the Overhead Viewer (`:8082`) and Perry Panel (`:8083`), and defines the upgraded 2D Arena Map and UI for each robot's panel.

---

## 1. Four-Panel System Topology

```text
+----------------------------------+        /world/state (20 Hz)        +----------------------------------+
|   Overhead Host (192.168.1.107)  |----------------------------------->|  Phineas Pi 5 (192.168.1.100)    |
|  - overhead_node                 |        /world/sensors (20 Hz)      |  - collector_node (phineas)      |
|  - viewer_node (:8082)           |---+                                |  - Web Panel (:8081)             |
|    Raw/Rectified/Mask + Radar    |   |                                +----------------------------------+
+----------------------------------+   |                                         ^              |
                                       |    /phineas/plan & /ferb/plan (5-10 Hz) |              |
                                       |    (P2P target & trajectory sharing)    v              |
+----------------------------------+   |                                +----------------------------------+
|   Perry Panel (localhost:8083)   |<--+------------------------------->|   Ferb Pi 5 (192.168.1.109)      |
|  - perry_sim_node / manipulator  |   /zone/request, /zone/release     |  - collector_node (ferb)         |
|  - Zone state, Queue, Counts     |   /zone/occupant (2 Hz), /perry/state  - Web Panel (:8081)          |
+----------------------------------+                                    +----------------------------------+
```

### Summary of Existing Panels in the Repo

1. **`http://192.168.1.100:8081/` (Phineas) & `http://192.168.1.109:8081/` (Ferb)**
   - Served by `fleet_ros/web_server.py`.
   - Exposes `GET /` (HTML/JS dashboard), `GET /api/status` (JSON snapshot every 250 ms), `GET /api/log?since=<seq>`, `POST /api/cmd` (`vx, vy, wz`), and `POST /api/mode` (`auto: bool`).
2. **`http://192.168.1.107:8082/` (Overhead Viewer)**
   - Served by `overhead_core/static/viewer.html` (`viewer_node`).
   - Displays Raw / Rectified / Mask MJPEG streams, FPS, cube & robot counts, calibration state (`/recalibrate`), snapshot download, and per-robot obstacle radar (`CLEAR`, `SLOW`, `STOP`, nearest obstacle distance & kind, TTC).
3. **`http://localhost:8083/` (Perry Simulator / Zone Arbiter Panel)**
   - Served by `overhead_core/static/perry_panel.html` (`perry_sim_node`).
   - Displays Perry state (`FREE`, `RECEIVING`, `PICKING`, `DROPPING`, `SCANNING`, `STOP`, `BLOCKED`), `Mode`, `Occupant`, `Holder`, `Lease` remaining seconds, `Gate` (`OPEN`/`CLOSED`), `Parked OK`, `Queue`, and cube counts by color (`blue`, `yellow`).

> **IP / Env Consistency Note:** `fleetV2/instrucciones_interfaz.md` lists legacy `10.217.177.*` IPs while `overhead/wsl/robots.env` lists `192.168.1.108;192.168.1.109` and the user currently accesses `192.168.1.100:8081` (Phineas), `192.168.1.109:8081` (Ferb), `192.168.1.107:8082` (Overhead), and `localhost:8083` (Perry). Keep host/IP settings externalized in `robots.env` / launch docs without hardcoding IPs in Python code.

---

## 2. Refactored Collector Control Panel (`:8081`)

Because the robots no longer use onboard cameras or beacons, the `:8081` panel becomes the **tactical command & map view** built purely from `/world/state`, `/world/sensors`, `/<peer>/plan`, `/zone/occupant`, and local HAL telemetry.

### 2.1 Live 2D Arena Map Canvas

Rendered in real time (`250 ms` polling or faster `100–150 ms` refresh) using arena coordinates (`0..1.28 m` × `0..0.70 m`):

| Visual Element | Representation on Map | Source |
|---|---|---|
| **Arena border & safe margin** | Solid gray border (`1.165 × 0.70 m`) + dashed inner `0.15 m` safe transit margin | `arena_map.py` constants |
| **Delivery notch & green entry line** | Blue-tinted notch (`x ∈ [1.165, 1.28]`, `y ∈ [0.27, 0.44]`) + bright green line at `x = 1.165 m` + pre-zone lane markers (`y=0.31` Ferb, `y=0.40` Phineas) | `arena_map.py` |
| **Yellow, Blue, and Red cubes** | Color-coded squares (`#eab308` yellow, `#3b82f6` blue, `#ef4444` red) with `#id` label. Red cubes draw a dashed `0.12 m` exclusion ring. Target cube gets a white highlight ring; unreachable cubes show an `X` + reason; peer-claimed cubes show a purple ring | `/world/state` + `mission.py` |
| **Own robot (`phineas` or `ferb`)** | Green circle (`r = 0.095 m`) + heading arrow (`theta`) + front scoop bracket + own `RobotPlan.path` solid cyan polyline + target approach pose crosshair | `/world/state` + `path_planner.py` |
| **Other robot (peer)** | Purple circle + heading arrow (`theta`) + peer `RobotPlan.path` dashed purple polyline + peer target cube ID badge | `/world/state` + `/<peer>/plan` |
| **Zone occupant indicator** | Notch border turns amber/purple when peer holds `/zone/occupant`, green when own robot holds it, red when Perry gate is closed | `/zone/occupant` + `/perry/state` |

### 2.2 Telemetry & Diagnostics Card

Required fields on `/api/status` and displayed cleanly in the UI:

- **Identity & Mode:** Robot name (`PHINEAS` / `FERB`), `MANUAL` / `AUTO` badge, `HAL Mode` (`run`, `stopped_line`, `stopped_watchdog`, `stopped_pose_lost`, `manual`).
- **Planner & Coordination:** `FSM State` (e.g. `GO_TO_APPROACH`, `PUSH_TO_PREZONE`, `WAIT_ZONE`, `DELIVER_PUSH`, `TRAFFIC_WAIT`), `Target Cube` (`#id` + color + coordinates), `Peer State` & `Peer Target`, `Zone Status` (`FREE` / `HELD_BY_US` / `HELD_BY_PEER` / `GATE_CLOSED` / `NO_HEARTBEAT`).
- **Perception & Safety:**
  - `Camera Age` (`ms` since last `/world/state` on local clock).
  - `Pose Lost` indicator (turns red with duration after `>= 3.0 s` without own pose, matching `FLEET_HANDOFF_delivery_3.md` §2.1.4).
  - `Line Sensor` (`white` / `BLACK` + `AO mV` reading from Fusion HAT+ ADC).
  - `Obstacle Guard` (`CLEAR` / `SLOW` / `STOP` + nearest kind & distance).
  - `Delivered Count` (session count confirmed by Perry release).
- **Live Event Log Panel:** Scrollable tail of `/api/log?since=...` showing state transitions, target claims, zone requests/grants/releases, obstacle-guard interventions, and line escapes.

### 2.3 Operator Controls

- **Start AUTO / Pause AUTO** toggle button (`POST /api/mode`).
- **Emergency STOP** button (immediately drops to `MANUAL` and sends `(0, 0, 0)`).
- **Manual Teleop Pad + Keyboard (`W/S/A/D/Q/E`, `Space`)** with adjustable **Speed Slider (`10%–100%`)** (preserved from `Ferb-Recolector` so hardware testing and recovery remain effortless).

---

## 3. Contract Compatibility

This panel and coordination design **requires zero breaking changes** to `interfaces/tsa_interfaces` or `interfaces/multirobot_interfaces`:

- Uses `/world/state` (`tsa_interfaces/msg/WorldState`) and `/world/sensors` (`tsa_interfaces/msg/VirtualSensors`) as defined in `docs/contract.md`.
- Publishes & subscribes to `/phineas/plan` and `/ferb/plan` (`tsa_interfaces/msg/RobotPlan`) for trajectory sharing and `/<robot>/status` (`tsa_interfaces/msg/RobotStatus`) for HAL & `pose_lost` status.
- Calls Perry's `/zone/request`, `/zone/release`, `/zone/occupant`, and `/perry/state` directly per `docs/contract.md` (with optional compatibility for the O20 relay topics if enabled later).
