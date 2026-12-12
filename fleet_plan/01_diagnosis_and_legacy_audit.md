# 01 — Diagnosis and Legacy Audit

This document audits why `fleetV2` is failing on the real arena and maps which pieces of `Ferb-Recolector` (legacy reactive code) and `fleetV2` should be kept, dropped, or evolved.

---

## 1. Root-Cause Diagnosis of `fleetV2`

Inspection of `fleetV2` (`fleet_core/` and `fleet_ros/`) alongside the real-arena trace in `overhead/FLEET_HANDOFF_delivery_3.md` reveals six structural causes behind the current failures:

### 1.1 Monolithic, Unmaintainable State Machine & Navigation
- `fleetV2/fleet_core/fleet_core/state_machine.py` grew to **3,828 lines** and `navigation.py` to **1,118 lines** (far beyond the `~300`-line limit in `AGENTS.md` §4.5).
- Configuration exploded to ~60+ interdependent parameters, contact-pivot heuristics (`contact_pivot.py`, 483 lines), and speculative dead-reckoning (`mental_model.py`, 276 lines).
- Complex interactions between sub-phases cause brittle state transitions and sticky edge-case bugs.

### 1.2 Simultaneous `(vx, vy, wz)` Pose Control on Encoderless Mecanum Wheels
- `fleetV2/fleet_core/fleet_core/controller.py` drives all three axes `(vx, vy, wz)` simultaneously using a proportional go-to-pose loop.
- On 4 × 1:120 TT mecanum motors **without encoders**, mixing translation and rotation produces lateral drift, asymmetric wheel slip, and erratic arcs—especially when pushing a 2.5 cm cube inside a 12.5 cm scoop.
- By contrast, `Ferb-Recolector/tools/teleop_web_lib/autopilot.py` deliberately enforced **star motion**: turn in place, drive straight, or strafe purely sideways, never mixing rotation and translation, plus a `min_speed_fraction` floor so TT motors never stall at low duty cycles.

### 1.3 Pre-Zone Lanes Placed Outside the Delivery Notch Y-Range
- The delivery notch spans `y ∈ [0.27, 0.44] m` (`ZONE_MIN_Y_M` to `ZONE_MAX_Y_M`) with center slot `y = 0.355 m`.
- `fleetV2/fleet_ros/config/ferb.yaml` and `phineas.yaml` configured `pre_zone_y_m` outside or on the edge of the notch (`0.25`/`0.31` vs `0.45`/`0.40`), and `fleetV2` pushed toward the lane without correcting cube cross-track error (`FLEET_HANDOFF_delivery_3.md` §2.1). As a result, cubes drifted toward the bottom border (`y = 0.14 m`), forcing the robot against the border where the overhead camera lost its roof marker.

### 1.4 No Cube-Guided Push Steering & Realignment Outside Safe Bounds
- During `PUSH`, steering only by the robot pose allows the cube to slide sideways out of the scoop centerline.
- When `ALIGN_BACKOFF` / `DELIVER` tried to realign behind a drifted cube near `y = 0.10 m`, it ignored the `0.15 m` virtual border margin, drove the robot onto the black border, and lost the overhead roof marker (`STOPPED`, pose lost for 19 s).

### 1.5 Indefinite Obstacle-Guard Freezes
- `fleetV2`'s obstacle guard stopped the robot completely (`0, 0, 0`) whenever a red cube was inside the `STOP` radius—even when the robot was trying to rotate or retreat away from that red cube (`FLEET_HANDOFF_delivery_3.md` §2.2: Ferb frozen for 12 s in `PARKED` 8 cm from a red cube).
- Motion that **increases distance** to the hazard was blocked, and there was no timeout escape fallback.

### 1.6 Sticky Scoop State Flag
- `_deliver_had_cube_in_scoop` remained `True` even after the camera observed the cube slipping sideways out of the scoop, causing false `delivered=True` releases if the cube later became occluded (`FLEET_HANDOFF_delivery_3.md` §2.3).

---

## 2. Side-by-Side Comparison: `Ferb-Recolector` vs `fleetV2`

| Capability | `Ferb-Recolector` (`tools/teleop_web_lib/`) | `fleetV2` (`fleet_core/` + `fleet_ros/`) | Target After Refactor |
|---|---|---|---|
| **Perception source** | Tilted front Pi camera (`picamera2`, HSV blobs) | Overhead `/world/state` + `/world/sensors` (20 Hz) | Overhead `/world/state` + `/world/sensors` (20 Hz) |
| **Zone detection** | Green/red LEGO beacons + teal/lime floor paper + pink strip | Known arena coordinates (`x >= 1.165`, `y ∈ [0.27, 0.44]`) | Known arena coordinates from `constants.py` / overhead |
| **Motion primitive** | **Star motion** (pure turn, pure straight, pure strafe) + hysteresis | Mixed `(vx, vy, wz)` proportional controller | **Star motion** guided by overhead `(x, y, theta)` |
| **Cube search** | Reactive spin + forward roam (`_roam`, `_reveal_pending`) | Direct target selection from global cube list | Global map selection + conflict-free assignment |
| **Delivery choreography** | Square to entry line → center on slot → straight push → straight backup → verify | Multi-stage curved/contact-pivot push | Align to notch `y` → square heading (`theta ≈ 0`) → straight push to free slot → straight backup → verify & release |
| **Line safety** | Stop → opposite escape → turn inward | Stop + `HalGuard` + escape attempts | `HalGuard` (300 ms watchdog + TCRT5000 DO/AO) + clean 3-step escape |
| **Peer avoidance** | `PeerAvoidance` cone slowdown/stop + 3 s deadlock turn | `TrafficCoordinator` + `RobotPlan` | P2P intent via `/<robot>/plan` + navigation-light yield + trajectory replanning |
| **Perry zone protocol** | `ZoneClient` (`/zone/request`, `/zone/release`, `/zone/occupant`) | `ZoneClient` + `select_free_delivery_slot` | Keep `fleetV2`'s `ZoneClient` + slot selector |
| **Web control panel** | MJPEG front camera + line sensor chart + WASD/QE | 2D canvas map (cubes + robots + path) + telemetry + WASD/QE | Enhanced 2D live arena map (colors, peer, path, obstacles, zone status) + telemetry + manual override |

---

## 3. Keep / Drop / Evolve Audit Matrix

### Keep (Reuse Cleanly)

| Source | Component | Why Keep |
|---|---|---|
| `Ferb-Recolector/tools/teleop_web_lib/autopilot.py` | **Star-motion discipline** (`_steer_to` logic: turn/strafe vs straight, `align_exit_fraction` hysteresis, `min_speed_fraction` motor floor) | Proven on the physical TT mecanum chassis without encoders; eliminates diagonal drift and wheel stall |
| `Ferb-Recolector/tools/teleop_web_lib/autopilot.py` | **Line-recovery sequence** (stop → opposite escape → turn inward) | Simple, deterministic, and prevents repeatedly driving back into the border |
| `Ferb-Recolector/tools/teleop_web_lib/autopilot.py` | **Delivery choreography** (square to zone → center on target Y → straight push → straight backup → verify cube stayed inside) | Reliable physical delivery mechanics |
| `fleetV2/fleet_core/fleet_core/hal_motors.py` | Fusion HAT+ / GPIO / Fake motor drivers | Already implements the exact physical pinout and wheel inversions |
| `fleetV2/fleet_core/fleet_core/hal_line.py` | `Tcrt5000LineSensor` (DO + ADC AO mV threshold + confirm reads) | Filters false floor-lift triggers cleanly |
| `fleetV2/fleet_core/fleet_core/hal_guard.py` | `HalGuard` (300 ms watchdog + line stop) | Enforces `AGENTS.md` Principle 3 on the robot |
| `fleetV2/fleet_core/fleet_core/kinematics.py` | Mecanum inverse kinematics + duty scaling | Tested and matches hardware wiring |
| `fleetV2/fleet_core/fleet_core/world_model.py` | Local-clock `/world/state` & `/world/sensors` wrapper | Enforces `AGENTS.md` Principle 4 (local `time.monotonic()`) |
| `fleetV2/fleet_core/fleet_core/zone_client.py` | `ZoneHeartbeat`, `ZoneClient`, `select_free_delivery_slot` | Cleanly implements Perry lease & multi-slot delivery |
| `fleetV2/fleet_ros/` | `conversions.py`, `ros_names.py`, `manual_control.py`, `config/*.yaml` | Thin ROS 2 adapters and calibrated hardware parameters |

### Drop (Remove Completely)

| Source | Component | Why Drop |
|---|---|---|
| `Ferb-Recolector` | `camera.py`, `detection.py`, `vision/zone.py`, `border.py`, `support.py` | Overhead camera replaces onboard vision completely |
| `Ferb-Recolector` | Red/green LEGO landmark tracking & pink entry-strip detection | Landmarks are gone; delivery zone coordinates come from arena geometry / overhead |
| `Ferb-Recolector` | Blind roaming (`_roam`, `_reacquire_step`, `_reveal_pending`) | Overhead sees the full arena continuously; robots navigate to known cube coordinates |
| `fleetV2` | `contact_pivot.py` (483 lines) & `mental_model.py` (276 lines) | Over-complicated blind/contact heuristics; replace with clean short-grace prediction only if needed |
| `fleetV2` | 3,828-line `state_machine.py` & 1,118-line `navigation.py` | Unmaintainable monolith; replace with focused `<= 300`-line modules |
| `fleetV2` | Mixed-axis `(vx, vy, wz)` `PoseController` for open-floor transit | Causes mecanum drift and cube slip; replace with star-motion controller |

### Evolve (Adapt for Global Overhead Map & Coordination)

| Component | Legacy Behavior | Refactored Behavior |
|---|---|---|
| **Cube selection** | Nearest target blob in front camera FOV | Global selection across all overhead cubes: target color, inside safe margin, clear of red cubes (`>= 0.12 m`), and **not claimed by peer** in `/<peer>/plan` |
| **Navigation & obstacles** | Reactive lateral strafe around red cubes seen in front camera | 2D grid/waypoint path planner in arena frame avoiding red cubes (`>= 0.12 m`), arena borders (`0.15 m` margin), and peer robot footprint |
| **Approach & push** | Blind fixed-time `scoop_push_s` | Overhead-guided approach point `A` behind cube `C` aligned to pre-zone `G`, star-motion catch, and cube cross-track-corrected straight push |
| **Zone entry & exit** | Visual squaring to pink/lime tape & blind push timer | Coordinate-aligned squaring (`theta ≈ 0`, `y` inside `[0.29, 0.42] m`), push to `select_free_delivery_slot`, straight backup until `x < 0.95 m`, verify cube in zone, then `/zone/release` |
| **Obstacle guard** | Hard freeze when nearest obstacle is `STOP` | Allow commands that increase clearance to the nearest hazard; add 2 s freeze escape retreat |
