# Collector Robots Refactor Plan (`fleet_plan`)

This folder defines the complete refactor plan to rebuild the autonomous collector stack for **Phineas** and **Ferb** by combining:

1. **The proven motion, delivery, and safety mechanics from `Ferb-Recolector`** (star-motion primitives, alignment hysteresis, motor deadband floor, reliable line escape, clean delivery choreography, and Perry zone lease protocol).
2. **Global overhead perception from `overhead` (`Tri-State-Area`)** (`/world/state` and `/world/sensors` at 20 Hz, replacing the onboard tilted camera, LEGO beacons, and reactive blind scanning).
3. **Intelligent, coordinated trajectory planning** using a live arena map (blue, yellow, and red cubes plus peer pose and peer plan) so both robots plan clean paths instead of wandering reactively.

All code resulting from this plan must strictly follow [`AGENTS.md`](../AGENTS.md) and [`docs/contract.md`](../docs/contract.md).

---

## Guiding Principles

- **Contract boundary (`docs/contract.md`):** Overhead sees and publishes world state/sensors; each collector Raspberry Pi 5 decides and drives locally; Perry arbitrates `/zone/request` and `/zone/release`.
- **Pure logic first (`_core` vs `_ros`):** Algorithms live in pure Python (`fleet_core`, tested with `pytest`, no `rclpy` or hardware imports) and stay concise (`<= 300` lines per module, `<= 40` lines per function).
- **Local clock only:** Never compare timestamps across machines; measure message age from local `time.monotonic()` upon reception.
- **Safety on the robot:** Black-line reflex (`Tcrt5000LineSensor` DO + ADC AO) and local `300 ms` HAL command watchdog always override autonomous commands.
- **No beacon/onboard-camera carry-over:** Red and green LEGO landmarks, floor-paper HSV segmentation, pink entry-strip detection, and blind `_roam` scanning are completely removed.

---

## Live Control Panel Ecosystem

The refactored fleet operates within a four-panel web ecosystem on `ROS_DOMAIN_ID=0`:

| Panel | Default URL | Owner / Node | Role |
|---|---|---|---|
| **Phineas Controller** | `http://192.168.1.100:8081/` | `fleet_ros/collector_node` (`phineas`) | Live arena map (blue/yellow/red cubes, own & peer pose, planned path), telemetry, WASD/QE manual teleop, Start/Pause AUTO, emergency STOP |
| **Ferb Controller** | `http://192.168.1.109:8081/` | `fleet_ros/collector_node` (`ferb`) | Same live arena map & controls for Ferb |
| **Overhead Viewer** | `http://192.168.1.107:8082/` | `overhead_ros/viewer_node` | Raw/Rectified/Mask MJPEG stream, FPS, cube & robot counts, calibration trigger, `CLEAR` / `SLOW` / `STOP` obstacle radar readout |
| **Perry Simulator / Zone Panel** | `http://localhost:8083/` | `overhead_ros/perry_sim_node` | Delivery zone arbiter state (`FREE` / `RECEIVING` / `PICKING` / `DROPPING`), current occupant, lease timer, gate status, waiting queue, sorted cube counters |

> **Inspection Note:** Direct live browser inspection via Chrome DevTools was unavailable during planning (`DevToolsActivePort` missing), so panel layouts, endpoints, and telemetry fields were verified directly from the source files (`fleet_ros/web_server.py`, `overhead_core/static/viewer.html`, `overhead_core/static/perry_panel.html`, and `Ferb-Recolector/tools/teleop_web_lib/web_server.py`).

---

## Documents in This Plan

| File | Contents |
|---|---|
| [`01_diagnosis_and_legacy_audit.md`](01_diagnosis_and_legacy_audit.md) | Root-cause analysis of `fleetV2` failures, comparison with `Ferb-Recolector`, and Keep / Drop / Evolve audit matrix |
| [`02_architecture_and_modules.md`](02_architecture_and_modules.md) | Target `fleet_core` and `fleet_ros` modular architecture, state machine, star-motion controller, path planner, and P2P coordination |
| [`03_control_panel_and_ecosystem.md`](03_control_panel_and_ecosystem.md) | Full specification of the `:8081` live arena map & control panel and its integration with `:8082` and `:8083` |
| [`04_implementation_roadmap.md`](04_implementation_roadmap.md) | Phased execution roadmap, unit test plan, CI checks, and real-arena acceptance criteria |
