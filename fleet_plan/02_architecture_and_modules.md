# 02 — Target Architecture and Modules

This document defines the modular structure of the refactored `fleet_core` (pure Python, no `rclpy`, `<= 300` lines per module) and `fleet_ros` (thin ROS 2 wrapper).

---

## 1. Package Layout

```text
fleet/
├── fleet_core/
│   ├── fleet_core/
│   │   ├── constants.py        # Physical constants, enums (StrEnum), arena geometry
│   │   ├── types.py            # Frozen dataclasses shared across modules
│   │   ├── math_utils.py       # wrap_angle, clamp, hypot helpers
│   │   ├── kinematics.py       # Mecanum wheel mixing & duty scaling (reused)
│   │   ├── hal_motors.py       # Fusion HAT+ / GPIO / Fake motor HAL (reused)
│   │   ├── hal_line.py         # TCRT5000 DO + ADC AO line sensor HAL (reused)
│   │   ├── hal_guard.py        # 300 ms watchdog + black-line safety stop (reused)
│   │   ├── manual_control.py   # Teleop cmd state & watchdog (reused)
│   │   ├── world_model.py      # Local-clock /world/state & /world/sensors store (reused)
│   │   ├── arena_map.py        # Safe bounds, red-cube clearance, obstacle circles (~180 lines)
│   │   ├── path_planner.py     # Grid/waypoint A* planner around red cubes & peer (~220 lines)
│   │   ├── motion.py           # Star-motion primitives & cube-push tracking (~200 lines)
│   │   ├── mission.py          # Global cube scoring, approach pose A, pre-zone lanes (~200 lines)
│   │   ├── coordination.py     # Peer deconfliction + nav-light traffic + deadlock (~240 lines)
│   │   ├── zone_client.py      # Perry heartbeat, lease client, free slot selector (reused)
│   │   ├── obstacle_guard.py   # Hazard-aware velocity filter + 2 s freeze escape (~160 lines)
│   │   └── state_machine.py    # Clean top-level FSM orchestrating phases (~260 lines)
│   └── test/                   # One test_<module>.py per core module
└── fleet_ros/
    ├── fleet_ros/
    │   ├── ros_names.py        # Topics, services, QoS profiles (reused)
    │   ├── conversions.py      # Core types <-> tsa_interfaces / multirobot_interfaces (reused)
    │   ├── web_server.py       # HTTP dashboard & live arena map (:8081)
    │   └── collector_node.py   # Thin ROS 2 node (< 300 lines)
    ├── config/
    │   ├── phineas.yaml        # Blue collector, upper in-zone lane (y = 0.40 m)
    │   └── ferb.yaml           # Yellow collector, lower in-zone lane (y = 0.31 m)
    └── launch/
        └── collector.launch.py
```

Dependency rule (from `AGENTS.md` §4.5): `fleet_ros -> fleet_core`, never the reverse.

---

## 2. Core Design by Module

### 2.1 `arena_map.py` — Arena Geometry & Constraints
Centralizes all physical dimensions from `docs/arena.md` and `FLEET_HANDOFF_delivery_3.md`:
- **Arena inner floor:** `x ∈ [0.0, 1.165] m`, `y ∈ [0.0, 0.70] m`.
- **Safe transit margin:** `0.15 m` inside the black tape border (`x ∈ [0.15, 1.015]`, `y ∈ [0.15, 0.55]`), except when entering/exiting the delivery notch (`x > 1.015`, `y ∈ [0.29, 0.42]`).
- **Delivery notch (Perry):** `x ∈ [1.165, 1.28] m`, `y ∈ [0.27, 0.44] m`, center slot `(1.21, 0.355) m`.
- **In-zone pre-zone lanes (Fix for `FLEET_HANDOFF_delivery_3.md` §2.1):**
  - **Ferb (yellow):** `pre_zone = (0.85, 0.31)` — inside `[0.27, 0.44]` so the final push is straight.
  - **Phineas (blue):** `pre_zone = (0.85, 0.40)` — inside `[0.27, 0.44]` and separated from Ferb.
- **Red-cube exclusion:** Red cubes are hard obstacles with clearance radius `>= 0.12 m` from robot center (and `0.17 m` during open-floor transit when space permits).
- **Peer footprint:** The other collector is modeled as a dynamic obstacle circle of radius `0.18 m` (plus `0.10 m` buffer during planning).

### 2.2 `motion.py` — Star-Motion Primitives (from `Ferb-Recolector`)
Replaces simultaneous `(vx, vy, wz)` proportional control with discrete **star motion**:
1. **Pure Rotate (`turn`):** When `|heading_err| > align_tol_rad` (with `align_exit_fraction = 0.5` hysteresis so it does not chatter at the boundary), command `(0, 0, wz)` only.
2. **Pure Lateral Strafe (`strafe`):** When within `strafe_align_distance_m = 0.25 m` of an approach or delivery alignment target and lateral error exceeds tolerance, command `(0, vy_body, 0)` only—preventing paddle sweep into nearby red cubes.
3. **Pure Straight Drive (`forward` / `backward`):** Once aligned, command `(vx_body, 0, 0)` with proportional slowdown clamped above `min_linear_mps` (matching `Ferb-Recolector`'s `0.70 * forward_speed` floor so TT motors never stall).
4. **Cube-Guided Push Steering:** Only during active cube pushing (`PUSH_TO_PREZONE` / `DELIVER_PUSH`), compute the cube's cross-track error relative to the line `(cube -> stage_goal)` and apply bounded yaw/strafe trim (`<= push_max_cte_corr_rad`). Abort and replan if the cube drifts `> 0.05 m` off the line.

### 2.3 `path_planner.py` — Intelligent Non-Reactive Trajectory Planning
Instead of blind roaming or greedy straight-line driving:
- Builds a lightweight 2D occupancy grid (`0.025 m` / 2.5 cm resolution over `1.28 × 0.70 m` = `52 × 28` cells, solvable in `< 0.5 ms` per tick in pure Python).
- Marks inflated obstacles:
  - Virtual border walls (`0.15 m` margin, opening only at the delivery notch when holding a cube or clearing the zone).
  - Red cubes (`radius = 0.12 m`, or `0.14 m` preferred with fallback to `0.12 m`).
  - Non-target cubes (`blue`/`yellow` not being pursued) during open transit so the robot does not scatter them.
  - Peer robot pose + peer's active `RobotPlan.path` corridor (soft high cost so robots pick non-overlapping routes).
- Runs A* with 8-connected neighbors and line-of-sight string-pulling to emit a clean `tuple[Point2D, ...]` waypoint path published on `/<robot>/plan` for the peer and the `:8081` web map.
- Also computes `compute_approach_pose(cube_xy, goal_xy, standoff_m)` behind the cube along `cube -> goal`, clamped inside the safe arena margin. If `A` falls outside the safe margin (e.g., cube near a wall), the cube is flagged `UNREACHABLE` instead of driving the robot onto the border.

### 2.4 `mission.py` — Global Target Selection & Deconfliction
Scores all visible cubes of `target_color`:
1. Filter out cubes already inside the delivery zone (`x >= 1.165` and `y ∈ [0.27, 0.44]`).
2. Filter out cubes blocked by a nearby red cube (`dist < 0.09 m` where the scoop would sweep the red cube) or outside safe approach bounds.
3. Filter out cubes currently targeted by the peer (`peer_plan.target_cube_id`) or closer to the peer when both share a fallback.
4. Pick the cube minimizing `path_length(robot -> approach_A) + push_distance(cube -> pre_zone) + clutter_penalty`.
5. Keep hysteresis on the active `target_cube_id` until delivered, lost, or superseded by a strictly better clear cube (`> 0.20 m` improvement) to avoid mid-run oscillation.

### 2.5 `state_machine.py` — Clean, Bounded FSM (`~260` lines)
Replaces the 3,828-line monolith with 7 nominal states + 4 explicit interrupts:

```text
Nominal flow:
IDLE -> GO_TO_APPROACH -> ALIGN_CATCH -> PUSH_TO_PREZONE -> WAIT_ZONE -> DELIVER_PUSH -> LEAVE_ZONE -> IDLE

Interrupts (priority order):
1. STOPPED_NO_CAM   : /world/state stale > 0.5 s OR own pose missing > 0.5 s (logs pose_lost at 3.0 s)
2. LINE_ESCAPE      : TCRT5000 black line triggered -> stop -> opposite escape -> inward turn
3. TRAFFIC_WAIT     : Peer right-of-way / collision alert -> hold or starboard sidestep (with 2-3 s deadlock escape)
4. RECOVER          : Cube slipped laterally out of scoop while visible -> clear sticky flag, back up 0.12 m, re-approach
```

Key fixes over `fleetV2`:
- **No sticky scoop flag:** `has_cube_in_scoop` is re-evaluated from live overhead cube observations every tick. If the cube is visible outside the scoop box, the flag immediately clears and transitions to `RECOVER` or `IDLE`.
- **Clean occlusion handling:** When the scoop roof hides a caught cube near the delivery notch, `DELIVER_PUSH` tracks the last known cube depth up to `x_robot = 1.07 m`, then transitions to `LEAVE_ZONE` (straight reverse `-vx` until `x_robot < 0.92 m`), and verifies delivery via overhead cube position inside `[1.165, 1.28] × [0.27, 0.44]` before sending `/zone/release(delivered=True, color=...)`.
- **No border-crossing in `ALIGN` / `DELIVER`:** Every approach and backoff waypoint is clamped inside the `0.15 m` safe margin.

### 2.6 `coordination.py` — Multi-Robot & Perry Coordination
Combines distributed P2P coordination (`/<robot>/plan`) with Perry's zone arbiter:
- **Target & lane separation:** Ferb uses lower lane `y = 0.31 m`, Phineas uses upper lane `y = 0.40 m`.
- **Navigation-light right-of-way (from `docs/architecture.md`):**
  1. Carrying / delivering (`PUSH_TO_PREZONE`, `DELIVER_PUSH`, `LEAVE_ZONE`) has priority over an empty robot (`GO_TO_APPROACH`, `IDLE`).
  2. Equal priority: robot seeing the peer on its **starboard/right** (red light) yields; **head-on** → both sidestep starboard (`-vy` body) if safe, tie-break `ferb` yields; **overtaking** → rear robot yields or replans around peer.
- **Zone exclusion (`0.55 m`, from `Ferb-Recolector`):** While `/zone/occupant` is held by the peer (or Perry is busy), the non-holding robot keeps `> 0.55 m` away from the delivery notch (`x < 0.72 m` near the notch) and parks at its `WAIT_ZONE` pre-zone point until `zone_granted` becomes `True`.
- **Deadlock escape:** If `TRAFFIC_WAIT` lasts `> 2.5 s`, execute a validated safe reverse/sidestep away from the peer (`peer_avoidance.py` rule) and trigger path replanning.

### 2.7 `obstacle_guard.py` — Non-Freezing Safety Filter
Fixes `FLEET_HANDOFF_delivery_3.md` §2.2:
- Consumes `/world/sensors` (`per_robot_obstacles` + `WorldModel` red cubes).
- At `SLOW`: scales forward/approach speed toward the hazard.
- At `STOP`: zeroes components moving **toward** the nearest hazard bearing, while **allowing** pure rotation (`wz`) or translation whose dot product moves **away** from `nearest_bearing`.
- **2-second freeze breaker:** If the guard keeps velocity at zero for `> 2.0 s`, it commands a slow safe retreat (`0.10 m/s`) opposite to `nearest_bearing` (validated against arena borders) and logs the guard level and obstacle kind.
