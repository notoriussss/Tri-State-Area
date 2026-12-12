# 04 — Implementation Roadmap and Validation

This roadmap executes the refactor incrementally so every layer is verified in isolation (`pytest`) and on hardware before moving to full two-robot autonomy.

---

## Phase 0 — Branching and Clean Workspace Scaffolding

- Create a feature branch from `develop`: `refactor/fleet-clean-architecture` (per `AGENTS.md` §5.2; never commit directly to `main` or `develop`).
- Keep `fleetV2` untouched as a reference until the new `fleet/` packages pass all tests and arena trials, or replace `fleet/` cleanly in place on the feature branch.
- Verify git hooks (`git config core.hooksPath .githooks`) and local tooling (`ruff`, `pytest`).

**Exit criteria:** Clean package skeleton (`fleet_core`, `fleet_ros`), `constants.py`, and `types.py` pass `ruff check` and `ruff format --check`.

---

## Phase 1 — HAL, Star-Motion Primitives, and Manual Teleop (`:8081`)

- Reuse `hal_motors.py`, `hal_line.py`, `hal_guard.py`, `kinematics.py`, and `manual_control.py`.
- Implement `motion.py` with **star-motion** primitives (`pure_turn`, `pure_strafe`, `pure_straight`), alignment hysteresis (`align_exit_fraction`), and minimum speed floor (`min_linear_mps`).
- Implement `obstacle_guard.py` with bearing-aware hazard filtering (allows turning/retreating away from red cubes) and the `2.0 s` freeze-breaker retreat.
- Unit tests:
  - `test_motion.py`: verifies no mixed `(vx, vy, wz)` during approach, hysteresis stability, and motor deadband floor.
  - `test_obstacle_guard.py`: verifies `STOP` blocks approach into red cube, allows retreat/rotation away, and triggers `2.0 s` slow retreat.

**Hardware sanity check:** Manual WASD/QE teleop from `http://<robot_ip>:8081/` drives smoothly, TCRT5000 line sensor triggers `stopped_line`, and 300 ms watchdog brakes motors when commands stop.

---

## Phase 2 — Arena Map, A* Path Planner, and Live `:8081` Map UI

- Implement `arena_map.py` (arena bounds, `0.15 m` safe margin, red-cube `0.12 m` exclusion circles, Ferb `y=0.31` / Phineas `y=0.40` pre-zone lanes).
- Implement `path_planner.py` (`52 × 28` grid A* + string-pulling waypoint smoother) avoiding red cubes, non-target cubes, border margin, and peer footprint/corridor.
- Upgrade `fleet_ros/web_server.py` so `:8081` renders:
  - Blue, yellow, and red cubes with IDs and exclusion rings,
  - Own robot & peer robot poses + headings,
  - Own planned trajectory + peer planned trajectory,
  - Delivery notch, green line, lane targets, and Perry zone status.
- Unit tests:
  - `test_arena_map.py` & `test_path_planner.py`: verifies paths detour around red cubes (`>= 0.12 m`), stay inside the `0.15 m` margin, and stay clear of the peer robot.

**Integration check:** Start `overhead_node` (`:8082`), `perry_sim_node` (`:8083`), and both `collector_node`s (`:8081`) in `MANUAL`; confirm all cubes, both robots, and planned preview paths render accurately on `:8081`.

---

## Phase 3 — Single-Robot Intelligent Pick & Deliver FSM

- Implement `mission.py` (global cube scoring, approach pose `A` inside safe margin, cube reachability classification).
- Implement `state_machine.py` (`IDLE -> GO_TO_APPROACH -> ALIGN_CATCH -> PUSH_TO_PREZONE -> WAIT_ZONE -> DELIVER_PUSH -> LEAVE_ZONE`, plus `LINE_ESCAPE`, `STOPPED_NO_CAM`, `RECOVER`).
- Wire `zone_client.py` (`/zone/request`, `/zone/release`, `/zone/occupant`, `/perry/state`) and cube-guided cross-track push steering + occlusion-safe delivery verification (no sticky scoop flag).
- Unit tests:
  - `test_mission.py`: target scoring, unreachable near-border cube rejection, target hysteresis.
  - `test_state_machine.py`: full pick-push-deliver-leave cycle, slipped-cube recovery, line escape, >3 s `pose_lost` reporting, and clean resume when camera returns.

**Single-robot arena test:** Run Ferb alone with 3 yellow cubes and 2 red obstacle cubes. Confirm 3/3 consecutive `delivered=True` on Perry (`:8083`). Repeat with Phineas and 3 blue cubes.

---

## Phase 4 — Two-Robot P2P Coordination & Traffic Rules

- Implement `coordination.py`:
  - Target deconfliction via `/phineas/plan` and `/ferb/plan` (`target_cube_id`).
  - Navigation-light right-of-way (carrying > empty; red/port yields to green/starboard; head-on starboard sidestep validated against red cubes and borders; `ferb` yields on ties).
  - `0.55 m` zone exclusion when peer holds `/zone/occupant`, plus `2.5 s` deadlock escape + path replanning.
- Unit tests:
  - `test_coordination.py`: verifies two robots never claim the same target cube, head-on encounter triggers safe starboard sidestep or `TRAFFIC_WAIT`, carrying robot gets priority, and deadlock resolves cleanly.

**Two-robot arena test:** Run Phineas and Ferb simultaneously with mixed blue, yellow, and red cubes and Perry active (`:8083`).

---

## Phase 5 — Quality Gates & Final Acceptance

### Automated CI Verification (run before every commit/PR)
```bash
ruff format --check .
ruff check .
python -m pytest fleet/fleet_core
```

### Real-Arena Acceptance Criteria (from `FLEET_HANDOFF_delivery_3.md` + User Requirements)
1. **Delivery reliability:** At least **3 consecutive deliveries** per robot with `delivered=True` registered in Perry (`:8083`).
2. **No blind/border loss:** Zero `STOPPED` pose-loss events lasting `> 3.0 s` during normal operation; `pose_lost` flag reports cleanly if camera is occluded and resumes when pose returns.
3. **No obstacle-guard freezes:** Zero multi-second freezes near red cubes; robots route around red cubes (`>= 0.12 m`) or execute a safe retreat within `2.0 s`.
4. **Coordinated multi-robot flow:** Both Phineas and Ferb appear on each other's `:8081` map with their live trajectories, coordinate targets without colliding, and respect Perry's zone turn (`:8083`) without deadlocking.
5. **Code hygiene:** Every `fleet_core` module `<= 300` lines, every function `<= 40` lines, zero magic numbers/strings, English-only identifiers/docstrings/comments, and full compliance with `AGENTS.md`.
