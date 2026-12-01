# Handoff to the fleet group: robots reach the cube but never deliver it

Written by the overhead group on 2026-12-01 after a live test with the real robots. Everything
below is measured, not guessed. The fleet code (`fleet/`) is yours; overhead did not touch it.

## 1. Result of the live test

Setup: real Ferb (yellow cubes) in AUTO on the real arena, overhead vision from the real camera,
Perry replaced by the overhead simulator (`overhead/wsl/start-live.ps1`, panel on port 8083).
Phineas was powered off during this run.

A 96 s trace (state, pose, plan, Perry events every 0.4 s) shows this cycle, four times:

| Time | State | Pose | What happens |
|---|---|---|---|
| 26.4 s | PUSH | (0.69, 0.48, -1.00) | Arrived at the approach pose with 0.9 cm and 3 deg error. Control and vision are fine. |
| 27.2 s | DELIVER | (0.77, 0.35, -0.95) | Pre-zone reached, Perry granted the zone. Target is the fixed slot (1.205, 0.355) at heading -0.07: **50 deg and 43 cm away**. |
| 27.6 s | RECOVER | (0.83, 0.32, -0.60) | 0.4 s later the cube left the scoop envelope and the robot backs up 12 cm. |

The same sequence repeated at 32.0 s, 35.2 s and 69.6 s. Perry showed four `request_granted` and
`released` pairs and **zero deliveries** (`delivered` stayed 0 for every color).

## 2. Root cause (fleet side)

`state_machine.py`, `_step_deliver`:

- The delivery target is a **fixed slot** `(DEFAULT_DELIVER_SLOT_X_M, DEFAULT_DELIVER_SLOT_Y_M)
  = (1.21, 0.355)` and the heading is `atan2(slot_y - y, slot_x - x)`.
- The robot arrives at the pre-zone line pushing along the lane goal (`pre_zone_y_m` is 0.25 for
  Ferb and 0.45 for Phineas), so its heading is far from the slot heading (about -54 deg for Ferb).
- `controller.step` turns toward the new heading **while carrying the cube**. The cube leaves
  `is_cube_in_scoop` (`scoop_max_lateral_m = 0.08`, ahead in `[0.02, 0.22]`) within a few cycles.
- `_step_deliver` calls `_enter_recover` on the first failed check, so the robot reverses 12 cm,
  loses the cube, and the cycle restarts. This is the "robot goes backwards near the delivery
  area" that was seen on the real arena.

The other reversals are by design (`_step_leave`: back out of the zone; line escape).

## 3. What we ask you to change (suggestions, you decide the design)

1. **Never rotate with the cube.** Make the last push stage end on a straight line to the slot:
   either choose the pre-zone goal so the final push heading equals the heading to the slot, or
   add an alignment stage before DELIVER that realigns **without** a cube in the scoop (back off,
   turn, approach again), or run DELIVER as a straight push (vx only) once heading error is below
   a tolerance and slow-rotate only above it.
2. **Debounce the scoop check in DELIVER.** Do not go to RECOVER on the first failed
   `is_cube_in_scoop`; require it to fail for a short time (for example 0.3 s) or widen the lateral
   limit during the turn.
3. **Reconsider the approach deadband.** `pos_deadband_m = 0.02` and `angle_deadband_rad = 5 deg`
   were reached in this test, but earlier Ferb sat for 40 s with 2.0 cm and 7.4 deg error because
   the angular command is too small to move the motors. A minimum angular speed or a larger
   deadband avoids that stall.
4. **Tests.** Add pure tests in `fleet_core/test` for: arriving at the pre-zone line with a
   heading 50 deg away from the slot and not leaving DELIVER for RECOVER; a straight push into the
   slot; a debounced scoop check.

Constraints: `fleet/AGENTS.md` and the root `AGENTS.md` (English only, constants, 100 columns,
Conventional Commits, `_core` has no `rclpy`). Contract changes need approval from all groups.

## 4. What overhead provides (so you can use it)

- `/world/state`: robot poses (Phineas red triangle, Ferb orange triangle) and cubes with stable ids,
  at 20 Hz, camera age under 0.1 s on the robots' web status. Pose noise on a stationary robot:
  2.5 mm position, 0.19 deg heading.
- `/world/sensors`: events plus, **since the O7 proposal**, `per_robot_obstacles` (8 sectors of free
  distance, level CLEAR / SLOW / STOP, time to collision, nearest obstacle) and `obstacles`. The
  collectors do **not** read these fields yet. Safety radii are now: red cube 0.113 m, robot
  0.152 m, other cubes 0.033 m; STOP below 0.15 m, SLOW below 0.30 m.
- Hold and tracking changes (branch `fix/overhead-track-stability`): a robot that is not seen is
  held 0.8 s with confidence from 1.0 to 0.55, and a cube hidden by a robot keeps its id for 10 s
  with confidence of at least 0.7, so the 0.5 threshold in `world_model.py` keeps accepting them.
- Known overhead limits (not yours): the provisional triangle sits at the rear edge, so near the
  bottom image edge it can leave the view and the robot is lost (`STOPPED`, "no camera"); cube ids
  still change sometimes (seen: 35, 59, 161 for the same cube); heading and centre offsets are
  estimates (`robot_position_offsets_m = (0.08, 0.0)`), pending a calibration with a robot at a
  known position.

## 5. How to reproduce and verify

1. Put the PC on the robots' Wi-Fi (`AP-Prototipos`: Phineas 10.76.16.46, Ferb 10.76.16.45).
2. `overhead\wsl\start-live.ps1` starts the camera viewer (port 8082), the overhead node and the
   Perry simulator (panel `http://localhost:8083`). `-Stop` stops the WSL part.
3. Put one robot in AUTO from its web page (`http://<ip>:8081`), arena clear, a cube ahead of it.
4. Watch the robot state and the Perry panel events. **Done** means the panel shows `released`
   with `delivered=true` and the per-color count increases.

The overhead documentation is in `overhead/AGENTS.md` and `overhead/wsl/README.md`.
