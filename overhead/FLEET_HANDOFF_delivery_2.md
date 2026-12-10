# Second handoff to the fleet group: first real delivery test with commit ea65352

Written by the overhead group on 2026-12-01 after running Ferb in AUTO on the real arena with
your commit `ea65352` ("ajustes") deployed on the Pis. Perry was the overhead simulator
(`overhead/wsl/start-live.ps1`, panel on port 8083). Phineas could not be tested (its red triangle
was not detected, see section 5). Everything below is measured. `fleet/` is yours: overhead did
not touch it.

## 1. What now works

- The new DELIVER phases are reached and the push is fast: about 5 s from AUTO to the pre-zone
  line, `request_granted` from Perry, then DELIVER. No sharp rotation with the cube any more.
- The approach reaches its pose with 3 to 4 cm and 1 to 3 deg error (the new minimum speeds fix the
  stall seen before).
- **The cube was physically delivered** (the operator saw it enter the zone).

## 2. The delivery was recorded as a failure (mostly an overhead bug, being fixed)

Trace of Ferb (cube 361), vision data as seen by the robot through `/api/status`:

| Time | State | Robot pose | Cube 361 as the robot saw it |
|---|---|---|---|
| 0.0 s | GO_TO_APPROACH | (0.21, 0.33, 5 deg) | (0.77, 0.23) |
| 5.0 s | DELIVER | (1.13, 0.27, 17 deg) | (1.08, 0.28): **5 cm behind the robot** |
| 5.4 s | RECOVER | (1.18, 0.28, 18 deg) | (1.08, 0.28): not updated |

Perry registered `released ... delivered=False`. Cause: while the cube is pushed it is hidden from
the camera (and the zone side of the image ends at world x = 1.265 m, the zone goes to 1.30 m), and
our tracker kept it frozen at its last position. Overhead is changing the tracker so a hidden cube
that was inside the scoop follows the robot and stays where the robot leaves it
(branch `fix/overhead-carried-cubes`). After that you will see the cube move into the zone with the
same id.

## 3. What we ask fleet to change

1. **Do not rely only on seeing the cube in the zone to count a delivery.** The camera cannot see
   past x = 1.265 and the pushed cube is occluded by the robot. Add a second signal: the robot
   pushed the cube straight (in scoop at the last good observation) and the robot centre reached the
   delivery push end (for example `x >= slot_x - scoop_reach`, about 1.05 m), then LEAVE with
   `delivered=True`. Keep the observed-in-zone rule as the preferred signal.
2. **Stop the straight push at a robot x limit.** In the trace the robot centre reached x = 1.18 and
   later 1.25 m (the arena is 1.165 m wide) with the cube already in the zone, and the line sensor
   fired at (1.25, 0.22). `own_pose.x_m >= ZONE_MAX_X_M` (1.28) is a limit for the cube, not for the
   robot centre: the centre should stop near `slot_x - 0.16` (scoop reach plus half a cube).
3. **Do not go to RECOVER when the cube is hidden and the robot is in the delivery push.** If the
   pursued cube disappears or is behind the scoop for less than a few seconds while the robot is in
   DELIVER, keep pushing to the push end and then LEAVE.
4. **PUSH to RECOVER loop on a cube near the top border** (cube 375 at (0.44, 0.67)): the robot
   reached the approach pose (0.35, 0.52) with 3 to 4 cm error but the cube was **18 cm to its side**
   (lateral), so the scoop check failed and it backed up, twice in a row. The approach pose seems
   computed for another cube position or direction. Please recompute it from the current cube
   position, and require the lateral error to be small before leaving GO_TO_APPROACH.
5. **Cubes at the arena border.** Ferb drove to y = 0 and to x = -0.01 looking for cubes on the border
   (cubes 368 at (0.60, 0.01)). There the camera loses the rear triangle (it leaves the image) and
   the robot stops with "no camera" 24 percent of the time. Skip border cubes whose approach pose
   leaves the safe area, or plan them with a margin of at least 0.15 m from the arena edge.
6. **Read the overhead obstacle data** (`per_robot_obstacles`: 8 sectors, level
   CLEAR/SLOW/STOP, time to collision). Not read yet.

Constraints: `fleet/AGENTS.md` and root `AGENTS.md`. Tests in `fleet_core/test`. Contract changes
need all groups.

## 4. How to reproduce

1. PC on `AP-Prototipos` (Phineas `phineas.local` 10.76.16.46, Ferb `ferb.local` 10.76.16.45).
2. `overhead\wsl\start-live.ps1` (viewer on 8082, Perry simulator panel on 8083).
3. One robot to AUTO from its web (`http://<ip>:8081`, the payload has `own_pose`, `target_pose`,
   `path`, `cubes`), arena clear, one cube ahead.
4. **Done** means the Perry panel shows `released ... delivered=True` and the per-color count rises,
   with no RECOVER after DELIVER.

## 5. Known overhead limits (not yours)

- The provisional triangle sits at the rear edge; near the bottom edge the camera loses it.
- The centre offset used to turn the triangle position into the robot centre is an estimate
  (`robot_position_offsets_m = (0.08, 0.0)`, measured about 0.09 to 0.10 m on the photos).
- Phineas was not detected during this run.
