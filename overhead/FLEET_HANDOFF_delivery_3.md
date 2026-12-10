# Third handoff to the fleet group: first full delivery recorded, second attempt fails at the border

Written by the overhead group on 2026-12-01 after a 150 s recording (camera frames at 8 fps plus
the robot web payload and the Perry simulator events) of Ferb in AUTO with the fleet branch
`fix/fleet-delivery-and-obstacles` (commit `4fde364`) and overhead branch
`fix/overhead-carried-cubes`. Perry was the overhead simulator. Phineas was off. `fleet/` is
yours; overhead did not touch it.

## 1. What worked (keep it, add a regression test)

First cycle, cube 1, from AUTO to Perry in about 12 s:

| Time | State | Robot pose | Note |
|---|---|---|---|
| 62.7 s | GO_TO_APPROACH | (0.18, 0.19) | |
| 70.3 s | PUSH | (0.49, 0.23) | Perry `request_granted` |
| 72.8 s | DELIVER | (0.59, 0.20) | |
| 75.2 s | LEAVE | (1.10, 0.26) | Perry `released ferb delivered=True, color=yellow`, yellow count 1 |

The clip shows the cube inside the zone at the right edge of the image. The push ended with the
robot centre at x = 1.10 m (push end limit is 1.07 m), the occluded-delivery logic and the
overhead dead-reckoned cube worked together.

## 2. What fails and what we ask

### 2.1 Second cycle: the cube is pushed off the lane and the robot ends on the border

Cube 21, robot Ferb. PUSH goal is the pre-zone point of Ferb `(0.85, 0.25)`. Trace:

| Time | State | Robot pose | Cube 21 |
|---|---|---|---|
| 123.2 s | PUSH | (0.36, 0.49) | (0.50, 0.46) |
| 125.7 s | PUSH (Perry `request_granted`) | (0.60, 0.51) | (0.66, 0.41) |
| 128.2 s | DELIVER | (0.64, 0.43) | (0.83, 0.17) |
| 130.6 s | DELIVER | (0.68, 0.10) | (0.85, 0.14) |

The cube ends at y = 0.14, 11 cm below the lane (0.25) and far from the slot (1.21, 0.355). To
realign behind it the robot goes to y = 0.10 next to the bottom edge, its rear triangle leaves the
camera image and **the pose is lost for the last 19 s of the recording** (STOPPED, "no camera").
Perry registered `released ... delivered=False`. Asks:

1. **Choose lanes inside the zone y range.** The delivery zone is y 0.27 to 0.44 and the slot is
   y = 0.355, but Ferb's pre-zone goal is y = 0.25 and Phineas' 0.45. Use a pre-zone y inside the
   zone range (for example Ferb 0.31 and Phineas 0.40) so the last push is straight and the cube is
   never pushed toward the border.
2. **Steer the push by the cube, not only by the robot.** During PUSH the heading is computed from
   the robot pose to the stage goal, so the cube drifts away from the line cube to goal. Correct
   the heading with the cross-track error of the cube to that line, and abort or replan when the
   cube is more than about 5 cm off the line.
3. **Keep the virtual border margin (0.15 m) also in ALIGN_BACKOFF, ALIGN_APPROACH and DELIVER.**
   If the realignment approach pose would leave the safe area, do not go there: accept a larger
   heading error, push along a curve or give the cube up and LEAVE.
4. **After 3 s without pose, report it.** Today the robot sits in STOPPED indefinitely (19 s here).
   Keep it stopped (safe) but expose a `pose_lost` flag/time in the web payload and in
   `RobotStatus` so we can see it, and when the pose comes back resume cleanly.

### 2.2 The obstacle guard can freeze the robot for a long time

At 97.9 to 108 s Ferb stayed in PARKED, 60 cm from its park pose, at (0.72, 0.46) with a red cube
8 cm away at (0.78, 0.42): 12 s without moving. It matches `apply_obstacle_guard` returning zero
velocity at level STOP with nearest kind RED_CUBE (we did not record the level, so this is a
hypothesis). Asks: allow motion that increases the distance to the hazard (the guard only checks
the command direction against the nearest bearing, a rotation or a diagonal retreat should pass),
and add a timeout: if the guard keeps the robot at zero for more than about 2 s, allow a slow
retreat opposite to `nearest_bearing`. Please log the level and kind when the guard acts.

### 2.3 `_deliver_had_cube_in_scoop` stays true after a visible slip

If the cube is visible and sideways out of the scoop the existing code goes to RECOVER (good),
but when the cube disappears from view for any other reason after a slip the sticky flag still
counts the delivery at the push end. Clear the flag when `is_cube_in_scoop` fails with the cube
visible.

## 3. Overhead side (for information, already handled or in progress)

- Branch `fix/overhead-carried-cubes` (pushed): a cube hidden inside the scoop follows the robot and
  stays where the robot leaves it. This is why the cube appeared in the zone with its id.
- Branch `fix/overhead-async-frames` (in progress): the overhead node read frames with a blocking
  HTTP call; four times in 150 s that produced 0.5 to 3 s of "no camera" even though our detector
  found the robot in every image. Being fixed on our side, not in fleet.
- Not fixed by overhead: the provisional triangle is at the rear edge, so near the bottom edge the
  camera loses it. Moving the triangle to the middle of the roof would remove part of 2.1.

## 4. How to reproduce

1. PC on `AP-Prototipos` (Ferb `ferb.local` 10.76.16.45, Phineas `phineas.local` 10.76.16.46).
2. `overhead\wsl\start-live.ps1` (viewer on 8082, Perry panel on 8083).
3. One robot in AUTO from `http://<ip>:8081`, arena clear, two or three yellow cubes (for Ferb)
   in the left half. Watch the Perry panel for `released ... delivered=True` and the web payload
   (`own_pose`, `target_pose`, `path`, `cubes`).
4. **Done** for this handoff: three cubes delivered in a row with `delivered=True`, no robot in
   STOPPED "no camera" for more than 3 s, and no freeze with a nearest hazard farther than 0.15 m.
