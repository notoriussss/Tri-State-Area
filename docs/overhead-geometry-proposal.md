# Proposal for the overhead group: robot geometry and red-cube radar

Date: 2026-12-15. From: fleet. Status: **for evaluation, nothing has been changed in `overhead/`**.
Background: [`robot-geometry-phase-1.md`](robot-geometry-phase-1.md).

All names below are in `overhead/overhead_core/overhead_core/constants.py` unless stated otherwise.

## Measured robots

| Measure (cm) | Ferb | Phineas |
|---|---|---|
| Body length x width, without scoop | 19 x 15 | 19 x 15 |
| Body front to blade | 1.5 | 2.0 |
| Body front to wing tip | 4.0 | 7.5 |

## Requests, by priority

### 1. Calibrate `DEFAULT_ROBOT_POSITION_OFFSETS_M`

It is 8 cm forward for both robots, estimated from photos. With the measured bodies, a cube resting
on the blade should appear 7.6 cm (Ferb) and 8.1 cm (Phineas) ahead of the pose. The web
screenshots show about 9 cm on both, so the offset may be about 6.5 to 7 cm.

Please check it with each robot at a known position. Also decide which point the pose represents.
Fleet would prefer the **center of rotation**, because then an in-place turn does not move the pose.
If that is the body center, the offset is about 3.3 cm.

**Do not deploy a new offset alone.** Every fleet distance is measured from this point, so both
groups must change on the same day.

### 2. Make the robot reach per robot

| Constant | Today | Measured, with the 8 cm offset |
|---|---|---|
| `ROBOT_HALF_WIDTH_M` | 0.0805 | 0.075 |
| `ROBOT_SCOOP_REACH_M` | 0.145 for both | Ferb 0.088, Phineas 0.123 |
| `ROBOT_REAR_REACH_M` | 0.149 (includes 0.0075 of pose margin) | 0.142 plus the margin |
| `ROBOT_SCOOP_POCKETS_M` Ferb (blade, tip) | 0.123, 0.15 | 0.063, 0.088 |
| `ROBOT_SCOOP_POCKETS_M` Phineas (blade, tip) | 0.10, 0.156 | 0.068, 0.123 |

If the offset changes by `d`, subtract `d` from the rear reach and add `d` to the blade and tip when
the offset gets smaller by `d`. The comment above `ROBOT_SCOOP_POCKETS_M` points to
`fleet_ros/config`; the robots now run `fleet_v4`, which has no such parameters yet.

### 3. Review the STOP level for red cubes

`COLLISION_STOP_DIST_M` (0.15) is measured from the robot pose to the red safety circle
(`RED_CUBE_SAFETY_M`, 0.0505). A red cube about 20 cm from the pose, anywhere in the 60 degree
cone, therefore gives STOP even if the robot would pass beside it. The robot waits 2 s and backs up.

Options:

- **A (preferred):** rate a red cube by whether the footprint would touch it along the current
  velocity, and keep the plain distance only for robots and the zone.
- **B:** keep the rule and document that fleet may ignore radar STOP for red cubes during pickup,
  because fleet checks them from their positions.

Fleet plans to do B on its side during pickup and delivery only. Robot and zone warnings will still
be obeyed.

### 4. Documentation

`overhead/AGENTS.md` task O9 still says `RED_CUBE_SAFETY_M = 0.113`; the code uses 0.0505.

## Questions

1. Can you calibrate the offset, and when?
2. Do you agree to publish the center of rotation as the pose?
3. Option A or B for red cubes?
4. How far can the roof arrow pass the border before the pose is lost? Fleet needs this to pick up
   cubes next to the tape.
