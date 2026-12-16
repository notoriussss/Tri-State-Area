# Robot geometry and capture: phase 1 report

Date: 2026-12-15. Scope: `fleet_v4` (the stack running on both robots). No production code was
changed. Requests for the overhead group are in
[`overhead-geometry-proposal.md`](overhead-geometry-proposal.md).

## 1. Measured geometry

Measured by the team. The 25 cm label on the photos is replaced by the 15 cm body width; with
19 x 15 cm both photo axes give the same scale.

| Measure (cm) | Ferb | Phineas |
|---|---|---|
| Body length x width, without scoop | 19 x 15 | 19 x 15 |
| Body front to blade | 1.5 | 2.0 |
| Wing length ahead of the blade | 2.5 | 5.5 |
| Body front to wing tip | 4.0 | 7.5 |
| Scoop width | about 14 (photo estimate) | 15 |

## 2. Model against reality

The pose published by the overhead camera is the roof-arrow centroid moved 8 cm forward, not the
body center. Distances below are ahead of that pose, in cm, with the 18.5 cm arrow flush with the
rear of the body.

| Distance | `fleet_v4` (both) | Ferb | Phineas |
|---|---|---|---|
| Rear of the body | 14.0 | 14.2 | 14.2 |
| Blade | not modeled | 6.3 | 6.8 |
| Wing tip | 12.0 | 8.8 | 12.3 |
| Center of a seated cube | accepted up to 11.0 | 7.6 | 8.1 |
| Body width | 16.1 | 15.0 | 15.0 |

- **Ferb's scoop is modeled 3.2 cm too long.** Its border guard therefore stops it early near
  the tape, which fits the "does not get close enough" symptom there.
- **Phineas's scoop is modeled correctly** to within 3 mm.
- **The pose offset looks wrong by 1 to 1.5 cm.** The web screenshots show the seated cube about
  9 cm ahead of the pose on both robots, against 7.6 and 8.1 cm expected. An offset of about 6.5 to
  7 cm would explain both. This needs a ruler check.
- **The pose is about 4.7 cm ahead of the body center.** If the robot turns about its body center,
  an in-place turn also moves the published pose (up to 6.6 cm in a 90 degree turn). The planner
  assumes it stays still.
- `PIVOT_CLEARANCE_RADIUS_M` (14.4 cm) only covers the scoop. The rear corners sweep 16.0 cm.

Share of sampled cube positions that have a valid approach (374 samples, no obstacles):

| Footprint | Reachable |
|---|---|
| Current model | 92 % |
| Ferb, measured | 98 % |
| Phineas, measured | 83 % |

Phineas's measured reach is only 2 to 3 mm longer than the model, but that is enough to push the
sampled cubes 3 cm from the border past the current 2.5 cm margin. The figure is therefore
sensitive to the sampling grid. Phase 3 should recover those cubes with the precision margin.

## 3. Causes of the retreats

Each cause except C5 is covered by a regression test in
`fleet_v4/fleet_v4_core/test/test_capture_regressions.py`.

| Id | Cause | Where |
|---|---|---|
| C1 | A cube already in the scoop is abandoned to reach approach pose A. Reproduced with the Phineas screenshot pose. | `state_machine.py`, `_step_go_to_approach` |
| C2 | The overhead radar reports STOP for a red cube within about 20 cm of the pose, even off the path, when it is the nearest hit. After 2 s the guard retreats. | `obstacle_guard.py`, `_hazard_from_radar` |
| C3 | Near a border, an approach is accepted and then the seat step aborts and backs up 12 cm. Facing the border: cubes at 3 to 4 cm with the current model, 4 to 5 cm with Phineas's measured scoop. | `arena_map.py`, `carry_controller.py` |
| C4 | The robot turns with the cube 11.5 cm away while the wing tips sweep 11.3 cm (Ferb) and 14.4 cm (Phineas), so Phineas can hit the cube. | `APPROACH_CONTACT_STANDOFF_M` |
| C5 | The web preview uses a 14 cm standoff and the robot uses 11.5 cm. | `path_planner.py`, `plan_preview_to_best_cube` |
| C6 | A discarded cube stays excluded for a fixed 15 s, even if it moves. | `DEFAULT_EXCLUSION_TTL_S`, `_exclude_target` |

`robot_rear_reach_m` is declared and set in both YAML files, but nothing reads it.

## 4. Discarded cubes (C6)

Measured: 15.0 s until the cube is selected again, the same when it was moved 15 cm. Cubes that are
only tagged as blocked are already re-evaluated on every 20 Hz idle tick, so the delay comes from
the exclusion list. The web panel does not show that a cube is excluded or for how long.

Proposal for phase 3:

1. Store the reason, the cube position and the retry count with each exclusion.
2. Lift it at once when the cube moves more than 4 cm (`PLAN_REPLAN_CUBE_SHIFT_M`), or when the
   red cube or peer that blocked it moves away.
3. Otherwise retry after 3 s, then 6 s, then 12 s, so an impossible cube does not cause a loop.
4. Show "retry in N s" and the reason in the web panel.

## 5. Border cubes: contact and rotate

Idea: touch the cube, then rotate so that the wing drags it away from the border.

A geometric sweep (rotation about the body center, 5 degree steps, body never over the tape) gives
the smallest distance from the cube center to the border:

| Final heading | Wings over the tape | Ferb | Phineas |
|---|---|---|---|
| Parallel to the border | 0 cm | 1.9 cm | 1.7 cm |
| 30 degrees inward | 0 cm | 1.9 cm | 2.8 cm |
| 30 degrees inward | 2 cm | 1.3 cm (touching) | 1.4 cm |

**Verdict: geometrically feasible, worth a prototype.** The cube must rest against the wing on the
border side, not in the middle of the scoop. Entry is about 65 degrees toward the border for Ferb,
and 0 to 30 degrees for Phineas. Phineas is the better candidate because its wings are 5.5 cm long;
a 2.5 cm cube can slip past Ferb's 2.5 cm wings.

Not covered by the sweep: cube slip, wheel slip, pose error (1 to 1.5 cm today, as large as the
available clearance) and the arrow leaving the camera view. So the pose offset must be calibrated
first. The maneuver gets one attempt per cube; if it fails, the cube is excluded.

## 6. Decisions for the next phases

- Red cubes while navigating: 10 cm from the body center. That leaves about 1.2 cm between the
  body side and the cube face.
- Peer and black-line protections keep their current values in every mode.
- The older `fleet`, `fleetV2` and `fleet_v3` stacks stay untouched.

## 7. Still to measure on the robots

1. Pose offset: place each robot at a known position and compare with the web pose.
2. Center of rotation: turn 90 degrees in place and record the pose before and after.
3. Inner width of both scoops and the outer width of Ferb's.
4. Distance from the body front to the line sensor, to know how far the wings may pass the tape.

## Status after phase 3

- **C1, C3, C4, C6:** fixed in `fleet_v4_core` and covered by `test_capture_regressions.py` and
  `test_standoff_approach.py`. Checked in simulation only, not on the robots.
- **C2:** fixed in step 4. Visible red cubes are checked against the robot outline instead of
  the radar.
- **C5:** fixed in step 4. The web preview asks the mission for the same pose the robot takes.
- The node uses the measured shape of its own robot, a 10 cm route clearance to red cubes, and a
  1.5 cm border margin. See "Clearances" in `fleet_v4/README.md`.
- The pivot drag of section 5 is implemented in `border_drag.py`. In simulation it recovers most
  cubes from about 3 cm of the tape; it depends on the pose offset, so calibrate that first.
