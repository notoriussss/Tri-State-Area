# Robot geometry and capture: phase 4 validation

Follows `robot-geometry-phase-1.md`. Everything below was checked in simulation. Nothing has run on
Ferb or Phineas yet, so the bench and arena steps at the end are still open.

## 1. What the automated tests cover

`fleet_v4/fleet_v4_core/test/test_capture_validation.py` runs each robot with the node's default
configuration and its measured body, blade, and wings (`scoop_sim.py`).

| Check | Acceptance |
|---|---|
| Free cube, five positions | Delivered, no `RECOVER` |
| Cube already in the scoop | `PUSH` from the first tick, no `RECOVER` |
| Red cube beside or in front of the target | Delivered, red cube not moved |
| Cube 4 cm from the top or bottom tape | Delivered, outline inside the tape |
| Same scene on both robots | Same state sequence |
| Web preview | Same target and approach pose as the robot |

`sim/` was left as it is: it runs `fleet_core`, not `fleet_v4`, so a new scoop there would not test
this code.

## 2. Defects found by this validation

- **Contact distance:** the pose check stopped 11.5 cm from the cube, but the cube touches the blade
  at 7.6 cm (Ferb) and 8.1 cm (Phineas). Robots accepted entries they could not finish, and Ferb
  started to strafe with the cube still out of the scoop. Both now use `contact_x_m`.
- **Red cube beside the entry:** a slightly off-center entry stopped against the red cube until
  `seat_timeout`. The robot now moves sideways while the cube still fits between the wings.
- **Border drag:** the border guard could stop Phineas 4 mm before the pivot pose until the timeout.
  That stop now counts as arrived.
- **Backing into a red cube:** `LEAVE` ignored red cubes and could scrape one beside the exit. It now
  slides away once the scoop is out of the notch.

## 3. Simulation results

Random scenes not used for tuning, with camera noise. "Before" is the code just before the measured
geometry was activated.

| Case | Before | Now |
|---|---|---|
| Ferb alone, 900 runs | 568 delivered | 809 delivered |
| Phineas alone, 900 runs | 611 delivered | 803 delivered |
| Retreats per run, both robots | 2.0 | 0.5 |
| Runs that moved a red cube more than 1 cm, of 1800 | 202 | 47 |
| Ferb, cube 3 to 5 cm from the tape | 0 of 107 | 104 of 107 |
| Phineas, cube 3 to 5 cm from the tape | 8 of 107 | 104 of 107 |
| Both robots, 100 matches of four cubes | 163 of 400 delivered | 264 of 400 delivered |
| Both robots, complete matches | 7 of 100 | 20 of 100 |

The single-robot rows use pose offset errors of -12, 0, and +12 mm. The border rows use no offset
error. The outline never crossed the tape in the rows marked "Now"; the smallest gap was 3 mm, in
the runs with an offset error.

## 4. Known limits

- **Both robots near the delivery zone:** while one robot delivers, the other sometimes steps aside
  into the corner beside the notch. There it is closer than `PEER_GUARD_STOP_RADIUS_M` and neither
  can move. Forbidding that corner reduced the long stalls but did not raise deliveries beyond noise
  and broke an existing coordination test, so it is not included. The coordination rules need their
  own review.
- **Cubes under 2.8 cm from the tape** are mostly lost.
- **Pose offset:** results change with the overhead offset, which is not calibrated.
- **Not simulated:** friction, wheel slip, the line sensor, and lighting.

## 5. Bench and arena protocol

Do the steps in order and stop at the first one that fails.

1. **Measure:** rotation center against the published pose, outer width of both scoops (Ferb's
   14 cm is an estimate), and distance from the body front to the line sensor.
2. **Web against ruler:** place each robot by hand with a cube on the blade. The drawn blade and the
   cube must match within 1 cm. If they do not, fix the pose offset before driving.
3. **Wheels off the floor:** start `AUTO`, then check the stop button and the watchdog.
4. **One robot, free cube:** 10 captures per robot. Accept with at least 9 without retreating.
5. **One robot, red cube 11 cm to the side of the target:** 5 runs. Accept with no red cube moved.
6. **One robot, cube 4 cm from the tape:** 5 runs. Accept if no wheel or wing crosses the tape. If a
   wing gets closer than 5 mm, raise `border_stop_m` to 0.020.
7. **Both robots, mixed cubes:** keep a hand on the stop button and note every stall near the zone.

For each `RECOVER`, record the robot, the time, the state before it, and the reason in the log line
`Entering RECOVER (<reason>)`.

## Scoop protection between robots

100 simulated two-robot matches per row, with measured outlines and pose noise of 3 mm. Outlines that
touch in the simulator pass through each other, so the old delivery count includes matches that would
have been crashes.

| Guard | Camera delay | Matches with contact | Delivered (of 400) |
|---|---|---|---|
| 30 cm circle between poses (old) | 0 s | 51 | 315 |
| Outline guard | 0 s | 0 | 297 |
| Outline guard, other matches | 0 s | 0 | 297 |
| Outline guard | 0.15 s | 0 | 315 |
| Outline guard | 0.30 s | 12 | 303 |

- 249 of the 268 old contacts were a front touching the rear of the other robot.
- The 2.5 cm stop gap covers a delay of about 0.15 s. Measure the real camera-to-robot delay before
  trusting it at full speed; `PEER_FOOTPRINT_STOP_GAP_M` must grow if the delay is longer.
- Arena check: drive both robots slowly, scoop toward the rear and then toward the side of the other
  one, and confirm with a ruler that they stop at least 1 cm apart.
