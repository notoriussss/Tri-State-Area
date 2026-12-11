# Experimental offline fleet checkpoint

Date: 2026-12-11. Base: `e959fd9`.

**Backup and review only. Do not merge into demo branches or deploy to robots.**
The simulation work was paused by the owner pending review of the real scoop and
the implementation attributed to Fer2703. That implementation has not yet been
verified or incorporated into this checkpoint's scoop model.

## Included work

- Robot-side Stop/rearm, watchdog and expired-output protections, with offline tests.
- Process-isolated planning and optional current-observation admission contracts.
- Explicit release/reapproach execution, cooperative holding and geometry checks.
- Independent simulation incident, contact, parking and observation models.
- Perry manual zone/arm admission corrections and passive recording readiness checks.

The changes are coupled experiments, not an independently certified safety release.
Current-observation FSM admission remains disabled by default; its default planning
deadline remains 0.5 seconds. The full push-candidate certificate is not wired into
runtime mission selection.

## Verification at publication

On the Windows laptop, Python 3.13, without ROS or robot hardware:

```text
python -m pytest fleet/fleet_core fleet/fleet_ros/test sim/sim_core overhead/overhead_core tools/audit/tests manipulator/perry/tests -o addopts='' -q --import-mode=importlib
1691 passed, 1 skipped in 73.35s
```

This is not a build, Linux/ROS acceptance test, hardware Stop test or scoop calibration.
Ruff checking the 128 changed Python files reports 366 findings; checking their
tracked base versions reports 357. Most findings are in existing Perry code/tests;
36 changed files also require formatting. These are outstanding quality gates, not
a clean CI claim. No lint configuration or hook is disabled for this checkpoint.

## Last frozen mission matrix: V7

Nine predefined scenes, 280 simulated seconds each, ideal 20 Hz observations,
RELEASE_PUSH v4 contact model and explicit two-second mock Perry service. The
executor completes worker work on the next logical tick: this does not establish
real process timing. V7 predates later finite-yaw and optional admission changes;
its results must not be relabeled as a mission test of this publication commit.

| Seed | Two blue / one yellow | One blue / two yellow | Initially four cubes |
|---|---:|---:|---:|
| 1001 | 3/3, parked | 3/3, parked | 0/4, incomplete |
| 1002 | 3/3, parked | 3/3, parked | 4/4, parked |
| 1003 | 3/3, parked | 1/3, incomplete | 0/4, incomplete |

Six of nine complete; zero audited incidents observed. Every successful mission
requires unique delivery exits and geometric parking, not just a planner state.
Large replays, videos, local paths, temporary probes and recordings are not included
in this source checkpoint.

## Blocking limitations and next review

1. Verify Fer2703's panel/code, repository photos and actual scoop geometry/behavior
   before selecting release/reapproach versus retained-cube turning. Existing contact
   hypotheses are not measurements of the real scoop.
2. Position jitter remains a known availability failure: alternating a stationary
   cube's observed x by 0.1 mm can repeatedly invalidate planning. Confidence-only
   jitter was corrected; positional equality was not unsafely relaxed.
3. Some candidate certification runs exceed 500 ms. Separate compute-budget/current
   observation contracts exist, but do not prove safe changed-geometry admission or
   Raspberry performance.
4. Three V7 missions remain incomplete. Later changes need a new frozen matrix.
5. Calibrate physical dimensions, sensing uncertainty, scoop retention, holonomic
   actuation, braking and independent emergency stopping before supervised trials.

Publishing this branch does not resume the paused autonomous simulation work.
