# Fleet coordination and scoop comparison implementation plan

**Goal:** Improve actual fleet logic through reproducible multi-cube, dual-robot trials and
compare contact assumptions without claiming unmeasured hardware behavior.

**Architecture:** Keep perception snapshots shared and each robot's planner/controller local.
Keep physical safety guards independent of mission progress and experiment selection. Extend
the existing pure Python simulator with explicit contact hypotheses and independent incident
monitoring. Experimental selection must never arm a robot or clear a stop latch.

**Stack:** Existing Python, pytest, ROS adapters and self-contained HTML; no new dependencies.

## Constraints

- No hardware/network actions, builds, installs, deployment, commits or push.
- Preserve all preceding uncommitted fixes and existing baseline evidence.
- English code/docs; deterministic seeds; RED regression before behavior changes.
- No relaxed collision thresholds, invented scoop measurements, suppressed failing quotas,
  or silent replacement of hard scenes with easy ones.
- Keep large batches compact: retain summaries for every run and full traces for selected
  successes, worst failures and regressions. Respect the laptop's limited free disk space.

## Tasks

- [ ] Diagnose and correct joint liveness using the actual FSM/traffic/lease implementation;
  verify both robots can complete a physically-clear scene before scaling cube counts.
- [ ] Enforce own-color mission selection and independently monitor displacement/contact of
  red and non-target cubes. Avoid pretending target selection alone prevents incidental pushing.
- [ ] Model at least push/release and retained-front-contact hypotheses explicitly, including
  rotation-only contact, release, wrong-color contact and swept carried-cube collisions.
- [ ] Compare staged release/reapproach against retained-contact turning where the modeled
  footprint and sweep permit it. Treat retention as experimental until measured in the lab.
- [ ] Run matched scenario/seed batches with both collectors, multiple cube counts, crossing
  routes, delivery contention, hard/blocked layouts and observation-rate variation. Separate
  planning infeasibility, controller stall, coordination deadlock and safety interventions.
- [ ] Add safe selectable experimental profiles or an equivalent safer lab workflow. Profile
  changes are allowed only while stopped/manual, preserve stop generation and never start motion.
- [ ] Build an HTML comparison with explicit success/failure labels, current planned route,
  actual motion, cube identities/colors and contact model. Preserve the original hard layouts.
- [ ] Independently rerun aggregate tests, inspect failures, record source hashes and document
  remaining hardware assumptions and a bounded lab validation protocol.

## Acceptance priorities

Safety and own-color correctness precede completed deliveries; completed deliveries precede
time/path optimization. A motionless run is not mission success. A retained-cube model is an
assumption, not evidence that the real scoop can hold the cube during rotation. Simulated
success must check observed cube placement, physical chassis exit and lease ownership.
