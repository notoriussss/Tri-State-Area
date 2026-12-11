# Passive run audit tools

This dependency-free Python client records camera MJPEG, sampled HTTP telemetry and
all events received by a passive ROS journal during the capture interval. It never
sends robot commands, switches modes or rearms a Stop latch. Stopping the recorder
**does not stop any robot**.

## Scope and readiness

- Camera video is the actual MJPEG feed, with frame byte offsets and laptop receipt times.
- Panel data is sampled HTTP JSON, **not video of the panels**. Runtime `control_token`
  fields are removed before persistence.
- ROS plans are journaled individually, even when consecutive paths are identical.
  Epoch changes, bounded-journal overruns, exposed DDS sequence gaps and transport/write
  failures invalidate the completeness claim.
- `complete=true` means the received journal interval drained through its stop barrier.
  It does not prove loss-free DDS delivery, capture before subscription discovery,
  physical braking or motor execution.
- Actual panel-screen video remains local experimental work and is **not included**.
  The user explicitly declined adding its browser dependency for this upload.
  All-panel video coverage therefore remains pending.
- The physical Perry panel host is not confirmed. Its repository implementation uses
  port 8000; an example address or a simulator must not be substituted as physical evidence.
- Ferb and Phineas connectivity was intermittent/unavailable during packaging. This package
  is verified offline, not a claim of a working deployment or readiness for a physical run.

## Configuration

Copy `config.example.json` to a local ignored filename `config.local.json`. Replace
`FERB_HOST` and `PHINEAS_HOST` with independently verified panel hosts. Remove an unavailable
optional source rather than silently treating it as captured. Keep every source you require
in `required_sources`; a missing/stale required source keeps `ready=false`.
Output paths resolve relative to the config file, not a particular user's home directory.
No host scanning or automatic network discovery is performed.

The local camera URLs in the example match the existing overhead viewer API. Check the
actual physical camera before a run. The recorder does not start the camera or any ROS node.

## Passive ROS bridge

On a ROS 2 Lyrical machine with the existing workspace environment sourced, run from the
repository root:

```shell
python -m tools.audit.ros_audit_bridge
```

This listens on loopback port 19093 and subscribes to `/world/state`, both collector plan
topics and both status topics. It adds no motion publishers, control clients or control
services. ROS and the existing message packages are needed only on this bridge machine;
the laptop client uses the Python standard library.

If the bridge is on a robot, explicitly establish a loopback SSH forward from the laptop:

```shell
ssh -N -L 127.0.0.1:19093:127.0.0.1:19093 USER@VERIFIED_HOST
```

Do not store passwords or private keys in this repository. Do not start duplicate bridges
or replace existing tunnels without checking their owners. No build is needed by these tools.

## Record and replay

From the repository root, with robots remaining under their existing independent safety
controls:

```shell
python -m tools.audit.recorder tools/audit/config.local.json
```

The recorder checks recent world receipts and disk space before opening a capture.
Normally it also requires a recent selected-robot plan. A missing/stale plan is accepted
only after a fresh GET to the configured source named exactly `ferb` or `phineas` confirms
that robot's `stop_latched=true` and `auto_enabled=false`. This check is repeated while
plans are absent; failure or rearming without a fresh plan makes readiness false.
The manifest and health label this state `stopped_without_fresh_plan`; it is not proof
of physical braking or a complete plan stream. No control request is sent. It writes health to the terminal. Start recording **before** an independently
authorized run and check coverage; `ready` describes capture inputs, not motor safety.
Ctrl+C or the configured duration closes the camera files and drains the ROS stop barrier.
The maximum capture duration is 420 seconds; each camera is limited to 550 MB.

Each closed folder contains:

- `manifest.json`: explicit sources and coverage limitations;
- `SOURCE.mjpg` and `SOURCE-frames.jsonl`: camera JPEG frames, offsets and receipt times;
- `SOURCE.jsonl`: sampled panel/detector data;
- `ROS.jsonl` and `ros-summary.json`: event journal and integrity accounting;
- `comparison.json` and `replay.html`: saved plan-versus-observation comparison;
- `capture-summary.json`: final per-source health and counts.

Open the saved `replay.html` locally. Recreate it without network access with:

```shell
python -m tools.audit.compare_capture PATH_TO_CLOSED_CAPTURE --robot ferb
```

The overlay chooses the plan received before each observation, breaks trails at gaps,
and does not invent plans in MANUAL. Cross-track distance is not mission success or route
optimality. Exclude manual repositioning and localization failures before interpreting
tracking quality. Bridge receipt times are mapped to laptop time with round-trip uncertainty;
they are not synchronized camera exposure or controller-consumption timestamps.

## Verification

```shell
python -m pytest tools/audit/tests
python -m ruff check tools/audit
python -m ruff format --check tools/audit
```

Tests use fixed timestamps, in-memory transport and temporary files. They do not open cameras,
network sockets, robot panels or motors. No browser dependency, screen video, captured run,
credentials, logs or local configuration is included in this package.
