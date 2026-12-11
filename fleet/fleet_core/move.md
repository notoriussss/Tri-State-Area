# Collector motion sequence

Each robot collects only the cubes of its assigned color (`blue` for Phineas, `yellow` for Ferb).
Cubes of the other color are avoided in transit so they are not displaced, and red cubes are
obstacles (`0.12 m` transit radius, `0.17 m` strict radius).

## Safety bounds & camera guard

- **Global safety (`STOPPED_LINE` / `STOPPED_WATCHDOG`):** in any state the robot stops on a
  black-line sensor trip or stale command/camera heartbeat and escapes inward (`vx <= 0`).
- **Virtual border & chassis sweep:** commands that would sweep the chassis outside the
  `1.165 m x 0.70 m` arena (`0.11 m` virtual border margin) or into any red/non-target cube are
  rejected by `CollectorStateMachine.step()`.
- **Motion-direction red guard:** `is_red_motion_safe` (`footprint.py`) validates forward,
  reverse (`vx < 0`), lateral (`vy`), and rotational commands against red cubes.
- **Rear-arrow camera-view guard (`camera_view.py`):** predicts `0.08 m` lookahead steps on
  reverse motions (`RECOVER`, line escape) against `[0.0, 1.265] x [0.0, 0.70]` m with `0.02 m`
  margin on rear centre and both corners; switches to an inward strafe or stops if a corner
  would exit the image. Default park poses sit at `x = 0.25 m`.

## P2P traffic rule (`traffic.py` & `state_machine.py`)

- Activates only when the peer is within `0.34 m` (`PEER_COLLISION_ALERT_M`) or on a projected
  conflict within `0.50 s`, and only if its plan is fresher than `0.50 s` (static/MANUAL peers
  are treated as obstacles to plan around).
- **Priority:** `PUSH`, `DELIVER`, and `LEAVE` hold priority over an empty robot.
- **Equal priority:** head-on -> both sidestep starboard (Ferb yields on tie); overtaking -> rear
  robot yields; crossing -> peer from the right yields.
- **Deadlock & caps:** `3.0 s` deadlock triggers a `0.15 m` reverse (`DEADLOCK_REVERSE`); non-
  critical `WAIT` is capped at `4.0 s` (`TRAFFIC_WAIT_CAP_S`), after which the robot restores its
  state, invalidates the route to replan around the peer, and enters a `2.0 s` wait cool-down
  (`TRAFFIC_WAIT_COOLDOWN_S`).

## Zone coordination (Direct D8 / O20 pending)

Zone requests (`/zone/request`, `/zone/release`, `/zone/occupant`) go **directly to Perry** per
contract decision D8 (relaying via overhead camera O20 remains pending team approval).

1. **Align before requesting (`REQUEST_ZONE`):** if heading error exceeds `deliver_realign_rad`
   (`20 deg`), the robot keeps `want_zone = False`, backs off straight if the cube is in the
   scoop (preserving `cube_guard.py`'s zero-`wz` target-contact invariant), and re-approaches.
2. **Throttled requests:** `ZoneClient.should_request` limits retries while not holding to at most
   once per `1.0 s` (`ZONE_REQUEST_MIN_PERIOD_S`).
3. **Wait clear:** if the peer holds or is leaving the zone, the waiting robot clears to its own
   `park_pose`.
4. **Deliver & release:** `DELIVER` runs `ALIGN_BACKOFF` / `ALIGN_APPROACH` / `STRAIGHT_PUSH` (or
   `CenteredDelivery`), and any abort (`RECOVER` / `IDLE`) immediately releases the held zone.
5. **Leave & yield:** `LEAVE` backs out past `x <= 0.90 m`, releases the zone, and if a fresh
   peer plan in `REQUEST_ZONE` / `DELIVER` is within `0.34 m`, ignores `WAIT` and keeps driving
   to its `park_pose`.

## State flow

```mermaid
flowchart TD
    S["Global guard: black line or watchdog -> STOPPED + inward escape"]
    A["IDLE: select own-color cube outside zone"] -->|"none available"| P["PARKED: at x = 0.25 m, arrow in view"]
    P --> A
    A --> B["GO_TO_APPROACH: transit around red, other color, peer, borders"]
    B -->|"peer conflict"| W["WAIT (max 4 s, 2 s cool-down, or 3 s deadlock reverse)"]
    W --> B
    B -->|"no path / timeout"| X["EXCLUDE cube (recheck later)"]
    X --> A
    B --> G["PUSH: straight or multi-stage push (multi_push.py)"]
    G -->|"cube lost"| R["RECOVER: reverse 0.12 m with camera guard"]
    R --> B
    G -->|"at pre-zone x >= 0.85 m"| Q["REQUEST_ZONE: align first (want_zone=False if > 20 deg)"]
    Q -->|"aligned -> request <= 1/s; busy -> park"| Q
    Q -->|"granted"| H["DELIVER: ALIGN_BACKOFF / ALIGN_APPROACH / STRAIGHT_PUSH"]
    H -->|"abort (scoop loss)"| R
    H -->|"done or missing cube"| L["LEAVE: clear x <= 0.90 m, release zone, yield to park_pose"]
    L --> A
```

## Zone handoff between the two robots

```mermaid
sequenceDiagram
    participant Ph as Phineas
    participant Pe as Perry (Direct D8)
    participant Fe as Ferb
    Ph->>Pe: RequestZone (aligned, <= 1 Hz)
    Pe-->>Ph: granted
    Fe->>Pe: RequestZone (aligned, <= 1 Hz)
    Pe-->>Fe: denied (holder = phineas)
    Note over Fe: REQUEST_ZONE clears staging to park_pose
    Ph->>Pe: DELIVER -> LEAVE -> ReleaseZone(delivered=true)
    Note over Ph: LEAVE ignores WAIT and drives to park_pose if Ferb is within 0.34 m
    Pe-->>Fe: /zone/occupant free
    Fe->>Pe: RequestZone
    Pe-->>Fe: granted
```
