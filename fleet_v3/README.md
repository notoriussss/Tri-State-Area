# `fleet_v3` — Autonomous Collector Stack (Phineas & Ferb)

Clean-room autonomous collector stack for **Phineas** (blue) and **Ferb** (yellow) in the
Tri-State-Area robotics project, built per [`../fleet_plan/`](../fleet_plan/README.md).
Legacy `fleet/` and `fleetV2/` are untouched.

## Architecture

- **`fleet_v3_core/`** — Pure Python algorithms (`rclpy`-free, hardware-free, unit-tested):
  - `motion.py`: Single-axis star-motion primitives (`TURN`, `STRAFE`, `STRAIGHT`),
    alignment hysteresis, motor deadband floor, and cube-guided cross-track push steering.
  - `arena_map.py` & `path_planner.py`: `0.15 m` safe border margin, `0.12 m` red-cube
    clearance, in-notch pre-zone lanes (`y=0.31 m` Ferb, `y=0.40 m` Phineas), and
    `52 x 28` grid A* with string-pulling smoothing and peer-corridor avoidance.
  - `mission.py` & `state_machine.py`: Global cube scoring with `0.20 m` target hysteresis,
    `IDLE -> GO_TO_APPROACH -> PUSH -> REQUEST_ZONE -> DELIVER -> LEAVE` FSM, 3-step
    `LINE_ESCAPE`, `RECOVER`, and occlusion-safe delivery verification.
  - `coordination.py`: Decentralized P2P right-of-way (carrying > empty, navigation-light
    red/green rules, validated head-on starboard sidestep, `0.55 m` zone exclusion, `2.5 s`
    deadlock reverse).
  - `obstacle_guard.py`: Bearing-aware red-cube hazard filter with `2.0 s` freeze-breaker
    retreat.
  - `hal_motors.py`, `hal_line.py`, `hal_guard.py`, `kinematics.py`, `manual_control.py`:
    Fusion HAT+ (I2C) / Cokoino GPIO driver, TCRT5000 black-line safety stop, `300 ms`
    watchdog, and `:8081` manual teleop controller.
- **`fleet_v3_ros/`** — Thin ROS 2 Lyrical adapters:
  - `collector_node.py`: Wires `/world/state`, `/world/sensors`, `/zone/*`, `/perry/state`,
    `/<robot>/plan`, `/<robot>/status`, and `/<robot>/pose_lost` at 20 Hz.
  - `web_server.py` & `web_payload.py`: Onboard `:8081` dashboard with live 2D arena map
    (blue/yellow/red cubes, 12 cm red rings, both robots, own & peer A* trajectories,
    approach crosshair, Perry zone status, P2P traffic status, and WASD/QE manual teleop).

## 4-Panel Project Ecosystem

| Panel | URL | Role |
|---|---|---|
| Phineas onboard UI | `http://192.168.1.100:8081/` | Phineas (blue) live map, telemetry, MANUAL/AUTO, teleop |
| Ferb onboard UI | `http://192.168.1.109:8081/` | Ferb (yellow) live map, telemetry, MANUAL/AUTO, teleop |
| Overhead viewer | `http://192.168.1.107:8082/` | Overhead camera homography, cube & robot detections |
| Perry arbiter panel | `http://localhost:8083/` | Delivery zone lease, Perry arm state, delivery counter |

## Build & Test

```bash
# Run unit & 2-robot closed-loop integration tests (no ROS or hardware required)
python -m pytest fleet_v3/fleet_v3_core -v

# Lint and format check (Ubuntu / CI with Ruff)
ruff format --check fleet_v3
ruff check fleet_v3

# Build ROS 2 packages on Raspberry Pi 5 (Ubuntu 26.04, ROS 2 Lyrical)
colcon build --base-paths interfaces fleet_v3
source install/setup.bash
```

## Launching on Raspberry Pi 5

```bash
# On Ferb (192.168.1.109)
ROS_DOMAIN_ID=0 ros2 launch fleet_v3_ros collector.launch.py robot:=ferb

# On Phineas (192.168.1.100)
ROS_DOMAIN_ID=0 ros2 launch fleet_v3_ros collector.launch.py robot:=phineas
```

Both robots boot in `MANUAL` (`auto_enabled: false`) for safety. Verify the overhead map
and manual teleop on `:8081`, then switch to `AUTO` from the dashboard.

## ROS Parameters (`config/ferb.yaml`, `config/phineas.yaml`)

| Parameter | Default | Description |
|---|---|---|
| `robot_name`, `peer_name` | `ferb` / `phineas` | Own and peer robot names |
| `target_color` | `yellow` / `blue` | Assigned cube color |
| `pre_zone_x_m`, `pre_zone_y_m` | `0.85`, `0.31` / `0.40` | Pre-zone staging lane inside delivery notch |
| `park_x_m`, `park_y_m` | `0.26`, `0.18` / `0.52` | Idle park pose when no target cube remains |
| `red_transit_radius_m` | `0.12` | Red-cube clearance radius in meters |
| `control_rate_hz`, `plan_rate_hz`, `status_rate_hz` | `20.0`, `5.0`, `5.0` | Control, plan broadcast, and status rates |
| `watchdog_timeout_s` | `0.30` | Onboard motor command watchdog timeout |
| `zone_heartbeat_timeout_s`, `zone_lease_renew_s`, `zone_call_timeout_s` | `2.0`, `20.0`, `3.0` | Perry zone arbiter timeouts |
| `wheel_radius_m`, `half_wheelbase_m`, `half_track_m`, `max_wheel_speed_mps` | `0.0325`, `0.0605`, `0.0655`, `0.24` | Mecanum geometry & wheel speed cap |
| `motor_driver`, `fl/fr/rl/rr_channels`, `*_pins`, `*_inverted`, `pwm_frequency_hz`, `max_duty_ratio` | `fusion_hat` | Fusion HAT+ I2C / Cokoino GPIO motor config |
| `line_pin`, `line_black_value`, `line_confirm_reads`, `line_adc_channel`, `line_black_mv` | `27`, `1`, `2`, `0`, `900` | Bottom TCRT5000 black-line sensor config |
| `auto_enabled`, `web_host`, `web_port` | `false`, `0.0.0.0`, `8081` | Initial autonomy mode and web dashboard bind |

## Real-Arena Acceptance Checklist

1. **Manual sanity:** Drive with WASD/QE on `:8081`, confirm smooth motion, TCRT5000 line
   stop (`stopped_line`), and `300 ms` watchdog brake on key release.
2. **Live map check:** With `overhead_node` (`:8082`) and `perry_sim_node` (`:8083`) running,
   confirm blue/yellow/red cubes, both robots, and preview A* paths appear on `:8081`.
3. **Single-robot trial:** Run Ferb alone with 3 yellow + 2 red cubes; confirm 3/3
   consecutive `delivered=True` on Perry (`:8083`). Repeat with Phineas and 3 blue cubes.
4. **Two-robot trial:** Run Phineas and Ferb together with mixed cubes; confirm P2P target
   deconfliction, navigation-light yielding, `0.55 m` zone exclusion, and zero deadlocks.
