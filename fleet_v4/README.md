# `fleet_v4` — Autonomous Collector Stack (Phineas & Ferb)

Clean-room autonomous collector stack for **Phineas** (blue) and **Ferb** (yellow) in the
Tri-State-Area robotics project, built per [`../fleet_plan/`](../fleet_plan/README.md).
Legacy `fleet/`, `fleetV2/` and `fleet_v3/` are untouched.

## Architecture

- **`fleet_v4_core/`** — Pure Python algorithms (`rclpy`-free, hardware-free, unit-tested):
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
  - `hal_watchdog.py`: Runs the `300 ms` watchdog on its own thread, so a hung control loop
    (slow A*, blocked I2C) still brakes the motors. The ROS executor runs every timer on one
    thread, so a watchdog timer would hang with the loop it supervises.
  - `web_guard.py`: Validates panel requests that move the robot (JSON media type, same
    Origin as the panel host, finite numbers only).
- **`fleet_v4_ros/`** — Thin ROS 2 Lyrical adapters:
  - `collector_node.py`: Wires `/world/state`, `/world/sensors`, `/zone/*`, `/perry/state`,
    `/<robot>/plan`, `/<robot>/status`, and `/<robot>/pose_lost` at 20 Hz.
  - `web_server.py` & `web_payload.py`: Onboard `:8081` dashboard with live 2D arena map
    (blue/yellow/red cubes, 12 cm red rings, both robots, own & peer A* trajectories,
    approach crosshair, Perry zone status, P2P traffic status, and WASD/QE manual teleop).

## 4-Panel Project Ecosystem

| Panel | URL | Role |
|---|---|---|
| Phineas onboard UI | `http://phineas.local:8081/` | Phineas (blue) live map, telemetry, MANUAL/AUTO, teleop |
| Ferb onboard UI | `http://ferb.local:8081/` | Ferb (yellow) live map, telemetry, MANUAL/AUTO, teleop |
| Overhead viewer | `http://localhost:8082/` (overhead PC) | Overhead camera homography, cube & robot detections |
| Perry arbiter panel | `http://localhost:8083/` (overhead PC) | Delivery zone lease, Perry arm state, delivery counter |

## Networking (no fixed IPs)

The robots move between Wi-Fi networks and always get their address by DHCP, so this stack
never pins an IP:

- **Add each network once** with `bash fleet_v4/scripts/add_wifi.sh "SSID" "PASSWORD"`; the Pi
  joins whichever is in range.
- **Reach the robots by name** through mDNS (avahi): `phineas.local`, `ferb.local`. The name is
  the Pi hostname; `setup_pi.sh` warns if it does not match the robot.
- **ROS 2 discovery** needs no address either (`ROS_DOMAIN_ID=0`, multicast on the same subnet).
  Only when a network blocks multicast does the overhead PC need the robots' current IPs in
  `overhead/wsl/robots.env` (`ROS_STATIC_PEERS`) and `overhead/overhead_ros/config/robots.yaml`.
  `setup_pi.sh` and `run_collector.sh` print the current DHCP address for that case.
- The panel accepts commands from any of those names or addresses: it only checks that the
  browser `Origin` equals the `Host` the page was loaded from.

## Build & Test

```bash
# Run unit & 2-robot closed-loop integration tests (no ROS or hardware required)
python -m pytest fleet_v4/fleet_v4_core -v

# Lint and format check (Ubuntu / CI with Ruff)
ruff format --check fleet_v4
ruff check fleet_v4

# Build ROS 2 packages on Raspberry Pi 5 (Ubuntu 26.04, ROS 2 Lyrical)
colcon build --base-paths interfaces fleet_v4
source install/setup.bash
```

## Setting up and launching on Raspberry Pi 5

One-time setup on each Pi (installs `lgpio`, `smbus2`, `gpiozero`, avahi/mDNS, enables I2C and
builds `interfaces` + `fleet_v4`), then reboot:

```bash
bash ~/Tri-State-Area/fleet_v4/scripts/setup_pi.sh ferb      # or phineas
```

Start the collector. The script first stops any `collector_node` still running from `fleet`,
`fleetV2`, `fleet_v3` or a previous `fleet_v4` (they share port `8081` and the `/<robot>/plan` topic):

```bash
bash ~/Tri-State-Area/fleet_v4/scripts/run_collector.sh ferb
bash ~/Tri-State-Area/fleet_v4/scripts/run_collector.sh phineas
```

From a laptop (Windows PowerShell or Linux), in the background with a log:

```bash
ssh ferb@ferb.local "setsid -f bash ~/Tri-State-Area/fleet_v4/scripts/run_collector.sh ferb > /tmp/collector_ferb.log 2>&1 < /dev/null"
ssh ferb@ferb.local "pkill -f '[c]ollector_node'"     # stop
ssh ferb@ferb.local "cat /tmp/collector_ferb.log"     # log
```

Both robots boot in `MANUAL` (`auto_enabled: false`) for safety. Verify the overhead map
and manual teleop on `:8081`, then switch to `AUTO` from the dashboard. With the real Perry,
press `Habilitar zona (FREE)` on its panel first: it boots in `STOP` with the gate closed and the
robots would wait at the pre-zone forever.

## Safety behavior

- **Watchdog:** a dedicated thread brakes the motors if no command reaches the HAL for
  `watchdog_timeout_s` (`0.30 s`), even if the ROS control callback is stuck.
- **Black line:** the sensor is read once per control cycle, so `line_confirm_reads: 2` means two
  consecutive cycles (~50 ms). On the line the HAL only applies pure rotations or motion opposite
  to the last command it actually applied (after obstacle and traffic filters), in AUTO and in
  MANUAL alike; a strafe or reverse that keeps crossing the line is blocked.
- **Web panel:** `POST /api/cmd` and `/api/mode` require `Content-Type: application/json`, an
  `Origin` equal to the panel `Host` (or no `Origin`, as with `curl`) and finite numbers; this
  blocks cross-site requests from other pages open in the operator's browser. Mode changes are
  queued and applied by the control loop.
- **Overhead radar:** `CUBE` hazards (blue/yellow) are ignored by the obstacle guard, because the
  robot pushes those cubes on purpose and the overhead radar reports the carried cube as an
  obstacle in front of the scoop; red cubes are still checked from their positions.
- **Peer robot:** the obstacle guard also stops motion toward the peer when the centers are closer
  than `0.30 m` (scoop tip measured `0.145 m` ahead of the pose by the overhead team), in every
  state except `LEAVE` and line escapes. The coordinator lets a higher-priority robot hold its
  course, so without this check a pusher could drive into a peer with no room to step aside.
- **Zone exclusion:** `0.65 m` from the notch (was `0.55 m`), so a robot waiting with a cube stays
  clear of the peer reversing out to `x = 0.80 m`; the two pre-zone lanes are only `0.09 m`
  apart. An empty robot that must clear the notch may use any of the four single-axis steps
  that does not bring it closer to the notch (it used to try only a sidestep or a reverse).
- **Perry heartbeat echo:** after Perry answers `/zone/release`, `/zone/occupant` messages that
  still name this robot are ignored until the occupant changes or a new request is granted.
  Perry's bridge publishes from a status snapshot polled every `0.4 s`, and the stale echo used
  to trigger a burst of rejected releases.
- There is no documented hardware watchdog on the Fusion HAT+: keep a physical power switch on
  the motor battery for the two-robot trials.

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
   stop (`stopped_line`), and `300 ms` watchdog brake on key release. With the wheels off the
   floor, drive forward and run `pkill -9 -f '[c]ollector_node'`: confirm what the motors do
   (no hardware watchdog is documented, so this decides whether the power switch is mandatory).
2. **Live map check:** With `overhead_node` (`:8082`) and `perry_sim_node` (`:8083`) running,
   confirm blue/yellow/red cubes, both robots, and preview A* paths appear on `:8081`.
3. **Single-robot trial:** Run Ferb alone with 3 yellow + 2 red cubes; confirm 3/3
   consecutive `delivered=True` on Perry (`:8083`). Repeat with Phineas and 3 blue cubes.
4. **Two-robot trial:** Run Phineas and Ferb together with mixed cubes; confirm P2P target
   deconfliction, navigation-light yielding, `0.55 m` zone exclusion, and zero deadlocks.
