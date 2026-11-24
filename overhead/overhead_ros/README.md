# overhead_ros

Thin ROS 2 adapters for the overhead camera vision node (`overhead_node`) and rectified viewer (`viewer_node`).

## Nodes

### `overhead_node`

Captures frames from a live camera, an HTTP(S) JPEG endpoint, or a still image (`video_source`), calibrates the arena homography against the black-tape border, tracks cubes and robot markers via `overhead_core`, and publishes `/world/state` and `/world/sensors` only when the state machine is in `RUNNING` or `DEGRADED`.

#### Modules

- `overhead_node.py`: Thin ROS 2 adapter wiring publishers, subscribers, services, timers, and state-machine transitions.
- `node_parameters.py`: Declares all ROS parameters with defaults from `overhead_core.constants` and loads them into `OverheadNodeParameters`.
- `world_publishers.py`: Builds and publishes `WorldState`, `VirtualSensors`, and rectified `CompressedImage` messages.
- `safety_inputs.py`: Tracks `/zone/occupant` heartbeat freshness and `/perry/state` gate status on the local monotonic clock.
- `conversions.py`: Pure conversions between `overhead_core` types and `tsa_interfaces` messages.

#### Parameters

| Parameter | Type | Default | Description |
|---|---|---|---|
| `camera_index` | `int` | `0` | OpenCV camera device index used when `video_source` is empty. |
| `video_source` | `string` | `""` | Still image file path or HTTP(S) frame URL (`http://host:port/frame.jpg`, e.g. `http://localhost:8082/frame.jpg`); empty string opens the live camera. Also exposed as the `video_source` launch argument in `overhead.launch.py`. |
| `width` | `int` | `1280` | Requested camera capture width in pixels. |
| `height` | `int` | `720` | Requested camera capture height in pixels. |
| `rate_hz` | `double` | `20.0` | Main vision processing and state-machine loop rate in Hz. |
| `calibration_retry_s` | `double` | `1.0` | Interval in seconds between arena corner calibration retries while `CALIBRATING`. |
| `arena_width_m` | `double` | `1.165` | Physical arena width along world `+x` in meters. |
| `arena_height_m` | `double` | `0.70` | Physical arena height along world `+y` in meters. |
| `cam_height_m` | `double` | `1.0` | Camera height above the arena floor in meters for parallax correction. |
| `camera_center_world` | `double[2]` | `[0.5825, 0.35]` | Floor coordinates directly below the camera in meters. |
| `zone_rect` | `double[4]` | `[1.165, 0.27, 1.30, 0.44]` | Delivery zone bounds `[xmin, ymin, xmax, ymax]` in meters. |
| `robots` | `string[]` | `["phineas", "ferb"]` | Expected robot names tracked by the marker detector and hold filter. |
| `image_rate_hz` | `double` | `5.0` | Publish rate in Hz for the rectified JPEG stream on `/world/image`. |
| `min_area_px` | `int` | `150` | Minimum contour area in pixels for cube detection. |
| `max_area_px` | `int` | `800` | Maximum contour area in pixels for cube detection; larger blobs are rejected. |
| `near_red_m` | `double` | `0.17` | Distance threshold in meters for `near:red:<id>` virtual sensor events. |
| `robot_detector` | `string` | `"triangle"` | Robot marker detector backend (`"triangle"` or `"aruco"`). |
| `triangle_heading_rule` | `string` | `"longest_side_normal"` | Triangle heading rule (`"longest_side_normal"` for rear-edge triangles or `"opposite_shortest_side"` for elongated isosceles triangles). |
| `aruco_dictionary` | `string` | `"DICT_4X4_50"` | OpenCV ArUco dictionary name used when `robot_detector` is `"aruco"`. |
| `aruco_ids` | `int[]` | `[0, 1]` | ArUco marker IDs mapped positionally to the `robots` parameter. |
| `aruco_heading_offset_rad` | `double` | `0.0` | Angle offset in radians from the ArUco marker up direction to robot forward. |
| `hsv_blue` | `int[6]` | `[110, 45, 25, 135, 255, 255]` | Flat `[H_lo, S_lo, V_lo, H_hi, S_hi, V_hi]` HSV bounds for blue cubes. |
| `hsv_yellow` | `int[6]` | `[20, 100, 55, 35, 255, 255]` | Flat HSV bounds for yellow cubes. |
| `hsv_red_1` | `int[6]` | `[0, 90, 55, 10, 255, 255]` | Lower red cube HSV hue band. |
| `hsv_red_2` | `int[6]` | `[170, 90, 55, 180, 255, 255]` | Upper red cube HSV hue band. |
| `hsv_robot_phineas_1` | `int[6]` | `[0, 100, 100, 4, 255, 255]` | Lower red HSV band for Phineas's provisional triangle marker. |
| `hsv_robot_phineas_2` | `int[6]` | `[170, 100, 100, 180, 255, 255]` | Upper red HSV band for Phineas's provisional triangle marker. |
| `hsv_robot_ferb` | `int[6]` | `[6, 150, 60, 20, 255, 255]` | Orange HSV bounds for Ferb's provisional triangle marker. |
| `robot_heading_offset_rad_phineas` | `double` | `0.0` | Heading offset in radians added to Phineas's triangle heading and wrapped to `(-pi, pi]`. |
| `robot_heading_offset_rad_ferb` | `double` | `0.0` | Heading offset in radians added to Ferb's triangle heading and wrapped to `(-pi, pi]`. |
| `robot_position_offset_m_phineas` | `double[2]` | `[0.08, 0.0]` | Phineas robot-frame position offset `[forward_m, left_m]` applied after heading offset (estimated from photos 2026-11-24, verify with a robot at a known position). |
| `robot_position_offset_m_ferb` | `double[2]` | `[0.08, 0.0]` | Ferb robot-frame position offset `[forward_m, left_m]` applied after heading offset (estimated from photos 2026-11-24, verify with a robot at a known position). |

#### Topics and Services

- **Publishes:** `/world/state` (`tsa_interfaces/WorldState`), `/world/sensors` (`tsa_interfaces/VirtualSensors`), `/world/image` (`sensor_msgs/CompressedImage`)
- **Services:** `/world/get` (`tsa_interfaces/GetWorld`), `/overhead/recalibrate` (`std_srvs/Trigger`)

### `manipulator_relay_node`

Relays delivery-zone requests, releases, and `/zone/occupant` heartbeats between the collector robots and Perry using the pure routing rules in `overhead_core.relay`. Stops republishing `/<robot>/zone/occupant` when Perry's heartbeat ages past `heartbeat_timeout_s` on the local monotonic clock. Launched alongside `overhead_node` when `use_relay:=true`.

#### Parameters

| Parameter | Type | Default | Description |
|---|---|---|---|
| `robots` | `string[]` | `["phineas", "ferb"]` | Configured robot namespaces served and republished by the relay. |
| `perry_call_timeout_s` | `double` | `5.0` | Timeout in seconds when forwarding zone service calls to Perry. |
| `heartbeat_timeout_s` | `double` | `2.0` | Maximum local age in seconds before Perry's `/zone/occupant` heartbeat is treated as stale. |
| `republish_rate_hz` | `double` | `2.0` | Timer rate in Hz for republishing fresh `/<robot>/zone/occupant` heartbeats. |

#### Topics and Services

- **Subscribes:** `/zone/occupant` (`std_msgs/String`)
- **Publishes:** `/<robot>/zone/occupant` (`std_msgs/String`)
- **Services:** `/<robot>/zone/request` (`multirobot_interfaces/RequestZone`), `/<robot>/zone/release` (`multirobot_interfaces/ReleaseZone`)
- **Clients:** `/zone/request` (`multirobot_interfaces/RequestZone`), `/zone/release` (`multirobot_interfaces/ReleaseZone`)

### `robot_link_check`

One-shot diagnostic CLI (`robot_link_check_node`) that checks end-to-end communication with each collector robot (`ros2 run overhead_ros robot_link_check`). It loads site defaults from `config/robots.yaml`, listens to `/world/state`, `/<robot>/plan`, and `/<robot>/status` for `listen_s` seconds on its local monotonic clock, queries each robot's `http://<host>:<port>/api/status` endpoint in a background thread (`2.0 s` timeout), logs one summary line per robot (`OK` or problem codes), and exits `0` only if every robot passes.

#### Parameters

| Parameter | Type | Default (`config/robots.yaml`) | Description |
|---|---|---|---|
| `robot_names` | `string[]` | `["phineas", "ferb"]` | Configured robot names to verify. |
| `robot_hosts` | `string[]` | `["10.217.177.13", "10.217.177.198"]` | Site Wi-Fi IP/host addresses aligned positionally with `robot_names`. |
| `robot_web_port` | `int` | `8081` | HTTP port of each robot controller's `/api/status` endpoint. |
| `listen_s` | `double` | `15.0` | Duration in seconds to listen for ROS topics before evaluating link health. |

### `perry_sim`

Simulates Perry's zone arbiter and delivery cycle so `phineas` and `ferb` can run full delivery tests without the physical manipulator arm, and serves an interactive puppeteer web panel. At startup it checks `/zone/request` for `2.0 s` and refuses to start if a real Perry node is already active on the ROS graph. **Never run `perry_sim` alongside the real Perry arm.**

Run with:

```bash
ros2 launch overhead_ros perry_sim.launch.py
```

Open the puppeteer web panel at `http://localhost:8083` (or `http://<host>:8083`).

#### Parameters

| Parameter | Type | Default | Description |
|---|---|---|---|
| `panel_host` | `string` | `"0.0.0.0"` | Bind address for the HTTP puppeteer web panel. |
| `panel_port` | `int` | `8083` | HTTP port for the puppeteer web panel (`< 0` disables it). |
| `mode` | `string` | `"auto"` | Initial simulator mode (`"auto"` or `"manual"`). |
| `rate_hz` | `double` | `2.0` | Publish rate in Hz for `/zone/occupant` and `/perry/state`. |
| `detect_real_perry_s` | `double` | `2.0` | Startup probe timeout in seconds checking for an existing `/zone/request` server. |

#### Topics and Services

- **Publishes:** `/zone/occupant` (`std_msgs/String`, `RELIABLE` + `TRANSIENT_LOCAL` depth 1, 2 Hz), `/perry/state` (`multirobot_interfaces/RobotState`, 2 Hz)
- **Services:** `/zone/request` (`multirobot_interfaces/RequestZone`), `/zone/release` (`multirobot_interfaces/ReleaseZone`)

## Tests

The ROS 2 integration tests in `overhead/overhead_ros/test/` run in-process against still-photo fixtures and a `FakePerry` node using a PID-isolated `ROS_DOMAIN_ID`, so no physical camera or Perry hardware is required.

From `overhead/docker`, build and run all `overhead_core` and `overhead_ros` tests in the ROS 2 Lyrical container:

```bash
docker compose run --rm overhead run-tests
```

Inside an already-sourced ROS 2 Lyrical workspace (`/ws/install/setup.bash`), run only the ROS integration tests with:

```bash
python3 -m pytest overhead/overhead_ros/test -q -p no:cacheprovider
```
