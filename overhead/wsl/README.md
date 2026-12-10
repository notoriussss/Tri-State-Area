# Overhead ROS 2 on Windows 11 via WSL2 Mirrored Networking

## Why WSL2 Mirrored + Static Peers Instead of Docker Desktop

Docker Desktop on Windows 11 runs containers inside a separate NAT/bridge VM. Fast DDS packets and advertised RTPS unicast locators from inside Docker Desktop do not map cleanly to the Windows Wi-Fi adapter, so the collector robots (`phineas`, `ferb`) and the overhead PC cannot reliably discover each other or exchange `/world/state` and `/<robot>/plan` over Wi-Fi.

Using a dedicated WSL2 distro (`tsa-ros`, imported from `tri-state-area/overhead:lyrical`) avoids that gap:

1. **WSL2 `networkingMode=mirrored`** mirrors the Windows host Wi-Fi interface directly into WSL2, so the distro uses the real Wi-Fi IP and DDS locators are reachable from the robots.
2. **Fast DDS `ROS_STATIC_PEERS`** (`192.168.1.108;192.168.1.109`, set only on the PC in `overhead/wsl/robots.env`) performs unicast discovery directly to both robots even when the campus Wi-Fi blocks multicast.

## Files

- `robots.env`: sets `ROS_DOMAIN_ID=0`, `RMW_IMPLEMENTATION=rmw_fastrtps_cpp`, and `ROS_STATIC_PEERS`.
- `setup-wsl.ps1`: idempotent Windows setup, rollback (`-Remove`), and command runner (`-Run`). Dry-run by default; requires `-Apply` to make changes.
- `wsl-entrypoint.sh`: runs inside `tsa-ros`, sources ROS 2 Lyrical and `robots.env`, builds `interfaces/` and `overhead/` into `~/tsa-ws` (never inside the Windows repo), and executes the requested command.

## Step-by-Step Setup

1. **Build the Docker image** (from `overhead/docker` on Windows):

   ```powershell
   docker compose build
   ```

2. **Preview setup actions (dry run)**:

   ```powershell
   cd overhead\wsl
   .\setup-wsl.ps1
   ```

3. **Apply setup** in an **elevated PowerShell** (Run as Administrator, required for the Windows Firewall and Hyper-V firewall step):

   ```powershell
   .\setup-wsl.ps1 -Apply
   ```

   Pass `-InstallDir <path>` to override `%LOCALAPPDATA%\tsa-ros` or `-RobotSubnet <cidr>` to override `192.168.1.0/24`.

4. **Restart WSL** so `networkingMode=mirrored` in `~/.wslconfig` takes effect (unless you passed `-Restart` in step 3):

   ```powershell
   wsl --shutdown
   ```

5. **Verify the end-to-end link** with `robot_link_check`:

   ```powershell
   .\setup-wsl.ps1 -Run "ros2 run overhead_ros robot_link_check"
   ```

   To launch the overhead node once the camera and robots are active:

   ```powershell
   .\setup-wsl.ps1 -Run "ros2 launch overhead_ros overhead.launch.py"
   ```

   To open an interactive ROS 2 shell inside `tsa-ros`:

   ```powershell
   .\setup-wsl.ps1 -Run ""
   ```

## Live camera from Windows

WSL2 cannot open the USB camera directly, so the standalone web viewer owns the camera on Windows and serves clean raw frames at `/frame.jpg`. Because WSL2 `networkingMode=mirrored` shares `localhost` between Windows and `tsa-ros`, `overhead_node` reads frames directly from `http://localhost:8082/frame.jpg` via the `video_source` launch argument exposed by `overhead.launch.py`.

1. **On Windows** (from the repo root, start the web viewer owning the USB camera):

   ```bash
   PYTHONPATH=overhead/overhead_core python -m overhead_core.web_viewer_app --camera-index 1 --port 8082
   ```

2. **In WSL** (`tsa-ros`, launch the ROS nodes reading frames from the Windows viewer):

   ```bash
   ros2 launch overhead_ros overhead.launch.py video_source:=http://localhost:8082/frame.jpg
   ```

   From Windows PowerShell, you can also run step 2 via `.\setup-wsl.ps1 -Run "ros2 launch overhead_ros overhead.launch.py video_source:=http://localhost:8082/frame.jpg"`.

## Simulate Perry

When testing the robots without the physical Perry arm, launch the Perry simulator in `tsa-ros` (never run it alongside the real Perry):

```powershell
.\setup-wsl.ps1 -Run "ros2 launch overhead_ros perry_sim.launch.py"
```

Because WSL2 `networkingMode=mirrored` shares `localhost`, open the puppeteer control panel in your Windows browser at `http://localhost:8083`.

## One-command live start

`start-live.ps1` pings both robots, reuses or starts the Windows camera viewer (port 8082), starts
`ros2 launch overhead_ros live.launch.py` (overhead node plus Perry simulator, no viewer, no
relay) inside `tsa-ros`, waits until the Perry panel answers and prints the pose each robot reports
on its own web status:

```powershell
.\start-live.ps1              # start everything with the Perry simulator
.\start-live.ps1 -Stop        # stop the WSL stack (and the viewer only if this script started it)
```

### With the real Perry

When the physical Perry host is running its web panel (for example `http://192.168.1.111:8000`), pass `-PerryUrl`:

```powershell
.\start-live.ps1 -PerryUrl http://192.168.1.111:8000
```

This disables the Perry simulator, launches `overhead/wsl/perry_bridge.py` inside `tsa-ros` with `PERRY_API` set to that URL (expiring cached `/status` snapshots older than `2.0 s` so a dropped HTTP link falls back to `STOP`), and prints Perry's current arbiter state. If it reports `STOP`, press `Habilitar zona (FREE)` on Perry's web panel before letting the robots enter.

`live.launch.py` starts the Perry simulator (or bridge) first and the overhead node four seconds later. Started
in the same instant, the two participants raced for the same DDS ports and the robots never
matched the simulator.

Robot addresses (site config, change them in `robots.env`, `robots.yaml` and the `-RobotHosts`
default of `start-live.ps1` when the Wi-Fi changes): Phineas `192.168.1.108`, Ferb `192.168.1.109`
on `CevicheRed 2.0` as of 2026-12-10 (before: `10.76.16.46` / `.45` on `AP-Prototipos`, `10.217.177.13` / `.198` on `paquidermos`).

## Troubleshooting

### Limitation: ROS tools in WSL do not see our own nodes' endpoints

With the UDP-only profile, a second process in the same WSL distro (`ros2 topic info`,
`ros2 service call`, a probe script) finds our nodes by name but not their publishers or
services (observed 2026-11-24 with `perry_sim`). The robots on the network do match them. To
check a link from the PC use what the node reports: `perry_sim` logs
`Matched subscribers on the zone occupant topic: 2.` when Phineas and Ferb match, and its panel
(http://localhost:8083) shows every request and release the robots send.

### Robots are discovered but no messages arrive

Symptom (seen on 2026-11-24): `ros2 topic list` shows `/phineas/status` and `/ferb/status`, but
`robot_link_check` reports `NO_PLAN_TOPIC` and `NO_STATUS_TOPIC`, and `ros2 topic info -v` shows
`_NODE_NAME_UNKNOWN_`. Cause: with Fast DDS builtin transports (shared memory plus UDP over every
interface) the robots never send data to the WSL participant. `wsl-entrypoint.sh` therefore exports
`FASTDDS_DEFAULT_PROFILES_FILE=overhead/wsl/fastdds_udp_only.xml` (UDPv4 only). Discovery needs
several seconds over Wi-Fi, so give any check at least 15 s. `ros2 topic echo` without an explicit
message type gives up after about 1 s; pass the type, for example
`ros2 topic echo --once --spin-time 15 /ferb/status tsa_interfaces/msg/RobotStatus`.


- **`ros2 node list` does not show `collector_node` for both robots:**
  - Verify inside WSL that `collector_node` appears for both robots (`.\setup-wsl.ps1 -Run "ros2 node list"`).
  - Confirm both PC and robots are on the same Wi-Fi subnet (`192.168.1.0/24`) and ping `192.168.1.108` and `192.168.1.109`.
  - Check `overhead/overhead_ros/config/robots.yaml` and `overhead/wsl/robots.env` if robot IPs changed.
- **Hyper-V firewall blocking inbound DDS packets:**
  - In Windows 11 mirrored mode, WSL2 inbound traffic is governed by the Hyper-V firewall even when a standard Windows Firewall rule exists. Verify in an elevated PowerShell:
    ```powershell
    Get-NetFirewallHyperVVMSetting -Name '{40E0AC32-46A5-438A-A0B2-2B479E8F2E90}'
    ```
  - Confirm `Enabled : True` and `DefaultInboundAction : Allow`.
- **Windows network profile set to `Public` instead of `Private`:**
  - Windows often classifies campus Wi-Fi as `Public`, which drops unsolicited inbound traffic unless rules apply to `Any` profile. `setup-wsl.ps1` creates `'TSA ROS DDS'` on `Profile Any`, or you can inspect profiles with `Get-NetConnectionProfile`.
- **Robot web endpoint unreachable (`WEB_UNREACHABLE`):**
  - Test directly from Windows or WSL: `curl http://192.168.1.108:8081/api/status` and `curl http://192.168.1.109:8081/api/status`.

## Rollback

Preview rollback actions first (dry run):

```powershell
.\setup-wsl.ps1 -Remove
```

Apply rollback in an elevated PowerShell (removes the `'TSA ROS DDS'` firewall rule, unregisters `tsa-ros`, and restores the newest `~/.wslconfig.bak-*` backup):

```powershell
.\setup-wsl.ps1 -Remove -Apply
```

Pass `-Restart` (or run `wsl --shutdown`) afterward so WSL reloads the restored `.wslconfig`.
