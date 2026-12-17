"""Stress & anti-loop closed-loop simulations for the full fleet_v4 stack.

Verifies that no logical loops, state oscillations, or deadlocks occur across:
1. Full 2-robot match (3 blue + 3 yellow + 2 red cubes + Perry arbiter).
2. Mid-mission camera occlusion (> 3 s pose_lost) and clean recovery.
3. Black-line sensor trigger during transit and 3-step LINE_ESCAPE recovery.
4. Repeated slipped cube during PUSH -> bounded RECOVER -> cube exclusion.
"""

import math

from fleet_v4_core.arena_map import is_cube_in_delivery_zone
from fleet_v4_core.border_guard import limit_reverse_near_border
from fleet_v4_core.constants import (
    CONTROL_RATE_HZ,
    DEFAULT_LEAVE_CLEAR_X_M,
    HAL_LINE_POLL_PERIOD_S,
    HAL_WATCHDOG_TIMEOUT_S,
    MEASURED_BORDER_STOP_M,
    POINT_EPSILON_M,
    REAR_VISIBILITY_MARGIN_M,
    ROBOT_REAR_REACH_M,
    CubeColor,
    MotorDriverType,
    PlannerState,
    RobotMode,
    RobotName,
    VirtualSensorEvent,
)
from fleet_v4_core.coordination import CoordinationConfig, PeerCoordinator
from fleet_v4_core.footprint_guard import (
    guard_arena_footprint,
    min_border_gap_m,
    red_footprint_gap_m,
)
from fleet_v4_core.front_camera import FrontCubeDetection
from fleet_v4_core.hal_guard import HalGuard, HalGuardConfig
from fleet_v4_core.hal_line import FakeLineSensor, LineSensorConfig
from fleet_v4_core.hal_motors import FakeMotors, MotorHardwareConfig
from fleet_v4_core.hal_watchdog import HalWatchdog
from fleet_v4_core.math_utils import wrap_angle
from fleet_v4_core.obstacle_guard import ObstacleGuard
from fleet_v4_core.peer_footprint_guard import PeerFootprintGuard, peer_footprint_gap_m
from fleet_v4_core.robot_geometry import MODEL_GEOMETRY, measured_geometry_for
from fleet_v4_core.state_machine import (
    CollectorStateMachine,
    CycleInputs,
    default_state_machine_config,
)
from fleet_v4_core.types import (
    ZERO_VELOCITY_CMD,
    ArenaMapConfig,
    CubeObservation,
    PlanSnapshot,
    Pose2D,
    RobotObservation,
    RobotSensors,
    VelocityCmd,
    VirtualSensorsSnapshot,
    WorldSnapshot,
)
from fleet_v4_core.world_model import WorldModel, WorldModelConfig
from fleet_v4_core.zone_client import (
    ZoneClient,
    ZoneHeartbeat,
    select_free_delivery_slot,
)
from fleet_v4_core.zone_rotation_guard import (
    guard_zone_rotation,
    is_scoop_in_protected_zone,
)

# LEAVE slides off a red cube only once the scoop is out of the notch, which can be one tick late.
MAX_RED_OVERLAP_M = 0.002


class _ArenaSim:
    """Closed-loop 2D arena simulator supporting multi-cube matches and fault injection."""

    def __init__(self, robots: dict[str, Pose2D], cubes: list[list]) -> None:
        self.robots = dict(robots)
        self.cubes = [list(c) for c in cubes]
        self.zone_holder: str = ""
        self.delivered: dict[str, int] = {CubeColor.BLUE.value: 0, CubeColor.YELLOW.value: 0}

    def snapshot(
        self,
        now_s: float,
        *,
        occluded_robots: frozenset[str] = frozenset(),
    ) -> tuple[WorldSnapshot, VirtualSensorsSnapshot]:
        cubes = tuple(CubeObservation(c[0], c[1], c[2], c[3], 0.95) for c in self.cubes)
        robots = tuple(
            RobotObservation(n, p.x_m, p.y_m, p.theta_rad, 0.95)
            for n, p in self.robots.items()
            if n not in occluded_robots
        )
        rdist = math.inf
        if (
            RobotName.PHINEAS.value in self.robots
            and RobotName.FERB.value in self.robots
            and RobotName.PHINEAS.value not in occluded_robots
            and RobotName.FERB.value not in occluded_robots
        ):
            p1 = self.robots[RobotName.PHINEAS.value]
            p2 = self.robots[RobotName.FERB.value]
            rdist = math.hypot(p1.x_m - p2.x_m, p1.y_m - p2.y_m)

        in_zone = tuple(n for n, p in self.robots.items() if p.x_m > 1.02)
        per_robot = {
            n: RobotSensors(
                n,
                3,
                0.20,
                (VirtualSensorEvent.NEAR_ROBOT.value,) if rdist < 0.34 else (),
            )
            for n in self.robots
        }
        return (
            WorldSnapshot(now_s, cubes, robots),
            VirtualSensorsSnapshot(now_s, rdist, in_zone, per_robot),
        )

    def step(self, cmds: dict[str, VelocityCmd], dt_s: float) -> None:
        for name, cmd in cmds.items():
            p = self.robots[name]
            ct, st = math.cos(p.theta_rad), math.sin(p.theta_rad)
            nx = p.x_m + (cmd.vx_mps * ct - cmd.vy_mps * st) * dt_s
            ny = p.y_m + (cmd.vx_mps * st + cmd.vy_mps * ct) * dt_s
            nt = wrap_angle(p.theta_rad + cmd.wz_radps * dt_s)
            self.robots[name] = Pose2D(nx, ny, nt)
            if cmd.vx_mps > 0.0:
                self._push_scoop_cubes(self.robots[name])

    def _push_scoop_cubes(self, pose: Pose2D) -> None:
        ct, st = math.cos(pose.theta_rad), math.sin(pose.theta_rad)
        for cube in self.cubes:
            dx, dy = cube[2] - pose.x_m, cube[3] - pose.y_m
            ahead = ct * dx + st * dy
            lat = -st * dx + ct * dy
            if 0.04 <= ahead <= 0.110 and abs(lat) <= 0.065:
                cube[2] = pose.x_m + 0.095 * ct - lat * st
                cube[3] = pose.y_m + 0.095 * st + lat * ct


def _make_agent(name: str) -> tuple:
    peer = RobotName.FERB.value if name == RobotName.PHINEAS.value else RobotName.PHINEAS.value
    return (
        WorldModel(WorldModelConfig(name, peer)),
        PeerCoordinator(CoordinationConfig(name)),
        ObstacleGuard(),
        ZoneHeartbeat(),
        ZoneClient(name),
        CollectorStateMachine(default_state_machine_config(name)),
    )


def test_should_complete_full_two_robot_six_cube_match_without_loops_or_deadlocks() -> None:
    sim = _ArenaSim(
        robots={
            RobotName.PHINEAS.value: Pose2D(0.22, 0.50, 0.0),
            RobotName.FERB.value: Pose2D(0.22, 0.20, 0.0),
        },
        cubes=[
            [1, CubeColor.BLUE, 0.68, 0.44],
            [2, CubeColor.BLUE, 0.56, 0.42],
            [3, CubeColor.BLUE, 0.46, 0.46],
            [4, CubeColor.YELLOW, 0.68, 0.24],
            [5, CubeColor.YELLOW, 0.56, 0.28],
            [6, CubeColor.YELLOW, 0.46, 0.24],
            [7, CubeColor.RED, 0.24, 0.35],
            [8, CubeColor.RED, 0.92, 0.54],
        ],
    )
    names = (RobotName.PHINEAS.value, RobotName.FERB.value)
    agents = {n: _make_agent(n) for n in names}
    plans: dict[str, PlanSnapshot | None] = {n: None for n in names}
    last_state: dict[str, PlannerState | None] = {n: None for n in names}
    state_transitions: dict[str, int] = {n: 0 for n in names}
    state_entered_s: dict[str, float] = {n: 0.0 for n in names}
    max_non_idle_dwell_s: dict[str, float] = {n: 0.0 for n in names}
    min_robot_dist_m = math.inf
    dt_s = 1.0 / CONTROL_RATE_HZ

    for tick in range(3600):
        now_s = tick * dt_s
        world, sensors = sim.snapshot(now_s)
        min_robot_dist_m = min(min_robot_dist_m, sensors.robot_distance_m)
        cmds: dict[str, VelocityCmd] = {}

        for name in names:
            peer_name = RobotName.FERB.value if name == "phineas" else RobotName.PHINEAS.value
            wm, coord, guard, hb, zc, fsm = agents[name]
            wm.update_world(world)
            wm.update_sensors(sensors)
            hb.beat(now_s)
            zc.update(occupant=sim.zone_holder)

            own_pose = wm.own_pose(now_s)
            assert own_pose is not None
            red_xy = tuple((c.x_m, c.y_m) for c in wm.cubes_by_color(CubeColor.RED, now_s))
            c_dec = coord.evaluate(
                own_pose,
                wm.peer_pose(now_s),
                own_state=fsm.state,
                now_s=now_s,
                red_cubes_xy=red_xy,
                peer_plan=plans[peer_name],
                zone_occupant=sim.zone_holder,
            )
            out = fsm.step(
                wm,
                CycleInputs(
                    now_s=now_s,
                    dt_s=dt_s,
                    line_detected=False,
                    peer_plan=plans[peer_name],
                    zone_granted=zc.is_granted(hb, now_s),
                    zone_ready=zc.is_ready_to_enter(hb, now_s),
                    delivery_slot_xy=select_free_delivery_slot(wm.all_cubes(now_s)),
                    traffic_must_wait=c_dec.must_wait,
                    traffic_evasion_cmd=c_dec.evasion_cmd,
                ),
            )
            plans[name] = out.plan
            if out.state != last_state[name]:
                state_transitions[name] += 1
                last_state[name] = out.state
                state_entered_s[name] = now_s
            elif out.state != PlannerState.IDLE:
                dwell_s = now_s - state_entered_s[name]
                max_non_idle_dwell_s[name] = max(max_non_idle_dwell_s[name], dwell_s)

            cmd = out.cmd
            if not out.allow_line_escape and out.state != PlannerState.LEAVE:
                cmd = guard.filter(cmd, now_s=now_s, own_pose=own_pose, red_cubes_xy=red_xy).cmd
            cmds[name] = cmd

            if out.release_zone:
                zc.request_release(out.delivered_color)
            else:
                zc.update(want=out.want_zone)

            if zc.should_release():
                delivered, color = zc.pop_release()
                if sim.zone_holder == name:
                    sim.zone_holder = ""
                if delivered and color in sim.delivered:
                    for c in sim.cubes:
                        if is_cube_in_delivery_zone((c[2], c[3])) and c[1].value in sim.delivered:
                            sim.delivered[c[1].value] += 1
                    sim.cubes = [c for c in sim.cubes if not is_cube_in_delivery_zone((c[2], c[3]))]
            elif zc.should_request(now_s):
                zc.note_requested(now_s)
                if sim.zone_holder in ("", name):
                    sim.zone_holder = name
                    zc.update(occupant=name)

        sim.step(cmds, dt_s)
        remaining_targets = [c for c in sim.cubes if c[1] != CubeColor.RED]
        if not remaining_targets and sim.zone_holder == "":
            break

    remaining_targets = [c for c in sim.cubes if c[1] != CubeColor.RED]
    remaining_reds = [c for c in sim.cubes if c[1] == CubeColor.RED]
    assert remaining_targets == []
    assert len(remaining_reds) == 2
    assert sim.delivered[CubeColor.BLUE.value] == 3
    assert sim.delivered[CubeColor.YELLOW.value] == 3
    assert min_robot_dist_m >= 0.14
    for name in names:
        assert state_transitions[name] < 120
        assert max_non_idle_dwell_s[name] < 35.0


def test_should_survive_camera_occlusion_and_black_line_without_looping() -> None:
    sim = _ArenaSim(
        robots={RobotName.FERB.value: Pose2D(0.24, 0.24, 0.0)},
        cubes=[
            [1, CubeColor.YELLOW, 0.62, 0.26],
            [2, CubeColor.RED, 0.36, 0.44],
        ],
    )
    name = RobotName.FERB.value
    wm, _, guard, hb, zc, fsm = _make_agent(name)
    dt_s = 1.0 / CONTROL_RATE_HZ
    saw_stopped = False
    saw_line_escape = False
    line_escape_ticks = 0

    for tick in range(1600):
        now_s = tick * dt_s
        occluded = frozenset({name}) if 2.0 <= now_s <= 5.5 else frozenset()
        world, sensors = sim.snapshot(now_s, occluded_robots=occluded)
        wm.update_world(world)
        wm.update_sensors(sensors)
        hb.beat(now_s)
        zc.update(occupant=sim.zone_holder)

        red_xy = tuple((c.x_m, c.y_m) for c in wm.cubes_by_color(CubeColor.RED, now_s))
        trigger_line = 1.0 <= now_s <= 1.15
        out = fsm.step(
            wm,
            CycleInputs(
                now_s=now_s,
                dt_s=dt_s,
                line_detected=trigger_line,
                zone_granted=zc.is_granted(hb, now_s),
                zone_ready=zc.is_ready_to_enter(hb, now_s),
                delivery_slot_xy=select_free_delivery_slot(wm.all_cubes(now_s)),
            ),
        )
        if out.state == PlannerState.STOPPED:
            saw_stopped = True
            assert out.cmd == VelocityCmd(0.0, 0.0, 0.0)
        if out.allow_line_escape:
            saw_line_escape = True
            line_escape_ticks += 1

        cmd = out.cmd
        own_pose = wm.own_pose(now_s)
        if own_pose is not None and not out.allow_line_escape and out.state != PlannerState.LEAVE:
            cmd = guard.filter(cmd, now_s=now_s, own_pose=own_pose, red_cubes_xy=red_xy).cmd
        sim.step({name: cmd}, dt_s)

        if out.release_zone:
            zc.request_release(out.delivered_color)
        else:
            zc.update(want=out.want_zone)
        if zc.should_release():
            delivered, color = zc.pop_release()
            if sim.zone_holder == name:
                sim.zone_holder = ""
            if delivered and color == CubeColor.YELLOW.value:
                sim.delivered[color] += 1
        elif zc.should_request(now_s):
            zc.note_requested(now_s)
            if sim.zone_holder in ("", name):
                sim.zone_holder = name
                zc.update(occupant=name)

        if sim.delivered[CubeColor.YELLOW.value] >= 1:
            break

    assert saw_stopped is True
    assert saw_line_escape is True
    assert line_escape_ticks < 60
    assert sim.delivered[CubeColor.YELLOW.value] == 1


def test_should_exclude_vanishing_cube_after_bounded_recoveries_and_deliver_next() -> None:
    sim = _ArenaSim(
        robots={RobotName.FERB.value: Pose2D(0.24, 0.24, 0.0)},
        cubes=[
            [1, CubeColor.YELLOW, 0.46, 0.24],
            [2, CubeColor.YELLOW, 0.64, 0.36],
        ],
    )
    name = RobotName.FERB.value
    wm, _, guard, hb, zc, fsm = _make_agent(name)
    dt_s = 1.0 / CONTROL_RATE_HZ
    recover_entries = 0
    prev_state = PlannerState.IDLE
    vanish_count = 0

    for tick in range(1800):
        now_s = tick * dt_s
        # Repeatedly yank cube #1 away during PUSH to simulate a stuck/slipped cube.
        if prev_state == PlannerState.PUSH and fsm.target_cube_id == 1 and vanish_count < 3:
            sim.cubes[0][2] = 0.20
            sim.cubes[0][3] = 0.56
            vanish_count += 1

        world, sensors = sim.snapshot(now_s)
        wm.update_world(world)
        wm.update_sensors(sensors)
        hb.beat(now_s)
        zc.update(occupant=sim.zone_holder)

        out = fsm.step(
            wm,
            CycleInputs(
                now_s=now_s,
                dt_s=dt_s,
                line_detected=False,
                zone_granted=zc.is_granted(hb, now_s),
                zone_ready=zc.is_ready_to_enter(hb, now_s),
                delivery_slot_xy=select_free_delivery_slot(wm.all_cubes(now_s)),
            ),
        )
        if out.state == PlannerState.RECOVER and prev_state != PlannerState.RECOVER:
            recover_entries += 1
        prev_state = out.state

        sim.step({name: out.cmd}, dt_s)
        if out.release_zone:
            zc.request_release(out.delivered_color)
        else:
            zc.update(want=out.want_zone)
        if zc.should_release():
            delivered, color = zc.pop_release()
            if sim.zone_holder == name:
                sim.zone_holder = ""
            if delivered and color == CubeColor.YELLOW.value:
                sim.delivered[color] += 1
        elif zc.should_request(now_s):
            zc.note_requested(now_s)
            if sim.zone_holder in ("", name):
                sim.zone_holder = name
                zc.update(occupant=name)

        if sim.delivered[CubeColor.YELLOW.value] >= 1:
            break

    assert recover_entries >= 1
    assert recover_entries <= 3
    assert sim.delivered[CubeColor.YELLOW.value] == 1


def test_should_extract_cube_around_red_obstacle_using_two_stage_extract() -> None:
    sim = _PivotScoopSim(
        robots={RobotName.FERB.value: Pose2D(0.22, 0.31, 0.0)},
        cubes=[
            [1, CubeColor.YELLOW, 0.42, 0.31],
            [2, CubeColor.RED, 0.62, 0.31],
        ],
    )
    name = RobotName.FERB.value
    wm, _, guard, hb, zc, fsm = _make_agent(name)
    dt_s = 1.0 / CONTROL_RATE_HZ

    for tick in range(2200):
        now_s = tick * dt_s
        world, sensors = sim.snapshot(now_s)
        wm.update_world(world)
        wm.update_sensors(sensors)
        hb.beat(now_s)
        zc.update(occupant=sim.zone_holder)

        out = fsm.step(
            wm,
            CycleInputs(
                now_s=now_s,
                dt_s=dt_s,
                line_detected=False,
                zone_granted=zc.is_granted(hb, now_s),
                zone_ready=zc.is_ready_to_enter(hb, now_s),
                delivery_slot_xy=select_free_delivery_slot(wm.all_cubes(now_s)),
            ),
        )
        own_pose = wm.own_pose(now_s)
        assert own_pose is not None
        red_xy = tuple((c.x_m, c.y_m) for c in wm.cubes_by_color(CubeColor.RED, now_s))
        cmd = out.cmd
        if not out.allow_line_escape and out.state != PlannerState.LEAVE:
            cmd = guard.filter(cmd, now_s=now_s, own_pose=own_pose, red_cubes_xy=red_xy).cmd
        sim.step({name: cmd}, dt_s)
        if out.release_zone:
            zc.request_release(out.delivered_color)
        else:
            zc.update(want=out.want_zone)
        if zc.should_release():
            delivered, color = zc.pop_release()
            if sim.zone_holder == name:
                sim.zone_holder = ""
            if delivered and color == CubeColor.YELLOW.value:
                sim.delivered[color] += 1
        elif zc.should_request(now_s):
            zc.note_requested(now_s)
            if sim.zone_holder in ("", name):
                sim.zone_holder = name
                zc.update(occupant=name)

        if sim.delivered[CubeColor.YELLOW.value] >= 1:
            break

    assert sim.delivered[CubeColor.YELLOW.value] == 1


def test_should_return_to_safe_anchor_and_resume_when_robot_leaves_camera_fov() -> None:
    sim = _ArenaSim(
        robots={RobotName.FERB.value: Pose2D(0.24, 0.31, 0.0)},
        cubes=[[1, CubeColor.YELLOW, 0.56, 0.31]],
    )
    name = RobotName.FERB.value
    wm, _, guard, hb, zc, fsm = _make_agent(name)
    dt_s = 1.0 / CONTROL_RATE_HZ
    # Record a few valid interior samples, then move robot out of camera FOV (x < 0.08).
    for tick in range(5):
        now_s = tick * dt_s
        world, sensors = sim.snapshot(now_s)
        wm.update_world(world)
        wm.update_sensors(sensors)
        hb.beat(now_s)
        fsm.step(wm, CycleInputs(now_s=now_s, dt_s=dt_s, line_detected=False))
    sim.robots[name] = Pose2D(0.05, 0.31, 0.0)
    reappeared = False

    for tick in range(5, 1600):
        now_s = tick * dt_s
        world, sensors = sim.snapshot(now_s)
        if sim.robots[name].x_m < 0.08:
            world = WorldSnapshot(world.received_at_s, world.cubes, ())
        else:
            reappeared = True
        wm.update_world(world)
        wm.update_sensors(sensors)
        hb.beat(now_s)
        zc.update(occupant=sim.zone_holder)

        out = fsm.step(
            wm,
            CycleInputs(
                now_s=now_s,
                dt_s=dt_s,
                line_detected=False,
                zone_granted=zc.is_granted(hb, now_s),
                zone_ready=zc.is_ready_to_enter(hb, now_s),
                delivery_slot_xy=select_free_delivery_slot(wm.all_cubes(now_s)),
            ),
        )
        cmd = out.cmd
        own_pose = wm.own_pose(now_s)
        if own_pose is not None and not out.allow_line_escape and out.state != PlannerState.LEAVE:
            cmd = guard.filter(cmd, now_s=now_s, own_pose=own_pose, red_cubes_xy=()).cmd
        sim.step({name: cmd}, dt_s)
        if out.release_zone:
            zc.request_release(out.delivered_color)
        else:
            zc.update(want=out.want_zone)
        if zc.should_release():
            delivered, color = zc.pop_release()
            if sim.zone_holder == name:
                sim.zone_holder = ""
            if delivered and color == CubeColor.YELLOW.value:
                sim.delivered[color] += 1
        elif zc.should_request(now_s):
            zc.note_requested(now_s)
            if sim.zone_holder in ("", name):
                sim.zone_holder = name
                zc.update(occupant=name)

        if sim.delivered[CubeColor.YELLOW.value] >= 1:
            break

    assert reappeared is True
    assert sim.delivered[CubeColor.YELLOW.value] == 1


def test_should_not_oscillate_when_border_cube_causes_repeated_pose_loss() -> None:
    sim = _ArenaSim(
        robots={RobotName.FERB.value: Pose2D(0.24, 0.31, 0.0)},
        cubes=[[1, CubeColor.YELLOW, 0.21, 0.31]],
    )
    name = RobotName.FERB.value
    wm, _, _, hb, _, fsm = _make_agent(name)
    dt_s = 1.0 / CONTROL_RATE_HZ
    recover_times_s: list[float] = []
    was_recover = False

    for tick in range(1200):
        now_s = tick * dt_s
        world, sensors = sim.snapshot(now_s)
        if sim.robots[name].x_m < 0.12:
            world = WorldSnapshot(world.received_at_s, world.cubes, ())
        wm.update_world(world)
        wm.update_sensors(sensors)
        hb.beat(now_s)

        out = fsm.step(wm, CycleInputs(now_s=now_s, dt_s=dt_s, line_detected=False))
        is_blind = fsm.pose_recovery_phase.value == "blind_return"
        if is_blind and not was_recover:
            recover_times_s.append(now_s)
        was_recover = is_blind
        sim.step({name: out.cmd}, dt_s)

    max_in_20s = max(
        (
            sum(1 for t in recover_times_s if start <= t <= start + 20.0)
            for start in recover_times_s
        ),
        default=0,
    )
    assert max_in_20s <= 2


def test_should_never_rotate_in_protected_zone_or_sweep_delivered_cubes_during_retreat() -> None:
    # Needs the side wings: a wingless scoop loses any cube during the lane strafe.
    sim = _PivotScoopSim(
        robots={
            RobotName.PHINEAS.value: Pose2D(0.22, 0.50, 0.0),
            RobotName.FERB.value: Pose2D(0.22, 0.20, 0.0),
        },
        cubes=[
            [1, CubeColor.BLUE, 0.46, 0.46],
            [2, CubeColor.BLUE, 0.68, 0.50],
            [3, CubeColor.YELLOW, 0.46, 0.24],
            [4, CubeColor.YELLOW, 0.68, 0.20],
            [99, CubeColor.BLUE, 1.245, 0.310],
        ],
    )
    names = (RobotName.PHINEAS.value, RobotName.FERB.value)
    agents = {n: _make_agent(n) for n in names}
    plans: dict[str, PlanSnapshot | None] = {n: None for n in names}
    prev_states: dict[str, PlannerState | None] = {n: None for n in names}
    entered_zone_ids: set[int] = {99}
    dt_s = 1.0 / CONTROL_RATE_HZ

    for tick in range(3200):
        now_s = tick * dt_s
        world, sensors = sim.snapshot(now_s)
        cmds: dict[str, VelocityCmd] = {}

        for name in names:
            peer_name = RobotName.FERB.value if name == "phineas" else RobotName.PHINEAS.value
            wm, coord, guard, hb, zc, fsm = agents[name]
            wm.update_world(world)
            wm.update_sensors(sensors)
            hb.beat(now_s)
            zc.update(occupant=sim.zone_holder)

            own_pose = wm.own_pose(now_s)
            assert own_pose is not None
            c_dec = coord.evaluate(
                own_pose,
                wm.peer_pose(now_s),
                own_state=fsm.state,
                now_s=now_s,
                red_cubes_xy=(),
                peer_plan=plans[peer_name],
                zone_occupant=sim.zone_holder,
            )
            out = fsm.step(
                wm,
                CycleInputs(
                    now_s=now_s,
                    dt_s=dt_s,
                    line_detected=False,
                    peer_plan=plans[peer_name],
                    zone_granted=zc.is_granted(hb, now_s),
                    zone_ready=zc.is_ready_to_enter(hb, now_s),
                    delivery_slot_xy=select_free_delivery_slot(wm.all_cubes(now_s)),
                    traffic_must_wait=c_dec.must_wait,
                    traffic_evasion_cmd=c_dec.evasion_cmd,
                ),
            )
            if prev_states[name] == PlannerState.LEAVE and out.state == PlannerState.IDLE:
                assert own_pose.x_m <= DEFAULT_LEAVE_CLEAR_X_M
            prev_states[name] = out.state
            plans[name] = out.plan

            cmd = out.cmd
            if not out.allow_line_escape and out.state != PlannerState.LEAVE:
                cmd = guard.filter(
                    cmd,
                    now_s=now_s,
                    own_pose=own_pose,
                    red_cubes_xy=(),
                    ignore_zone=(out.state == PlannerState.DELIVER and zc.is_granted(hb, now_s)),
                ).cmd
            if not out.allow_line_escape:
                cmd = guard_zone_rotation(cmd, own_pose)
                cmd = limit_reverse_near_border(cmd, own_pose)

            if is_scoop_in_protected_zone(own_pose):
                assert abs(cmd.wz_radps) <= POINT_EPSILON_M
            cmds[name] = cmd

            if out.release_zone:
                zc.request_release(out.delivered_color)
            else:
                zc.update(want=out.want_zone)

            if zc.should_release():
                delivered, color = zc.pop_release()
                if sim.zone_holder == name:
                    sim.zone_holder = ""
                if delivered and color in sim.delivered:
                    for cube in sim.cubes:
                        if is_cube_in_delivery_zone((cube[2], cube[3])) and cube[0] != 99:
                            sim.delivered[cube[1].value] += 1
                    sim.cubes = [
                        cube
                        for cube in sim.cubes
                        if cube[0] == 99 or not is_cube_in_delivery_zone((cube[2], cube[3]))
                    ]
                    entered_zone_ids = {99}
            elif zc.should_request(now_s):
                zc.note_requested(now_s)
                if sim.zone_holder in ("", name):
                    sim.zone_holder = name
                    zc.update(occupant=name)

        sim.step(cmds, dt_s)
        for cube in sim.cubes:
            if is_cube_in_delivery_zone((cube[2], cube[3])):
                entered_zone_ids.add(cube[0])
            else:
                assert cube[0] not in entered_zone_ids

        if (
            sim.delivered[CubeColor.BLUE.value] >= 2
            and sim.delivered[CubeColor.YELLOW.value] >= 2
            and sim.zone_holder == ""
        ):
            break

    assert sim.delivered[CubeColor.BLUE.value] == 2
    assert sim.delivered[CubeColor.YELLOW.value] == 2
    assert 99 in entered_zone_ids


def test_should_capture_pivot_and_deliver_left_border_cube_keeping_rear_visible() -> None:
    class _PivotScoopSim(_ArenaSim):
        def step(self, cmds: dict[str, VelocityCmd], dt_s: float) -> None:
            for rname, rcmd in cmds.items():
                p = self.robots[rname]
                ct, st = math.cos(p.theta_rad), math.sin(p.theta_rad)
                nx = p.x_m + (rcmd.vx_mps * ct - rcmd.vy_mps * st) * dt_s
                ny = p.y_m + (rcmd.vx_mps * st + rcmd.vy_mps * ct) * dt_s
                nt = wrap_angle(p.theta_rad + rcmd.wz_radps * dt_s)
                self.robots[rname] = Pose2D(nx, ny, nt)
                if rcmd.vx_mps >= 0.0:
                    nct, nst = math.cos(nt), math.sin(nt)
                    for cube in self.cubes:
                        dx, dy = cube[2] - nx, cube[3] - ny
                        ahead = nct * dx + nst * dy
                        lat = -nst * dx + nct * dy
                        if 0.04 <= ahead <= 0.110 and abs(lat) <= 0.065:
                            lat_c = max(-0.025, min(0.025, lat))
                            cube[2] = nx + 0.095 * nct - lat_c * nst
                            cube[3] = ny + 0.095 * nst + lat_c * nct

    sim = _PivotScoopSim(
        robots={RobotName.FERB.value: Pose2D(0.28, 0.16, 0.0)},
        cubes=[[1, CubeColor.YELLOW, 0.24, 0.35]],
    )
    name = RobotName.FERB.value
    wm, _, guard, hb, zc, fsm = _make_agent(name)
    dt_s = 1.0 / CONTROL_RATE_HZ
    saw_pivot = False
    min_rear_x_m = math.inf

    for tick in range(2000):
        now_s = tick * dt_s
        world, sensors = sim.snapshot(now_s)
        wm.update_world(world)
        wm.update_sensors(sensors)
        hb.beat(now_s)
        zc.update(occupant=sim.zone_holder)

        pose = sim.robots[name]
        rear_x_m = pose.x_m - ROBOT_REAR_REACH_M * math.cos(pose.theta_rad)
        min_rear_x_m = min(min_rear_x_m, rear_x_m)

        out = fsm.step(
            wm,
            CycleInputs(
                now_s=now_s,
                dt_s=dt_s,
                line_detected=False,
                zone_granted=zc.is_granted(hb, now_s),
                zone_ready=zc.is_ready_to_enter(hb, now_s),
                delivery_slot_xy=select_free_delivery_slot(wm.all_cubes(now_s)),
            ),
        )
        if out.state == PlannerState.PIVOT_ALIGN:
            saw_pivot = True
        cmd = guard.filter(
            out.cmd,
            now_s=now_s,
            own_pose=pose,
            red_cubes_xy=(),
            ignore_zone=(out.state == PlannerState.DELIVER and zc.is_granted(hb, now_s)),
        ).cmd
        if not out.allow_line_escape:
            cmd = guard_zone_rotation(cmd, pose)
            cmd = limit_reverse_near_border(cmd, pose)
        sim.step({name: cmd}, dt_s)
        if out.release_zone:
            zc.request_release(out.delivered_color)
        else:
            zc.update(want=out.want_zone)
        if zc.should_release():
            delivered, color = zc.pop_release()
            if sim.zone_holder == name:
                sim.zone_holder = ""
            if delivered and color == CubeColor.YELLOW.value:
                sim.delivered[color] += 1
        elif zc.should_request(now_s):
            zc.note_requested(now_s)
            if sim.zone_holder in ("", name):
                sim.zone_holder = name
                zc.update(occupant=name)
        if sim.delivered[CubeColor.YELLOW.value] >= 1:
            break

    assert saw_pivot is True
    assert min_rear_x_m >= REAR_VISIBILITY_MARGIN_M
    assert sim.delivered[CubeColor.YELLOW.value] == 1


class _PivotScoopSim(_ArenaSim):
    """Simulator variant modeling scoop side-wings during carry motion."""

    def step(self, cmds: dict[str, VelocityCmd], dt_s: float) -> None:
        for rname, rcmd in cmds.items():
            p = self.robots[rname]
            ct, st = math.cos(p.theta_rad), math.sin(p.theta_rad)
            nx = p.x_m + (rcmd.vx_mps * ct - rcmd.vy_mps * st) * dt_s
            ny = p.y_m + (rcmd.vx_mps * st + rcmd.vy_mps * ct) * dt_s
            nt = wrap_angle(p.theta_rad + rcmd.wz_radps * dt_s)
            self.robots[rname] = Pose2D(nx, ny, nt)
            nct, nst = math.cos(nt), math.sin(nt)
            if rcmd.vx_mps > 0.0:
                for cube in self.cubes:
                    dx, dy = cube[2] - nx, cube[3] - ny
                    ahead = nct * dx + nst * dy
                    lat = -nst * dx + nct * dy
                    if 0.04 <= ahead <= 0.110 and abs(lat) <= 0.065:
                        lat_c = max(-0.025, min(0.025, lat))
                        cube[2] = nx + 0.095 * nct - lat_c * nst
                        cube[3] = ny + 0.095 * nst + lat_c * nct
            elif abs(rcmd.vy_mps) > 0.0 or abs(rcmd.wz_radps) > 0.0:
                for cube in self.cubes:
                    dx, dy = cube[2] - p.x_m, cube[3] - p.y_m
                    ahead = ct * dx + st * dy
                    lat = -st * dx + ct * dy
                    is_turning_away = (
                        abs(rcmd.vy_mps) <= POINT_EPSILON_M and rcmd.wz_radps * lat <= 0.0
                    )
                    if cube[1] == CubeColor.RED and is_turning_away:
                        continue
                    if 0.06 <= ahead <= 0.120 and abs(lat) <= 0.055:
                        cube[2] = nx + ahead * nct - lat * nst
                        cube[3] = ny + ahead * nst + lat * nct


def test_should_capture_extract_and_deliver_cubes_along_left_top_and_bottom_borders() -> None:
    sim = _PivotScoopSim(
        robots={RobotName.FERB.value: Pose2D(0.40, 0.35, 0.0)},
        cubes=[
            [1, CubeColor.YELLOW, 0.08, 0.35],
            [2, CubeColor.YELLOW, 0.42, 0.62],
            [3, CubeColor.YELLOW, 0.42, 0.08],
        ],
    )
    name = RobotName.FERB.value
    wm, _, guard, hb, zc, fsm = _make_agent(name)
    dt_s = 1.0 / CONTROL_RATE_HZ

    for tick in range(4200):
        now_s = tick * dt_s
        world, sensors = sim.snapshot(now_s)
        wm.update_world(world)
        wm.update_sensors(sensors)
        hb.beat(now_s)
        zc.update(occupant=sim.zone_holder)

        pose = sim.robots[name]
        assert min_border_gap_m(pose) > 0.0
        out = fsm.step(
            wm,
            CycleInputs(
                now_s=now_s,
                dt_s=dt_s,
                line_detected=False,
                zone_granted=zc.is_granted(hb, now_s),
                zone_ready=zc.is_ready_to_enter(hb, now_s),
                delivery_slot_xy=select_free_delivery_slot(wm.all_cubes(now_s)),
            ),
        )
        cmd = out.cmd
        if not out.allow_line_escape and out.state != PlannerState.LEAVE:
            cmd = guard.filter(
                cmd,
                now_s=now_s,
                own_pose=pose,
                red_cubes_xy=(),
                ignore_zone=(out.state == PlannerState.DELIVER and zc.is_granted(hb, now_s)),
            ).cmd
        if not out.allow_line_escape:
            cmd = guard_zone_rotation(cmd, pose)
            cmd = limit_reverse_near_border(cmd, pose)
            cmd = guard_arena_footprint(cmd, pose)
        sim.step({name: cmd}, dt_s)

        if out.release_zone:
            zc.request_release(out.delivered_color)
        else:
            zc.update(want=out.want_zone)
        if zc.should_release():
            delivered, color = zc.pop_release()
            if sim.zone_holder == name:
                sim.zone_holder = ""
            if delivered and color == CubeColor.YELLOW.value:
                sim.delivered[color] += 1
                sim.cubes = [c for c in sim.cubes if not is_cube_in_delivery_zone((c[2], c[3]))]
        elif zc.should_request(now_s):
            zc.note_requested(now_s)
            if sim.zone_holder in ("", name):
                sim.zone_holder = name
                zc.update(occupant=name)

        if sim.delivered[CubeColor.YELLOW.value] >= 3:
            break

    assert sim.delivered[CubeColor.YELLOW.value] == 3


def test_should_satisfy_four_global_invariants_in_two_robot_full_pipeline_match() -> None:
    sim = _PivotScoopSim(
        robots={
            RobotName.PHINEAS.value: Pose2D(0.24, 0.50, 0.0),
            RobotName.FERB.value: Pose2D(0.24, 0.20, 0.0),
        },
        cubes=[
            [1, CubeColor.BLUE, 0.56, 0.46],
            [2, CubeColor.BLUE, 0.44, 0.60],
            [3, CubeColor.YELLOW, 0.56, 0.24],
            [4, CubeColor.YELLOW, 0.09, 0.24],
            [5, CubeColor.RED, 0.38, 0.35],
            [6, CubeColor.RED, 0.82, 0.56],
        ],
    )
    names = (RobotName.PHINEAS.value, RobotName.FERB.value)
    agents = {n: _make_agent(n) for n in names}
    plans: dict[str, PlanSnapshot | None] = {n: None for n in names}
    peer_guards = {n: PeerFootprintGuard() for n in names}
    min_red_gap_m = math.inf
    min_robot_gap_m = math.inf
    dt_s = 1.0 / CONTROL_RATE_HZ

    for tick in range(4200):
        now_s = tick * dt_s
        world, sensors = sim.snapshot(now_s)
        min_robot_gap_m = min(
            min_robot_gap_m,
            peer_footprint_gap_m(*(sim.robots[name] for name in names)),
        )
        cmds: dict[str, VelocityCmd] = {}

        for name in names:
            peer_name = RobotName.FERB.value if name == "phineas" else RobotName.PHINEAS.value
            wm, coord, guard, hb, zc, fsm = agents[name]
            wm.update_world(world)
            wm.update_sensors(sensors)
            hb.beat(now_s)
            zc.update(occupant=sim.zone_holder)

            own_pose = wm.own_pose(now_s)
            assert own_pose is not None
            assert min_border_gap_m(own_pose) > 0.0

            red_xy = tuple((c.x_m, c.y_m) for c in wm.cubes_by_color(CubeColor.RED, now_s))
            min_red_gap_m = min(
                min_red_gap_m,
                red_footprint_gap_m(own_pose, red_xy, geometry=MODEL_GEOMETRY),
            )

            c_dec = coord.evaluate(
                own_pose,
                wm.peer_pose(now_s),
                own_state=fsm.state,
                now_s=now_s,
                red_cubes_xy=red_xy,
                peer_plan=plans[peer_name],
                zone_occupant=sim.zone_holder,
            )
            out = fsm.step(
                wm,
                CycleInputs(
                    now_s=now_s,
                    dt_s=dt_s,
                    line_detected=False,
                    peer_plan=plans[peer_name],
                    zone_granted=zc.is_granted(hb, now_s),
                    zone_ready=zc.is_ready_to_enter(hb, now_s),
                    delivery_slot_xy=select_free_delivery_slot(wm.all_cubes(now_s)),
                    traffic_must_wait=c_dec.must_wait,
                    traffic_evasion_cmd=c_dec.evasion_cmd,
                ),
            )
            plans[name] = out.plan
            cmd = out.cmd
            if not out.allow_line_escape and out.state != PlannerState.LEAVE:
                cmd = guard.filter(
                    cmd,
                    now_s=now_s,
                    own_pose=own_pose,
                    red_cubes_xy=red_xy,
                    ignore_zone=(out.state == PlannerState.DELIVER and zc.is_granted(hb, now_s)),
                ).cmd
            if not out.allow_line_escape:
                cmd = guard_zone_rotation(cmd, own_pose)
                cmd = limit_reverse_near_border(cmd, own_pose)
                cmd = guard_arena_footprint(cmd, own_pose)
            peer_decision = peer_guards[name].filter(
                cmd,
                now_s=now_s,
                own_pose=own_pose,
                peer_pose=wm.peer_pose(now_s),
                own_state=out.state,
                red_cubes_xy=red_xy,
                can_step_away=not out.allow_line_escape,
            )
            if peer_decision is not None:
                cmd = peer_decision.cmd

            if is_scoop_in_protected_zone(own_pose):
                assert abs(cmd.wz_radps) <= POINT_EPSILON_M
            cmds[name] = cmd

            if out.release_zone:
                zc.request_release(out.delivered_color)
            else:
                zc.update(want=out.want_zone)
            if zc.should_release():
                delivered, color = zc.pop_release()
                if sim.zone_holder == name:
                    sim.zone_holder = ""
                if delivered and color in sim.delivered:
                    for cube in sim.cubes:
                        if is_cube_in_delivery_zone((cube[2], cube[3])):
                            sim.delivered[cube[1].value] += 1
                    sim.cubes = [c for c in sim.cubes if not is_cube_in_delivery_zone((c[2], c[3]))]
            elif zc.should_request(now_s):
                zc.note_requested(now_s)
                if sim.zone_holder in ("", name):
                    sim.zone_holder = name
                    zc.update(occupant=name)

        sim.step(cmds, dt_s)
        remaining_targets = [c for c in sim.cubes if c[1] != CubeColor.RED]
        if not remaining_targets and sim.zone_holder == "":
            break

    assert sim.delivered[CubeColor.BLUE.value] == 2
    assert sim.delivered[CubeColor.YELLOW.value] == 2
    assert min_red_gap_m > -MAX_RED_OVERLAP_M
    assert min_robot_gap_m > 0.0


def test_should_deliver_same_committed_cube_despite_contact_occlusion_and_noise() -> None:
    sim = _PivotScoopSim(
        robots={RobotName.FERB.value: Pose2D(0.22, 0.31, 0.0)},
        cubes=[
            [10, CubeColor.YELLOW, 0.56, 0.31],
            [11, CubeColor.YELLOW, 0.32, 0.52],
        ],
    )
    wm, coord, guard, hb, zc, fsm = _make_agent(RobotName.FERB.value)
    dt_s = 1.0 / CONTROL_RATE_HZ
    occlusion_start_s: float | None = None
    committed_id: int | None = None
    switched_after_push = False

    for tick in range(1800):
        now_s = tick * dt_s
        world, sensors = sim.snapshot(now_s)
        pose = sim.robots[RobotName.FERB.value]
        # Inject realistic overhead pose jitter (+-0.015 m, +-0.08 rad) while approaching.
        jitter_x = 0.012 if tick % 2 == 0 else -0.012
        jitter_y = 0.010 if tick % 3 == 0 else -0.010
        jitter_t = 0.06 if tick % 2 == 0 else -0.06
        noisy_robots = (
            RobotObservation(
                RobotName.FERB.value,
                pose.x_m + jitter_x,
                pose.y_m + jitter_y,
                wrap_angle(pose.theta_rad + jitter_t),
                0.95,
            ),
        )
        cube_10 = next((c for c in sim.cubes if c[0] == 10), None)
        front_det = None
        if cube_10 is not None and math.hypot(cube_10[2] - pose.x_m, cube_10[3] - pose.y_m) < 0.16:
            if occlusion_start_s is None:
                occlusion_start_s = now_s
        is_occluded = occlusion_start_s is not None and 0.0 <= (now_s - occlusion_start_s) < 1.0
        visible_cubes = tuple(c for c in world.cubes if not (is_occluded and c.cube_id == 10))
        if is_occluded and cube_10 is not None:
            front_det = FrontCubeDetection(is_visible=True, lateral_error_norm=0.0, area_ratio=0.07)

        wm.update_world(WorldSnapshot(now_s, visible_cubes, noisy_robots))
        wm.update_sensors(sensors)
        hb.beat(now_s)
        zc.update(occupant=sim.zone_holder)

        own_pose = wm.own_pose(now_s)
        assert own_pose is not None
        out = fsm.step(
            wm,
            CycleInputs(
                now_s=now_s,
                dt_s=dt_s,
                line_detected=False,
                zone_granted=zc.is_granted(hb, now_s),
                zone_ready=zc.is_ready_to_enter(hb, now_s),
                delivery_slot_xy=select_free_delivery_slot(wm.all_cubes(now_s)),
                front_cube=front_det,
            ),
        )
        if out.state == PlannerState.PUSH and committed_id is None:
            committed_id = out.plan.target_cube_id
        if (
            committed_id is not None
            and out.plan.target_cube_id not in (0, committed_id)
            and sim.delivered[CubeColor.YELLOW.value] == 0
        ):
            switched_after_push = True

        cmd = guard_arena_footprint(limit_reverse_near_border(out.cmd, own_pose), own_pose)
        sim.step({RobotName.FERB.value: cmd}, dt_s)
        if out.release_zone:
            zc.request_release(out.delivered_color)
        else:
            zc.update(want=out.want_zone)
        if zc.should_release():
            delivered, _ = zc.pop_release()
            sim.zone_holder = ""
            if delivered:
                for cube in sim.cubes:
                    if is_cube_in_delivery_zone((cube[2], cube[3])):
                        sim.delivered[cube[1].value] += 1
                sim.cubes = [c for c in sim.cubes if not is_cube_in_delivery_zone((c[2], c[3]))]
                break
        elif zc.should_request(now_s):
            zc.note_requested(now_s)
            sim.zone_holder = RobotName.FERB.value
            zc.update(occupant=RobotName.FERB.value)

    assert committed_id == 10
    assert switched_after_push is False
    assert sim.delivered[CubeColor.YELLOW.value] == 1


def test_should_escape_physical_black_tape_via_hal_guard_and_watchdog_without_crossing() -> None:
    clock_now_s = 0.0

    def _clock() -> float:
        return clock_now_s

    arena = ArenaMapConfig(
        border_stop_m=MEASURED_BORDER_STOP_M,
        geometry=measured_geometry_for(RobotName.FERB.value),
    )
    motors = FakeMotors(MotorHardwareConfig(driver=MotorDriverType.FAKE, max_duty_ratio=1.0))
    sensor = FakeLineSensor(LineSensorConfig(confirm_reads=1, black_mv=900))
    guard = HalGuard(
        motors,
        sensor,
        HalGuardConfig(watchdog_timeout_s=HAL_WATCHDOG_TIMEOUT_S),
    )
    watchdog = HalWatchdog(
        guard,
        period_s=HAL_LINE_POLL_PERIOD_S,
        clock=_clock,
        poll_line=True,
    )
    wm = WorldModel(WorldModelConfig(RobotName.FERB.value, RobotName.PHINEAS.value))
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.FERB.value))
    pose = Pose2D(1.01, 0.16, 0.0)
    cubes = (CubeObservation(21, CubeColor.YELLOW, 0.55, 0.35, 0.95),)
    dt_s = 1.0 / CONTROL_RATE_HZ
    substeps = int(round(dt_s / HAL_LINE_POLL_PERIOD_S))
    tape_trigger_m = 0.022
    tape_clear_m = 0.026
    seen_line_latch = False
    resumed_after_escape = False
    min_gap_m = math.inf
    applied_cmd = ZERO_VELOCITY_CMD

    # Simulate physical approach into right border black tape outside [0.27, 0.44].
    for tick in range(160):
        clock_now_s = tick * dt_s
        wm.update_world(
            WorldSnapshot(
                clock_now_s,
                cubes,
                (RobotObservation(RobotName.FERB.value, pose.x_m, pose.y_m, pose.theta_rad, 0.95),),
            )
        )
        line_trip = guard.consume_line_state()
        if tick < 20 and not seen_line_latch:
            # Simulates an unguarded fast surge before the next planner/guard cycle.
            cmd = VelocityCmd(0.22, 0.0, 0.0)
            allow_escape = False
        else:
            out = fsm.step(
                wm,
                CycleInputs(
                    now_s=clock_now_s,
                    dt_s=dt_s,
                    line_detected=line_trip,
                ),
            )
            cmd = out.cmd
            allow_escape = out.allow_line_escape
            if (
                seen_line_latch
                and not guard.line_latched
                and out.state == PlannerState.GO_TO_APPROACH
            ):
                resumed_after_escape = True
                break

        status = guard.drive(
            cmd,
            now_s=clock_now_s,
            allow_line_escape=allow_escape,
            own_pose=pose,
            arena_config=arena,
        )
        if status.mode == RobotMode.STOPPED_LINE:
            seen_line_latch = True
        if status.mode == RobotMode.STOPPED_LINE and not allow_escape:
            blocked = guard.drive(
                VelocityCmd(0.0, 0.0, 0.6),
                now_s=clock_now_s,
                allow_line_escape=True,
                own_pose=pose,
                arena_config=arena,
            )
            assert all(duty == 0.0 for duty in motors.duties.values())
            assert blocked.mode == RobotMode.STOPPED_LINE

        for _ in range(substeps):
            clock_now_s += HAL_LINE_POLL_PERIOD_S
            is_moving = any(duty != 0.0 for duty in motors.duties.values())
            applied_cmd = guard.last_motion_cmd if is_moving else ZERO_VELOCITY_CMD
            cos_t = math.cos(pose.theta_rad)
            sin_t = math.sin(pose.theta_rad)
            pose = Pose2D(
                pose.x_m
                + (applied_cmd.vx_mps * cos_t - applied_cmd.vy_mps * sin_t)
                * HAL_LINE_POLL_PERIOD_S,
                pose.y_m
                + (applied_cmd.vx_mps * sin_t + applied_cmd.vy_mps * cos_t)
                * HAL_LINE_POLL_PERIOD_S,
                wrap_angle(pose.theta_rad + applied_cmd.wz_radps * HAL_LINE_POLL_PERIOD_S),
            )
            gap_m = min_border_gap_m(pose, allow_zone_notch=False, config=arena)
            min_gap_m = min(min_gap_m, gap_m)
            if gap_m <= tape_trigger_m:
                sensor.set_reading(do_value=1, ao_counts=3000)
            elif gap_m >= tape_clear_m:
                sensor.set_reading(do_value=0, ao_counts=140)
            watchdog.check_once()

    assert seen_line_latch is True
    assert resumed_after_escape is True
    assert min_gap_m > 0.0
