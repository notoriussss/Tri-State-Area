"""Stress & anti-loop closed-loop simulations for the full fleet_v3 stack.

Verifies that no logical loops, state oscillations, or deadlocks occur across:
1. Full 2-robot match (3 blue + 3 yellow + 2 red cubes + Perry arbiter).
2. Mid-mission camera occlusion (> 3 s pose_lost) and clean recovery.
3. Black-line sensor trigger during transit and 3-step LINE_ESCAPE recovery.
4. Repeated slipped cube during PUSH -> bounded RECOVER -> cube exclusion.
"""

import math

from fleet_v3_core.arena_map import is_cube_in_delivery_zone
from fleet_v3_core.constants import (
    CONTROL_RATE_HZ,
    CubeColor,
    PlannerState,
    RobotName,
    VirtualSensorEvent,
)
from fleet_v3_core.coordination import CoordinationConfig, PeerCoordinator
from fleet_v3_core.math_utils import wrap_angle
from fleet_v3_core.obstacle_guard import ObstacleGuard
from fleet_v3_core.state_machine import (
    CollectorStateMachine,
    CycleInputs,
    default_state_machine_config,
)
from fleet_v3_core.types import (
    CubeObservation,
    PlanSnapshot,
    Pose2D,
    RobotObservation,
    RobotSensors,
    VelocityCmd,
    VirtualSensorsSnapshot,
    WorldSnapshot,
)
from fleet_v3_core.world_model import WorldModel, WorldModelConfig
from fleet_v3_core.zone_client import (
    ZoneClient,
    ZoneHeartbeat,
    select_free_delivery_slot,
)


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
            self._push_scoop_cubes(self.robots[name])

    def _push_scoop_cubes(self, pose: Pose2D) -> None:
        ct, st = math.cos(pose.theta_rad), math.sin(pose.theta_rad)
        for cube in self.cubes:
            dx, dy = cube[2] - pose.x_m, cube[3] - pose.y_m
            ahead = ct * dx + st * dy
            lat = -st * dx + ct * dy
            if 0.04 <= ahead <= 0.125 and abs(lat) <= 0.065:
                cube[2] = pose.x_m + 0.125 * ct - lat * st
                cube[3] = pose.y_m + 0.125 * st + lat * ct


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
                    sim.cubes = [
                        c for c in sim.cubes if not is_cube_in_delivery_zone((c[2], c[3]))
                    ]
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
