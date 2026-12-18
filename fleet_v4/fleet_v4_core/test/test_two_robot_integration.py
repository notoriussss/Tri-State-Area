"""Closed-loop 2-robot integration test for the complete fleet_v4_core stack."""

import math

from fleet_v4_core.arena_map import is_cube_in_delivery_zone
from fleet_v4_core.constants import (
    CONTROL_RATE_HZ,
    CubeColor,
    PlannerState,
    RobotName,
    VirtualSensorEvent,
)
from fleet_v4_core.coordination import CoordinationConfig, PeerCoordinator
from fleet_v4_core.math_utils import wrap_angle
from fleet_v4_core.obstacle_guard import ObstacleGuard
from fleet_v4_core.state_machine import (
    CollectorStateMachine,
    CycleInputs,
    default_state_machine_config,
)
from fleet_v4_core.types import (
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


class _MiniSim:
    """Lightweight 2D arena simulator for testing Phineas + Ferb + Perry end-to-end."""

    def __init__(self) -> None:
        self.robots: dict[str, Pose2D] = {
            RobotName.PHINEAS.value: Pose2D(0.22, 0.50, 0.0),
            RobotName.FERB.value: Pose2D(0.22, 0.22, 0.0),
        }
        self.cubes: list[list] = [
            [1, CubeColor.BLUE, 0.62, 0.46],
            [2, CubeColor.YELLOW, 0.62, 0.24],
            [3, CubeColor.RED, 0.36, 0.35],
        ]
        self.zone_holder: str = ""
        self.delivered: dict[str, int] = {CubeColor.BLUE.value: 0, CubeColor.YELLOW.value: 0}

    def snapshot(self, now_s: float) -> tuple[WorldSnapshot, VirtualSensorsSnapshot]:
        cubes = tuple(CubeObservation(c[0], c[1], c[2], c[3], 0.95) for c in self.cubes)
        robots = tuple(
            RobotObservation(n, p.x_m, p.y_m, p.theta_rad, 0.95) for n, p in self.robots.items()
        )
        p1 = self.robots[RobotName.PHINEAS.value]
        p2 = self.robots[RobotName.FERB.value]
        rdist = math.hypot(p1.x_m - p2.x_m, p1.y_m - p2.y_m)
        in_zone = tuple(n for n, p in self.robots.items() if p.x_m > 1.02)
        per_robot = {}
        for name in self.robots:
            evs = (VirtualSensorEvent.NEAR_ROBOT.value,) if rdist < 0.34 else ()
            per_robot[name] = RobotSensors(name, 3, 0.20, evs)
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


def test_should_deliver_blue_and_yellow_cubes_with_two_coordinated_robots() -> None:
    sim = _MiniSim()
    names = (RobotName.PHINEAS.value, RobotName.FERB.value)
    agents = {
        n: (
            WorldModel(WorldModelConfig(n, RobotName.FERB.value if n == "phineas" else "phineas")),
            PeerCoordinator(CoordinationConfig(n)),
            ObstacleGuard(),
            ZoneHeartbeat(),
            ZoneClient(n),
            CollectorStateMachine(default_state_machine_config(n)),
        )
        for n in names
    }
    plans: dict[str, PlanSnapshot | None] = {n: None for n in names}
    min_robot_dist_m = math.inf
    min_red_dist_m = math.inf
    dt_s = 1.0 / CONTROL_RATE_HZ

    for tick in range(800):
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
            for rx, ry in red_xy:
                dist_red_m = math.hypot(own_pose.x_m - rx, own_pose.y_m - ry)
                min_red_dist_m = min(min_red_dist_m, dist_red_m)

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
                    sim.delivered[color] += 1
            elif zc.should_request(now_s):
                zc.note_requested(now_s)
                if sim.zone_holder in ("", name):
                    sim.zone_holder = name
                    zc.update(occupant=name)

        sim.step(cmds, dt_s)
        if sim.delivered[CubeColor.BLUE.value] >= 1 and sim.delivered[CubeColor.YELLOW.value] >= 1:
            break

    red_cube = sim.cubes[2]
    assert sim.delivered[CubeColor.BLUE.value] == 1
    assert sim.delivered[CubeColor.YELLOW.value] == 1
    assert not is_cube_in_delivery_zone((red_cube[2], red_cube[3]))
    assert min_robot_dist_m >= 0.16
    assert min_red_dist_m >= 0.11


def test_should_complete_three_consecutive_deliveries_avoiding_red_cubes() -> None:
    sim = _ScoopCarrySim()
    sim.robots = {RobotName.FERB.value: Pose2D(0.24, 0.24, 0.0)}
    sim.cubes = [
        [1, CubeColor.YELLOW, 0.68, 0.22],
        [2, CubeColor.YELLOW, 0.58, 0.44],
        [3, CubeColor.YELLOW, 0.48, 0.34],
        [4, CubeColor.RED, 0.24, 0.52],
        [5, CubeColor.RED, 0.78, 0.52],
    ]
    name = RobotName.FERB.value
    wm = WorldModel(WorldModelConfig(name, RobotName.PHINEAS.value))
    guard = ObstacleGuard()
    hb = ZoneHeartbeat()
    zc = ZoneClient(name)
    fsm = CollectorStateMachine(default_state_machine_config(name))
    dt_s = 1.0 / CONTROL_RATE_HZ

    for tick in range(2400):
        now_s = tick * dt_s
        cubes_obs = tuple(CubeObservation(c[0], c[1], c[2], c[3], 0.95) for c in sim.cubes)
        p = sim.robots[name]
        robots_obs = (RobotObservation(name, p.x_m, p.y_m, p.theta_rad, 0.95),)
        world = WorldSnapshot(now_s, cubes_obs, robots_obs)
        sensors = VirtualSensorsSnapshot(
            now_s,
            math.inf,
            (name,) if p.x_m > 1.02 else (),
            {name: RobotSensors(name, 3, 0.20, ())},
        )
        wm.update_world(world)
        wm.update_sensors(sensors)
        hb.beat(now_s)
        zc.update(occupant=sim.zone_holder)
        red_xy = tuple((c.x_m, c.y_m) for c in wm.cubes_by_color(CubeColor.RED, now_s))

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
            cmd = guard.filter(cmd, now_s=now_s, own_pose=p, red_cubes_xy=red_xy).cmd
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
    remaining_reds = [c for c in sim.cubes if c[1] == CubeColor.RED]
    assert len(remaining_reds) == 2


class _ScoopCarrySim(_MiniSim):
    """Simulator variant modeling front scoop side-wings that carry a cube during strafe."""

    def step(self, cmds: dict[str, VelocityCmd], dt_s: float) -> None:
        for name, cmd in cmds.items():
            p = self.robots[name]
            ct, st = math.cos(p.theta_rad), math.sin(p.theta_rad)
            nx = p.x_m + (cmd.vx_mps * ct - cmd.vy_mps * st) * dt_s
            ny = p.y_m + (cmd.vx_mps * st + cmd.vy_mps * ct) * dt_s
            nt = wrap_angle(p.theta_rad + cmd.wz_radps * dt_s)
            self.robots[name] = Pose2D(nx, ny, nt)
            if cmd.vx_mps >= 0.0:
                self._push_scoop_cubes(self.robots[name])

    def _push_scoop_cubes(self, pose: Pose2D) -> None:
        ct, st = math.cos(pose.theta_rad), math.sin(pose.theta_rad)
        for cube in self.cubes:
            dx, dy = cube[2] - pose.x_m, cube[3] - pose.y_m
            ahead = ct * dx + st * dy
            lat = -st * dx + ct * dy
            if 0.04 <= ahead <= 0.120 and abs(lat) <= 0.065:
                lat_clamped = max(-0.025, min(0.025, lat))
                cube[2] = pose.x_m + 0.095 * ct - lat_clamped * st
                cube[3] = pose.y_m + 0.095 * st + lat_clamped * ct


def test_should_deliver_diagonal_cubes_using_strafe_to_lane_without_collision() -> None:
    sim = _ScoopCarrySim()
    sim.robots = {
        RobotName.PHINEAS.value: Pose2D(0.24, 0.52, 0.0),
        RobotName.FERB.value: Pose2D(0.24, 0.18, 0.0),
    }
    sim.cubes = [
        [1, CubeColor.BLUE, 0.72, 0.53],
        [2, CubeColor.YELLOW, 0.56, 0.17],
    ]
    names = (RobotName.PHINEAS.value, RobotName.FERB.value)
    world_models = {
        RobotName.PHINEAS.value: WorldModel(
            WorldModelConfig(RobotName.PHINEAS.value, RobotName.FERB.value)
        ),
        RobotName.FERB.value: WorldModel(
            WorldModelConfig(RobotName.FERB.value, RobotName.PHINEAS.value)
        ),
    }
    coordinators = {
        n: PeerCoordinator(CoordinationConfig(robot_name=n))
        for n in names
    }
    guards = {n: ObstacleGuard() for n in names}
    heartbeats = {n: ZoneHeartbeat() for n in names}
    zone_clients = {n: ZoneClient(n) for n in names}
    fsms = {n: CollectorStateMachine(default_state_machine_config(n)) for n in names}
    plans: dict[str, PlanSnapshot | None] = {n: None for n in names}
    saw_strafe_align = False
    min_robot_dist_m = math.inf
    dt_s = 1.0 / CONTROL_RATE_HZ

    for tick in range(2000):
        now_s = tick * dt_s
        world, sensors = sim.snapshot(now_s)
        min_robot_dist_m = min(min_robot_dist_m, sensors.robot_distance_m)
        cmds: dict[str, VelocityCmd] = {}
        for name in names:
            peer_name = RobotName.FERB.value if name == "phineas" else RobotName.PHINEAS.value
            wm = world_models[name]
            wm.update_world(world)
            wm.update_sensors(sensors)
            heartbeats[name].beat(now_s)
            zone_clients[name].update(occupant=sim.zone_holder)
            own_pose = wm.own_pose(now_s)
            assert own_pose is not None
            c_dec = coordinators[name].evaluate(
                own_pose,
                wm.peer_pose(now_s),
                own_state=fsms[name].state,
                now_s=now_s,
                red_cubes_xy=(),
                peer_plan=plans[peer_name],
                zone_occupant=sim.zone_holder,
            )
            out = fsms[name].step(
                wm,
                CycleInputs(
                    now_s=now_s,
                    dt_s=dt_s,
                    line_detected=False,
                    peer_plan=plans[peer_name],
                    zone_granted=zone_clients[name].is_granted(heartbeats[name], now_s),
                    zone_ready=zone_clients[name].is_ready_to_enter(heartbeats[name], now_s),
                    delivery_slot_xy=select_free_delivery_slot(wm.all_cubes(now_s)),
                    traffic_must_wait=c_dec.must_wait,
                    traffic_evasion_cmd=c_dec.evasion_cmd,
                ),
            )
            if out.state == PlannerState.STRAFE_ALIGN:
                saw_strafe_align = True
            plans[name] = out.plan
            cmd = out.cmd
            if not out.allow_line_escape and out.state != PlannerState.LEAVE:
                cmd = guards[name].filter(
                    cmd,
                    now_s=now_s,
                    own_pose=own_pose,
                    red_cubes_xy=(),
                ).cmd
            cmds[name] = cmd
            if out.release_zone:
                zone_clients[name].request_release(out.delivered_color)
            else:
                zone_clients[name].update(want=out.want_zone)
            if zone_clients[name].should_release():
                delivered, color = zone_clients[name].pop_release()
                if sim.zone_holder == name:
                    sim.zone_holder = ""
                if delivered and color in sim.delivered:
                    sim.delivered[color] += 1
            elif zone_clients[name].should_request(now_s):
                zone_clients[name].note_requested(now_s)
                if sim.zone_holder in ("", name):
                    sim.zone_holder = name
                    zone_clients[name].update(occupant=name)

        sim.step(cmds, dt_s)
        if sim.delivered[CubeColor.BLUE.value] >= 1 and sim.delivered[CubeColor.YELLOW.value] >= 1:
            break

    assert saw_strafe_align is True
    assert sim.delivered[CubeColor.BLUE.value] == 1
    assert sim.delivered[CubeColor.YELLOW.value] == 1
    assert min_robot_dist_m >= 0.16


def test_should_clear_space_for_corner_trapped_peer_without_deadlock() -> None:
    from fleet_v4_core.constants import TrafficAction
    from fleet_v4_core.coordination import CoordinationConfig, PeerCoordinator

    phineas_pose = Pose2D(0.12, 0.13, 0.0)
    ferb_pose = Pose2D(0.36, 0.25, math.pi)
    red_cubes = ((0.12, 0.30), (0.30, 0.10))

    ferb_coord = PeerCoordinator(CoordinationConfig(robot_name=RobotName.FERB.value))
    phineas_coord = PeerCoordinator(CoordinationConfig(robot_name=RobotName.PHINEAS.value))
    dt_s = 1.0 / CONTROL_RATE_HZ
    saw_clear_action = False

    for tick in range(20):
        now_s = tick * dt_s
        ferb_dec = ferb_coord.evaluate(
            ferb_pose,
            phineas_pose,
            own_state=PlannerState.GO_TO_APPROACH,
            now_s=now_s,
            red_cubes_xy=red_cubes,
            own_goal_xy=(0.85, 0.55),
        )
        phineas_dec = phineas_coord.evaluate(
            phineas_pose,
            ferb_pose,
            own_state=PlannerState.GO_TO_APPROACH,
            now_s=now_s,
            red_cubes_xy=red_cubes,
        )
        if ferb_dec.action == TrafficAction.CLEAR_FOR_PEER and ferb_dec.evasion_cmd is not None:
            saw_clear_action = True
            cos_t = math.cos(ferb_pose.theta_rad)
            sin_t = math.sin(ferb_pose.theta_rad)
            vx_w = ferb_dec.evasion_cmd.vx_mps * cos_t - ferb_dec.evasion_cmd.vy_mps * sin_t
            vy_w = ferb_dec.evasion_cmd.vx_mps * sin_t + ferb_dec.evasion_cmd.vy_mps * cos_t
            ferb_pose = Pose2D(
                ferb_pose.x_m + vx_w * dt_s,
                ferb_pose.y_m + vy_w * dt_s,
                ferb_pose.theta_rad,
            )
            if tick == 0:
                assert phineas_dec.must_wait is True

    assert saw_clear_action is True
    assert math.hypot(ferb_pose.x_m - phineas_pose.x_m, ferb_pose.y_m - phineas_pose.y_m) > 0.27
