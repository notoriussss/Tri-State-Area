"""Closed-loop 2-robot and unit tests for the 2D arena simulator."""

from dataclasses import replace

import pytest
from fleet_core.constants import (
    ARENA_WIDTH_M,
    CONTROL_RATE_HZ,
    DEFAULT_ENABLED_OUTER_EXCURSION_M,
    ZONE_MAX_Y_M,
    ZONE_MIN_Y_M,
    CubeColor,
    PlannerState,
    PoseSource,
    RobotName,
    VirtualSensorEvent,
)
from fleet_core.mission import is_cube_in_delivery_zone
from fleet_core.navigation import (
    NavigationConfig,
    is_rear_clear_for_camera,
)
from fleet_core.state_machine import (
    CollectorStateMachine,
    CycleInputs,
    StateMachineConfig,
    default_state_machine_config,
)
from fleet_core.traffic import (
    TrafficConfig,
    TrafficCoordinator,
)
from fleet_core.types import (
    ZERO_VELOCITY_CMD,
    PlanSnapshot,
    Pose2D,
    ScoopGeometry,
    VelocityCmd,
    WorldSnapshot,
)
from fleet_core.world_model import (
    WorldModel,
    WorldModelConfig,
)
from fleet_core.zone_client import (
    ZoneClient,
    ZoneHeartbeat,
    select_free_delivery_slot,
)
from sim_core.arena_sim import (
    ArenaSimulator,
    MockPerryArbiter,
    SimCube,
)


def _build_agent(
    robot_name: str,
    peer_name: str,
) -> tuple[WorldModel, TrafficCoordinator, ZoneHeartbeat, ZoneClient, CollectorStateMachine]:
    world_model = WorldModel(
        WorldModelConfig(
            robot_name=robot_name,
            peer_name=peer_name,
        )
    )
    traffic = TrafficCoordinator(TrafficConfig(robot_name=robot_name))
    heartbeat = ZoneHeartbeat()
    zone_client = ZoneClient(robot_name)
    fsm = CollectorStateMachine(default_state_machine_config(robot_name))
    return world_model, traffic, heartbeat, zone_client, fsm


def test_should_enforce_exclusive_lease_and_expiry_when_using_mock_perry() -> None:
    arbiter = MockPerryArbiter(lease_duration_s=60.0)

    g1, h1, _ = arbiter.request_zone(RobotName.PHINEAS.value, now_s=1.0)
    g2, h2, _ = arbiter.request_zone(RobotName.FERB.value, now_s=10.0)
    ok_rel, total = arbiter.release_zone(
        RobotName.PHINEAS.value,
        delivered=True,
        color=CubeColor.BLUE.value,
    )
    g3, h3, _ = arbiter.request_zone(RobotName.FERB.value, now_s=15.0)
    expired_holder = arbiter.occupant(now_s=80.0)

    assert g1 is True
    assert h1 == RobotName.PHINEAS.value
    assert g2 is False
    assert h2 == RobotName.PHINEAS.value
    assert ok_rel is True
    assert total == 1
    assert g3 is True
    assert h3 == RobotName.FERB.value
    assert expired_holder == ""


def test_should_detect_black_tape_on_borders_but_not_in_delivery_notch() -> None:
    sim = ArenaSimulator(
        robots={
            RobotName.PHINEAS.value: Pose2D(x_m=1.18, y_m=0.35, theta_rad=0.0),
            RobotName.FERB.value: Pose2D(x_m=0.05, y_m=0.35, theta_rad=3.14159),
        },
        cubes=[],
    )

    phineas_in_notch = sim.is_on_black_line(RobotName.PHINEAS.value)
    ferb_on_left_tape = sim.is_on_black_line(RobotName.FERB.value)

    assert phineas_in_notch is False
    assert ferb_on_left_tape is True


def _step_dual_agents(
    *,
    sim: ArenaSimulator,
    arbiter: MockPerryArbiter,
    agents: dict[
        str,
        tuple[WorldModel, TrafficCoordinator, ZoneHeartbeat, ZoneClient, CollectorStateMachine],
    ],
    plans: dict[str, PlanSnapshot | None],
    last_cmds: dict[str, VelocityCmd],
    now_s: float,
    dt_s: float,
) -> None:
    """Runs one synchronous sensor-plan-step tick for both simulated robots."""
    world, sensors = sim.snapshot(now_s)
    occupant = arbiter.occupant(now_s)
    next_cmds: dict[str, VelocityCmd] = {}

    for name, (wm, traffic, hb, zc, fsm) in agents.items():
        peer_name = (
            RobotName.FERB.value if name == RobotName.PHINEAS.value else RobotName.PHINEAS.value
        )
        wm.update_world(world)
        wm.update_sensors(sensors)
        hb.beat(now_s)
        zc.update(occupant=occupant, gate_closed=arbiter.gate_closed)

        own_pose = wm.own_pose(now_s)
        red_positions = tuple(
            (cube.x_m, cube.y_m) for cube in wm.cubes_by_color(CubeColor.RED, now_s)
        )
        assert own_pose is not None
        decision = traffic.evaluate(
            own_pose,
            wm.peer_pose(now_s),
            own_state=fsm.state,
            red_positions=red_positions,
            now_s=now_s,
            own_cmd=last_cmds[name],
            peer_plan=plans[peer_name],
            overhead_alert=wm.has_virtual_event(VirtualSensorEvent.NEAR_ROBOT.value, now_s),
        )
        out = fsm.step(
            wm,
            CycleInputs(
                now_s=now_s,
                dt_s=dt_s,
                line_detected=sim.is_on_black_line(name),
                peer_plan=plans[peer_name],
                zone_granted=zc.is_granted(hb, now_s),
                zone_ready=zc.is_ready_to_enter(hb, now_s),
                delivery_slot_xy=select_free_delivery_slot(wm.all_cubes(now_s)),
                traffic_must_wait=decision.must_wait,
                traffic_evasion_cmd=decision.evasion_cmd,
            ),
        )
        plans[name] = out.plan
        next_cmds[name] = out.cmd
        last_cmds[name] = out.cmd

        if out.release_zone:
            zc.request_release(out.delivered_color)
        else:
            zc.update(want=out.want_zone)

        if zc.should_release():
            delivered, color = zc.pop_release()
            arbiter.release_zone(name, delivered=delivered, color=color)
        elif zc.should_request(now_s):
            zc.note_requested(now_s)
            granted, holder, _ = arbiter.request_zone(name, now_s)
            zc.update(occupant=name if granted else holder)

    sim.step(next_cmds, dt_s)


def test_should_deliver_blue_and_yellow_cubes_without_collision_or_red_delivery() -> None:
    sim = ArenaSimulator(
        robots={
            RobotName.PHINEAS.value: Pose2D(x_m=0.22, y_m=0.50, theta_rad=0.0),
            RobotName.FERB.value: Pose2D(x_m=0.22, y_m=0.20, theta_rad=0.0),
        },
        cubes=[
            SimCube(1, CubeColor.BLUE, 0.52, 0.48),
            SimCube(2, CubeColor.YELLOW, 0.52, 0.22),
            SimCube(3, CubeColor.RED, 0.45, 0.35),
        ],
    )
    arbiter = MockPerryArbiter()
    agents = {
        RobotName.PHINEAS.value: _build_agent(RobotName.PHINEAS.value, RobotName.FERB.value),
        RobotName.FERB.value: _build_agent(RobotName.FERB.value, RobotName.PHINEAS.value),
    }
    plans: dict[str, PlanSnapshot | None] = {
        RobotName.PHINEAS.value: None,
        RobotName.FERB.value: None,
    }
    last_cmds: dict[str, VelocityCmd] = {
        RobotName.PHINEAS.value: ZERO_VELOCITY_CMD,
        RobotName.FERB.value: ZERO_VELOCITY_CMD,
    }

    dt_s = 1.0 / CONTROL_RATE_HZ
    max_steps = 900

    for step_idx in range(max_steps):
        _step_dual_agents(
            sim=sim,
            arbiter=arbiter,
            agents=agents,
            plans=plans,
            last_cmds=last_cmds,
            now_s=step_idx * dt_s,
            dt_s=dt_s,
        )
        both_parked = (
            agents[RobotName.PHINEAS.value][4].state == PlannerState.PARKED
            and agents[RobotName.FERB.value][4].state == PlannerState.PARKED
        )
        if both_parked and arbiter.delivered_total >= 2:
            break

    final_world, _ = sim.snapshot(max_steps * dt_s)
    red_cube = next(cube for cube in final_world.cubes if cube.color == CubeColor.RED)

    assert arbiter.delivered_counts[CubeColor.BLUE.value] == 1
    assert arbiter.delivered_counts[CubeColor.YELLOW.value] == 1
    assert arbiter.delivered_counts[CubeColor.RED.value] == 0
    assert is_cube_in_delivery_zone(red_cube) is False
    assert sim.min_robot_distance_m > 0.16
    assert pytest.approx(arbiter.delivered_total) == 2


def test_should_deliver_three_yellow_cubes_in_a_row_without_recover_after_deliver() -> None:
    queued_cubes = [
        SimCube(2, CubeColor.YELLOW, 0.52, 0.35),
        SimCube(3, CubeColor.YELLOW, 0.45, 0.46),
    ]
    sim = ArenaSimulator(
        robots={
            RobotName.FERB.value: Pose2D(x_m=0.18, y_m=0.19, theta_rad=0.0),
        },
        cubes=[
            SimCube(1, CubeColor.YELLOW, 0.42, 0.22),
        ],
    )
    arbiter = MockPerryArbiter()
    wm, _traffic, hb, zc, fsm = _build_agent(
        RobotName.FERB.value,
        RobotName.PHINEAS.value,
    )
    dt_s = 1.0 / CONTROL_RATE_HZ
    entered_recover_in_deliver = False

    for step_idx in range(2000):
        now_s = step_idx * dt_s
        world, sensors = sim.snapshot(now_s)
        wm.update_world(world)
        wm.update_sensors(sensors)
        hb.beat(now_s)
        zc.update(occupant=arbiter.occupant(now_s), gate_closed=arbiter.gate_closed)

        prev_state = fsm.state
        out = fsm.step(
            wm,
            CycleInputs(
                now_s=now_s,
                dt_s=dt_s,
                line_detected=sim.is_on_black_line(RobotName.FERB.value),
                zone_granted=zc.is_granted(hb, now_s),
                zone_ready=zc.is_ready_to_enter(hb, now_s),
                delivery_slot_xy=select_free_delivery_slot(wm.all_cubes(now_s)),
            ),
        )
        if prev_state == PlannerState.DELIVER and out.state == PlannerState.RECOVER:
            entered_recover_in_deliver = True

        if out.release_zone:
            zc.request_release(out.delivered_color)
        else:
            zc.update(want=out.want_zone)

        if zc.should_release():
            delivered, color = zc.pop_release()
            arbiter.release_zone(RobotName.FERB.value, delivered=delivered, color=color)
            if queued_cubes:
                sim.cubes.append(queued_cubes.pop(0))
        elif zc.should_request(now_s):
            zc.note_requested(now_s)
            granted, holder, _ = arbiter.request_zone(RobotName.FERB.value, now_s)
            zc.update(occupant=RobotName.FERB.value if granted else holder)

        sim.step({RobotName.FERB.value: out.cmd}, dt_s)
        if fsm.state == PlannerState.PARKED and arbiter.delivered_total >= 3:
            break

    assert arbiter.delivered_counts[CubeColor.YELLOW.value] == 3
    assert entered_recover_in_deliver is False
    assert fsm.state == PlannerState.PARKED


def test_should_collect_border_cube_using_mental_model_when_outside_fov() -> None:
    sim = ArenaSimulator(
        robots={
            RobotName.FERB.value: Pose2D(x_m=0.35, y_m=0.25, theta_rad=0.0),
        },
        cubes=[
            SimCube(1, CubeColor.YELLOW, 0.60, 0.04),
        ],
    )
    arbiter = MockPerryArbiter()
    wm, _traffic, hb, zc, _ = _build_agent(
        RobotName.FERB.value,
        RobotName.PHINEAS.value,
    )
    base = default_state_machine_config(RobotName.FERB.value)
    nav_cfg = NavigationConfig(outer_excursion_m=DEFAULT_ENABLED_OUTER_EXCURSION_M)
    fsm = CollectorStateMachine(
        StateMachineConfig(
            mission=replace(base.mission, navigation=nav_cfg),
            navigation=nav_cfg,
            allow_border_crossing=True,
        )
    )
    dt_s = 1.0 / CONTROL_RATE_HZ
    saw_predicted = False
    never_invaded_right = True

    for step_idx in range(1500):
        now_s = step_idx * dt_s
        world, sensors = sim.snapshot(now_s)
        visible_robots = tuple(
            r for r in world.robots if is_rear_clear_for_camera(Pose2D(r.x_m, r.y_m, r.theta_rad))
        )
        wm.update_world(
            WorldSnapshot(
                received_at_s=world.received_at_s,
                cubes=world.cubes,
                robots=visible_robots,
            )
        )
        wm.update_sensors(sensors)
        hb.beat(now_s)
        zc.update(occupant=arbiter.occupant(now_s), gate_closed=arbiter.gate_closed)

        out = fsm.step(
            wm,
            CycleInputs(
                now_s=now_s,
                dt_s=dt_s,
                line_detected=sim.is_on_black_line(RobotName.FERB.value),
                zone_granted=zc.is_granted(hb, now_s),
                zone_ready=zc.is_ready_to_enter(hb, now_s),
                delivery_slot_xy=select_free_delivery_slot(wm.all_cubes(now_s)),
            ),
        )
        if out.pose_source == PoseSource.PREDICTED:
            saw_predicted = True

        pose = sim.robots[RobotName.FERB.value]
        is_outside_zone_y = not (ZONE_MIN_Y_M <= pose.y_m <= ZONE_MAX_Y_M)
        if pose.x_m > ARENA_WIDTH_M - 0.11 and is_outside_zone_y:
            never_invaded_right = False

        if out.release_zone:
            zc.request_release(out.delivered_color)
        else:
            zc.update(want=out.want_zone)

        if zc.should_release():
            delivered, color = zc.pop_release()
            arbiter.release_zone(RobotName.FERB.value, delivered=delivered, color=color)
        elif zc.should_request(now_s):
            zc.note_requested(now_s)
            granted, holder, _ = arbiter.request_zone(RobotName.FERB.value, now_s)
            zc.update(occupant=RobotName.FERB.value if granted else holder)

        sim.step({RobotName.FERB.value: out.cmd}, dt_s)
        if fsm.state == PlannerState.PARKED and arbiter.delivered_total >= 1:
            break

    assert saw_predicted is True
    assert never_invaded_right is True
    assert arbiter.delivered_counts[CubeColor.YELLOW.value] == 1


def test_should_collect_cube_via_contact_and_pivot_when_robot_starts_opposite_zone() -> None:
    sim = ArenaSimulator(
        robots={
            RobotName.FERB.value: Pose2D(x_m=0.88, y_m=0.35, theta_rad=3.14159),
        },
        cubes=[
            SimCube(1, CubeColor.YELLOW, 0.50, 0.35),
            SimCube(2, CubeColor.RED, 0.36, 0.35),
        ],
    )
    arbiter = MockPerryArbiter()
    wm, _traffic, hb, zc, fsm = _build_agent(
        RobotName.FERB.value,
        RobotName.PHINEAS.value,
    )
    dt_s = 1.0 / CONTROL_RATE_HZ
    saw_pivot_spin = False

    for step_idx in range(1000):
        now_s = step_idx * dt_s
        world, sensors = sim.snapshot(now_s)
        wm.update_world(world)
        wm.update_sensors(sensors)
        hb.beat(now_s)
        zc.update(occupant=arbiter.occupant(now_s), gate_closed=arbiter.gate_closed)

        out = fsm.step(
            wm,
            CycleInputs(
                now_s=now_s,
                dt_s=dt_s,
                line_detected=sim.is_on_black_line(RobotName.FERB.value),
                zone_granted=zc.is_granted(hb, now_s),
                zone_ready=zc.is_ready_to_enter(hb, now_s),
                delivery_slot_xy=select_free_delivery_slot(wm.all_cubes(now_s)),
            ),
        )
        if out.state == PlannerState.PUSH and abs(out.cmd.wz_radps) > 0.2:
            saw_pivot_spin = True

        if out.release_zone:
            zc.request_release(out.delivered_color)
        else:
            zc.update(want=out.want_zone)

        if zc.should_release():
            delivered, color = zc.pop_release()
            arbiter.release_zone(RobotName.FERB.value, delivered=delivered, color=color)
        elif zc.should_request(now_s):
            zc.note_requested(now_s)
            granted, holder, _ = arbiter.request_zone(RobotName.FERB.value, now_s)
            zc.update(occupant=RobotName.FERB.value if granted else holder)

        sim.step({RobotName.FERB.value: out.cmd}, dt_s)
        if fsm.state == PlannerState.PARKED and arbiter.delivered_total >= 1:
            break

    red_cube = next(c for c in sim.cubes if c.color == CubeColor.RED)
    assert saw_pivot_spin is True
    assert arbiter.delivered_counts[CubeColor.YELLOW.value] == 1
    assert abs(red_cube.x_m - 0.36) < 1e-6
    assert abs(red_cube.y_m - 0.35) < 1e-6


def test_should_push_cube_according_to_each_robots_configured_scoop_size() -> None:
    long_scoop = ScoopGeometry(
        base_x_m=0.093,
        tip_x_m=0.19,
        base_half_width_m=0.08,
        tip_half_width_m=0.095,
    )
    short_scoop = ScoopGeometry(
        base_x_m=0.093,
        tip_x_m=0.12,
        base_half_width_m=0.07,
        tip_half_width_m=0.075,
    )
    sim = ArenaSimulator(
        robots={
            RobotName.PHINEAS.value: Pose2D(x_m=0.30, y_m=0.50, theta_rad=0.0),
            RobotName.FERB.value: Pose2D(x_m=0.30, y_m=0.20, theta_rad=0.0),
        },
        cubes=[
            SimCube(1, CubeColor.BLUE, 0.48, 0.50),
            SimCube(2, CubeColor.YELLOW, 0.48, 0.20),
        ],
        robot_scoops={
            RobotName.PHINEAS.value: long_scoop,
            RobotName.FERB.value: short_scoop,
        },
    )

    sim.step(
        {
            RobotName.PHINEAS.value: VelocityCmd(vx_mps=0.10, vy_mps=0.0, wz_radps=0.0),
            RobotName.FERB.value: VelocityCmd(vx_mps=0.10, vy_mps=0.0, wz_radps=0.0),
        },
        dt_s=0.1,
    )

    blue_cube = next(c for c in sim.cubes if c.cube_id == 1)
    yellow_cube = next(c for c in sim.cubes if c.cube_id == 2)
    assert blue_cube.x_m != pytest.approx(0.48)
    assert yellow_cube.x_m == pytest.approx(0.48)


def test_should_keep_positive_ellipse_clearance_when_robots_pass_in_parallel_lanes() -> None:
    phineas_scoop = ScoopGeometry(
        base_x_m=0.093,
        tip_x_m=0.155,
        base_half_width_m=0.072,
        tip_half_width_m=0.072,
    )
    ferb_scoop = ScoopGeometry(
        base_x_m=0.093,
        tip_x_m=0.117,
        base_half_width_m=0.066,
        tip_half_width_m=0.065,
    )
    sim = ArenaSimulator(
        robots={
            RobotName.PHINEAS.value: Pose2D(x_m=0.25, y_m=0.50, theta_rad=0.0),
            RobotName.FERB.value: Pose2D(x_m=0.75, y_m=0.18, theta_rad=3.14159),
        },
        cubes=[],
        robot_scoops={
            RobotName.PHINEAS.value: phineas_scoop,
            RobotName.FERB.value: ferb_scoop,
        },
    )

    for _ in range(30):
        sim.step(
            {
                RobotName.PHINEAS.value: VelocityCmd(vx_mps=0.15, vy_mps=0.0, wz_radps=0.0),
                RobotName.FERB.value: VelocityCmd(vx_mps=0.15, vy_mps=0.0, wz_radps=0.0),
            },
            dt_s=0.1,
        )

    assert sim.min_ellipse_clearance_m > 0.05
