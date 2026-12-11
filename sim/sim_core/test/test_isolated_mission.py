"""Checks v4 release-push acceptance and a historical baseline stale-pose regression."""

import pytest
from fleet_core.constants import (
    CONTROL_RATE_HZ,
    ZONE_GREEN_LINE_X_M,
    CubeColor,
    PlannerState,
    RobotName,
)
from fleet_core.state_machine import (
    CollectorStateMachine,
    CycleInputs,
    default_state_machine_config,
)
from fleet_core.traffic import TrafficConfig, TrafficCoordinator
from fleet_core.types import ZERO_VELOCITY_CMD, Pose2D
from fleet_core.world_model import WorldModel, WorldModelConfig
from fleet_core.zone_client import ZoneClient, ZoneHeartbeat, select_free_delivery_slot
from sim_core.arena_sim import ArenaSimulator, MockPerryArbiter, SimCube
from sim_core.audit_geometry import (
    chassis_corners,
    chassis_overlaps_cube,
    inside_arena,
    inside_delivery_zone,
)
from sim_core.audit_incidents import audit_step
from sim_core.contact_model import ContactModel


def _build_agent(
    robot_name: str,
    peer_name: str,
) -> tuple[WorldModel, TrafficCoordinator, ZoneHeartbeat, ZoneClient, CollectorStateMachine]:
    world_model = WorldModel(WorldModelConfig(robot_name=robot_name, peer_name=peer_name))
    traffic = TrafficCoordinator(TrafficConfig(robot_name=robot_name))
    heartbeat = ZoneHeartbeat()
    zone_client = ZoneClient(robot_name)
    fsm = CollectorStateMachine(default_state_machine_config(robot_name))
    return world_model, traffic, heartbeat, zone_client, fsm


@pytest.mark.parametrize(
    ("robot", "peer", "color", "robot_y_m", "cube_y_m"),
    [
        (RobotName.PHINEAS.value, RobotName.FERB.value, CubeColor.BLUE, 0.50, 0.48),
        (RobotName.FERB.value, RobotName.PHINEAS.value, CubeColor.YELLOW, 0.20, 0.22),
    ],
)
def test_should_deliver_exit_and_park_with_release_push_and_available_red_clearance(
    *,
    robot: str,
    peer: str,
    color: CubeColor,
    robot_y_m: float,
    cube_y_m: float,
) -> None:
    sim = ArenaSimulator(
        robots={robot: Pose2D(0.22, robot_y_m, 0.0)},
        cubes=[SimCube(1, color, 0.52, cube_y_m), SimCube(3, CubeColor.RED, 0.95, 0.10)],
        contact_model=ContactModel.RELEASE_PUSH,
    )
    arbiter = MockPerryArbiter()
    agent = _build_agent(robot, peer)

    verified_releases = _run_isolated(sim, arbiter, agent, robot=robot)

    assert arbiter.delivered_counts[color.value] == 1
    assert arbiter.delivered_counts[CubeColor.RED.value] == 0
    assert verified_releases == 1
    assert inside_delivery_zone((sim.cubes[0].x_m, sim.cubes[0].y_m))
    assert (sim.cubes[1].x_m, sim.cubes[1].y_m) == (0.95, 0.10)
    assert agent[4].state == PlannerState.PARKED


def _run_isolated(sim, arbiter, agent, *, robot: str, observation_stride: int = 1) -> int:
    wm, traffic, heartbeat, zone, fsm = agent
    dt_s = 1.0 / CONTROL_RATE_HZ
    last_command = ZERO_VELOCITY_CMD
    verified_releases = 0
    for step in range(1400):
        now_s = step * dt_s
        world, sensors = sim.snapshot(now_s)
        if step % observation_stride == 0:
            wm.update_world(world)
            wm.update_sensors(sensors)
        heartbeat.beat(now_s)
        zone.update(occupant=arbiter.occupant(now_s), gate_closed=arbiter.gate_closed)
        pose = wm.own_pose(now_s)
        assert pose is not None
        decision = traffic.evaluate(
            pose,
            None,
            own_state=fsm.state,
            red_positions=((0.95, 0.10),),
            now_s=now_s,
            own_cmd=last_command,
            peer_plan=None,
            overhead_alert=False,
        )
        out = fsm.step(
            wm,
            CycleInputs(
                now_s=now_s,
                dt_s=dt_s,
                line_detected=sim.is_on_black_line(robot),
                zone_granted=zone.is_granted(heartbeat, now_s),
                zone_ready=zone.is_ready_to_enter(heartbeat, now_s),
                delivery_slot_xy=select_free_delivery_slot(wm.all_cubes(now_s)),
                traffic_must_wait=decision.must_wait,
                traffic_evasion_cmd=decision.evasion_cmd,
            ),
        )
        last_command = out.cmd
        if out.release_zone:
            zone.request_release(out.delivered_color)
        else:
            zone.update(want=out.want_zone)
        if zone.should_release():
            delivered, color = zone.pop_release()
            accepted, _ = arbiter.release_zone(robot, delivered=delivered, color=color)
            if accepted and delivered:
                assert inside_delivery_zone((sim.cubes[0].x_m, sim.cubes[0].y_m))
                assert all(x < ZONE_GREEN_LINE_X_M for x, _ in chassis_corners(sim.robots[robot]))
                verified_releases += 1
        elif zone.should_request(now_s):
            zone.note_requested(now_s)
            granted, holder, _ = arbiter.request_zone(robot, now_s)
            zone.update(occupant=robot if granted else holder)
        sim.step({robot: out.cmd}, dt_s)
        assert all(inside_arena(corner) for corner in chassis_corners(sim.robots[robot]))
        assert not chassis_overlaps_cube(sim.robots[robot], (0.95, 0.10))
        if sim.contact_model != ContactModel.BASELINE:
            assert not audit_step(sim, target_ids={robot: 1})
    return verified_releases


def test_should_keep_chassis_inside_when_ten_hz_observations_repeat_between_control_ticks() -> None:
    robot = RobotName.PHINEAS.value
    sim = ArenaSimulator(
        robots={robot: Pose2D(0.2295810024014555, 0.499125965525837, 0.0381960130327343)},
        cubes=[
            SimCube(1, CubeColor.BLUE, 0.52, 0.48),
            SimCube(3, CubeColor.RED, 0.95, 0.10),
        ],
        # Preserve the original stale-observation reproducer, not delivery acceptance.
        contact_model=ContactModel.BASELINE,
    )
    arbiter = MockPerryArbiter()
    agent = _build_agent(robot, RobotName.FERB.value)

    _run_isolated(sim, arbiter, agent, robot=robot, observation_stride=2)
