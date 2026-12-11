"""Separates a fresh empty hold intent from a moving-peer soft alert region."""

from dataclasses import replace

import pytest
from fleet_core.constants import DEFAULT_PARK_LOWER_XY, PlannerState, RobotName
from fleet_core.state_machine import (
    CollectorStateMachine,
    CycleInputs,
    default_state_machine_config,
)
from fleet_core.traffic import TrafficConfig, TrafficCoordinator
from fleet_core.types import (
    ZERO_VELOCITY_CMD,
    PlanSnapshot,
    Pose2D,
    RobotObservation,
    WorldSnapshot,
)
from fleet_core.world_model import WorldModel, WorldModelConfig


def _hold(peer: Pose2D) -> PlanSnapshot:
    return PlanSnapshot(
        name=RobotName.PHINEAS.value,
        state=PlannerState.PARKED,
        target_cube_id=0,
        target_pose=peer,
        path=((peer.x_m, peer.y_m),),
        received_at_s=1.0,
    )


def test_should_allow_parking_route_when_peer_holds_outside_physical_clearance() -> None:
    own = Pose2D(0.899, 0.3098, 0.0)
    peer = Pose2D(0.25, 0.53, 0.08)
    name = RobotName.FERB.value
    world = WorldModel(WorldModelConfig(robot_name=name, peer_name=RobotName.PHINEAS.value))
    world.update_world(
        WorldSnapshot(
            received_at_s=1.0,
            cubes=(),
            robots=(
                RobotObservation(name, own.x_m, own.y_m, own.theta_rad, 1.0),
                RobotObservation(RobotName.PHINEAS.value, peer.x_m, peer.y_m, peer.theta_rad, 1.0),
            ),
        )
    )
    machine = CollectorStateMachine(default_state_machine_config(name))
    machine._state = PlannerState.PARKED

    output = machine.step(
        world, CycleInputs(now_s=1.0, dt_s=0.05, line_detected=False, peer_plan=_hold(peer))
    )

    assert output.cmd != ZERO_VELOCITY_CMD
    assert output.plan.path[-1] == DEFAULT_PARK_LOWER_XY


def test_should_not_evict_robot_from_route_due_only_to_empty_peer_hold_alert() -> None:
    peer = Pose2D(0.2, 0.17, 0.0)
    coordinator = TrafficCoordinator(TrafficConfig(robot_name=RobotName.FERB.value))

    decision = coordinator.evaluate(
        Pose2D(0.2, 0.48, 0.0),
        peer,
        own_state=PlannerState.GO_TO_APPROACH,
        red_positions=(),
        now_s=1.0,
        peer_plan=_hold(peer),
    )

    assert decision.must_wait is False
    assert decision.evasion_cmd is None


@pytest.mark.parametrize(
    "updates",
    [
        {"received_at_s": 0.0},
        {"target_cube_id": 1},
        {"target_pose": Pose2D(0.3, 0.17, 0.0)},
        {"name": RobotName.FERB.value},
        {"path": ()},
    ],
)
def test_should_keep_soft_alert_for_untrusted_hold_intent(updates: dict) -> None:
    peer = Pose2D(0.2, 0.17, 0.0)
    coordinator = TrafficCoordinator(TrafficConfig(robot_name=RobotName.FERB.value))

    decision = coordinator.evaluate(
        Pose2D(0.2, 0.48, 0.0),
        peer,
        own_state=PlannerState.GO_TO_APPROACH,
        red_positions=(),
        now_s=1.0,
        peer_plan=replace(_hold(peer), **updates),
    )

    assert decision.must_wait is True
