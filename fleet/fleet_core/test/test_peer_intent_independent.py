"""Independently checks that soft hold intent never authorizes hard peer overlap."""

from dataclasses import replace

import pytest
from fleet_core.constants import PlannerState, RobotName
from fleet_core.peer_intent import advertises_empty_hold
from fleet_core.state_machine import (
    CollectorStateMachine,
    CycleInputs,
    default_state_machine_config,
)
from fleet_core.types import (
    ZERO_VELOCITY_CMD,
    PlanSnapshot,
    Pose2D,
    RobotObservation,
    VelocityCmd,
    WorldSnapshot,
)
from fleet_core.world_model import WorldModel, WorldModelConfig

OWN = RobotName.PHINEAS.value
PEER = RobotName.FERB.value
PEER_POSE = Pose2D(0.58, 0.35, 0.0)


def _plan() -> PlanSnapshot:
    return PlanSnapshot(PEER, PlannerState.WAIT, 0, PEER_POSE, ((0.58, 0.35),), 1.0)


@pytest.mark.parametrize(
    "updates",
    [
        {"received_at_s": 1.01},
        {"received_at_s": -1.0},
        {"path": ((float("nan"), 0.35),)},
        {"path": ((float("inf"), 0.35),)},
        {"path": ((0.58, 0.35), (0.9, 0.35))},
        {"target_pose": Pose2D(0.58, 0.35, 0.15)},
        {"target_cube_id": None},
        {"state": PlannerState.STOPPED},
    ],
)
def test_should_reject_ambiguous_or_inconsistent_hold(updates: dict) -> None:
    assert not advertises_empty_hold(PEER_POSE, replace(_plan(), **updates), 1.0, own_name=OWN)


def test_should_reject_hold_when_observed_peer_has_left_advertised_position() -> None:
    assert not advertises_empty_hold(Pose2D(0.62, 0.35, 0.0), _plan(), 1.0, own_name=OWN)


def test_should_block_closing_command_despite_valid_empty_hold_intent() -> None:
    assert advertises_empty_hold(PEER_POSE, _plan(), 1.0, own_name=OWN)
    world = WorldModel(WorldModelConfig(robot_name=OWN, peer_name=PEER))
    world.update_world(
        WorldSnapshot(
            1.0,
            (),
            (RobotObservation(OWN, 0.3, 0.35, 0, 1), RobotObservation(PEER, 0.58, 0.35, 0, 1)),
        )
    )
    machine = CollectorStateMachine(default_state_machine_config(OWN))
    result = machine.step(
        world,
        CycleInputs(
            1.0,
            0.05,
            False,
            peer_plan=_plan(),
            traffic_evasion_cmd=VelocityCmd(1.0, 0, 0),
        ),
    )
    assert result.cmd == ZERO_VELOCITY_CMD
    assert result.plan.path == ((0.3, 0.35),)
