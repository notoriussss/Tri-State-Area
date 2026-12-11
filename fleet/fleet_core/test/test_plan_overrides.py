"""Keeps published plan revisions consistent with accepted traffic overrides."""

import pytest
from fleet_core.constants import PlannerState, RobotName
from fleet_core.state_machine import (
    CollectorStateMachine,
    CycleInputs,
    default_state_machine_config,
)
from fleet_core.types import ZERO_VELOCITY_CMD, RobotObservation, VelocityCmd, WorldSnapshot
from fleet_core.world_model import WorldModel, WorldModelConfig


def _scene(x_m: float = 0.5) -> WorldModel:
    name = RobotName.PHINEAS.value
    world = WorldModel(WorldModelConfig(robot_name=name, peer_name=RobotName.FERB.value))
    world.update_world(
        WorldSnapshot(
            received_at_s=1.0,
            cubes=(),
            robots=(RobotObservation(name, x_m, 0.35, 0.0, 1.0),),
        )
    )
    return world


@pytest.mark.parametrize("state", [PlannerState.PARKED, PlannerState.PUSH])
def test_should_publish_current_evasion_instead_of_stale_mission_path(state: PlannerState) -> None:
    machine = CollectorStateMachine(default_state_machine_config(RobotName.PHINEAS.value))
    machine._state = state
    machine._last_path = ((0.2, 0.2),)

    output = machine.step(
        _scene(),
        CycleInputs(
            now_s=1.0,
            dt_s=0.05,
            line_detected=False,
            traffic_evasion_cmd=VelocityCmd(0.1, 0.0, 0.0),
        ),
    )

    assert output.cmd.vx_mps > 0.0
    assert output.plan.path == ((0.5, 0.35), (0.505, 0.35))
    assert output.plan.target_pose.x_m == pytest.approx(0.505)


def test_should_publish_hold_when_safety_rejects_evasion() -> None:
    machine = CollectorStateMachine(default_state_machine_config(RobotName.PHINEAS.value))

    output = machine.step(
        _scene(x_m=0.1),
        CycleInputs(
            now_s=1.0,
            dt_s=0.05,
            line_detected=False,
            traffic_evasion_cmd=VelocityCmd(-0.2, 0.0, 0.0),
        ),
    )

    assert output.cmd == ZERO_VELOCITY_CMD
    assert output.plan.path == ((0.1, 0.35),)
    assert output.plan.target_pose.x_m == pytest.approx(0.1)
