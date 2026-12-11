"""Preserves chassis yaw while strafing along intermediate free-transit segments."""

from fleet_core.constants import CubeColor, PlannerState, RobotName
from fleet_core.state_machine import (
    CollectorStateMachine,
    CycleInputs,
    default_state_machine_config,
)
from fleet_core.types import CubeObservation, RobotObservation, WorldSnapshot
from fleet_core.world_model import WorldModel, WorldModelConfig


def test_should_strafe_around_obstacle_without_turning_at_each_waypoint() -> None:
    name = RobotName.PHINEAS.value
    world = WorldModel(WorldModelConfig(robot_name=name, peer_name=RobotName.FERB.value))
    world.update_world(
        WorldSnapshot(
            received_at_s=1.0,
            cubes=(CubeObservation(1, CubeColor.RED, 0.5, 0.45, 1.0),),
            robots=(RobotObservation(name, 0.8, 0.4, 0.0, 1.0),),
        )
    )
    machine = CollectorStateMachine(default_state_machine_config(name))
    machine._state = PlannerState.PARKED

    output = machine.step(world, CycleInputs(now_s=1.0, dt_s=0.05, line_detected=False))

    assert len(output.plan.path) > 2
    assert abs(output.cmd.vx_mps) + abs(output.cmd.vy_mps) > 0.0
    assert output.cmd.wz_radps == 0.0
