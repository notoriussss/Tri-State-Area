"""Separates bounded source delay from local receipt freshness."""

from dataclasses import replace

import pytest
from fleet_core.constants import CubeColor, RobotName
from fleet_core.perception_envelope import PerceptionEnvelopeConfig
from fleet_core.state_machine import (
    CollectorStateMachine,
    CycleInputs,
    default_state_machine_config,
)
from fleet_core.types import (
    ZERO_VELOCITY_CMD,
    CubeObservation,
    RobotObservation,
    VelocityCmd,
    WorldSnapshot,
)
from fleet_core.world_model import WorldModel, WorldModelConfig


@pytest.mark.parametrize("invalid", [-0.1, float("nan"), float("inf")])
@pytest.mark.parametrize(
    "field", ["source_latency_bound_s", "position_error_bound_m", "heading_error_bound_rad"]
)
def test_should_reject_invalid_perception_bounds(field: str, invalid: float) -> None:
    with pytest.raises(ValueError):
        PerceptionEnvelopeConfig(**{field: invalid})


def test_should_add_source_delay_and_position_error_to_local_age() -> None:
    envelope = PerceptionEnvelopeConfig(
        source_latency_bound_s=0.2,
        position_error_bound_m=0.01,
        heading_error_bound_rad=0.02,
    )

    position, heading = envelope.motion_uncertainty(
        receipt_age_s=0.05, max_linear_mps=0.16, max_angular_radps=0.9
    )

    assert position == pytest.approx(0.05)
    assert heading == pytest.approx(0.245)


@pytest.mark.parametrize("invalid", [-0.1, float("nan"), float("inf")])
@pytest.mark.parametrize("field", ["receipt_age_s", "max_linear_mps", "max_angular_radps"])
def test_should_reject_invalid_runtime_uncertainty_inputs(field: str, invalid: float) -> None:
    inputs = dict(receipt_age_s=0.05, max_linear_mps=0.16, max_angular_radps=0.9)
    inputs[field] = invalid
    with pytest.raises(ValueError):
        PerceptionEnvelopeConfig().motion_uncertainty(**inputs)


@pytest.mark.parametrize(
    "config,age,linear,angular",
    [
        (PerceptionEnvelopeConfig(source_latency_bound_s=1e308), 1e308, 0.0, 0.0),
        (PerceptionEnvelopeConfig(), 1e308, 1e308, 0.0),
        (PerceptionEnvelopeConfig(), 1e308, 0.0, 1e308),
        (PerceptionEnvelopeConfig(position_error_bound_m=1e308), 1.0, 1e308, 0.0),
    ],
)
def test_should_reject_uncertainty_overflow_from_finite_inputs(
    *, config: PerceptionEnvelopeConfig, age: float, linear: float, angular: float
) -> None:
    with pytest.raises(ValueError):
        config.motion_uncertainty(
            receipt_age_s=age, max_linear_mps=linear, max_angular_radps=angular
        )


@pytest.mark.parametrize("source_delay,expected_stop", [(0.0, False), (0.2, True)])
def test_should_bound_hidden_source_delay_despite_fresh_receipt(
    source_delay: float, expected_stop: bool
) -> None:
    name = RobotName.PHINEAS.value
    world = WorldModel(WorldModelConfig(robot_name=name, peer_name=RobotName.FERB.value))
    world.update_world(
        WorldSnapshot(
            received_at_s=1.0,
            cubes=(),
            robots=(RobotObservation(name, 0.5, 0.57, 0.0, 1.0),),
        )
    )
    config = replace(
        default_state_machine_config(name),
        perception=PerceptionEnvelopeConfig(source_latency_bound_s=source_delay),
    )
    machine = CollectorStateMachine(config)

    output = machine.step(
        world,
        CycleInputs(
            now_s=1.0,
            dt_s=0.05,
            line_detected=False,
            traffic_evasion_cmd=VelocityCmd(0.0, 0.1, 0.0),
        ),
    )

    assert (output.cmd == ZERO_VELOCITY_CMD) is expected_stop


def test_should_account_for_both_robot_and_obstacle_position_error() -> None:
    name = RobotName.PHINEAS.value
    world = WorldModel(WorldModelConfig(robot_name=name, peer_name=RobotName.FERB.value))
    world.update_world(
        WorldSnapshot(
            received_at_s=1.0,
            cubes=(CubeObservation(3, CubeColor.RED, 0.665, 0.35, 1.0),),
            robots=(RobotObservation(name, 0.5, 0.35, 0.0, 1.0),),
        )
    )
    config = replace(
        default_state_machine_config(name),
        perception=PerceptionEnvelopeConfig(position_error_bound_m=0.01),
    )

    output = CollectorStateMachine(config).step(
        world,
        CycleInputs(
            now_s=1.0,
            dt_s=0.05,
            line_detected=False,
            traffic_evasion_cmd=VelocityCmd(0.1, 0.0, 0.0),
        ),
    )

    assert output.cmd == ZERO_VELOCITY_CMD
