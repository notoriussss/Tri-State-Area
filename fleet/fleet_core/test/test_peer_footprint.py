"""Checks simultaneous peer approach and retained occupancy across marker loss."""

from fleet_core.constants import RobotName
from fleet_core.footprint import is_peer_motion_safe
from fleet_core.state_machine import (
    CollectorStateMachine,
    CycleInputs,
    default_state_machine_config,
)
from fleet_core.types import ZERO_VELOCITY_CMD, Pose2D, RobotObservation, VelocityCmd, WorldSnapshot
from fleet_core.world_model import WorldModel, WorldModelConfig


def test_should_reject_simultaneous_closing_even_if_peer_is_not_at_own_endpoint():
    assert not is_peer_motion_safe(
        Pose2D(0.2, 0.35, 0),
        VelocityCmd(0.16, 0, 0),
        0.5,
        peer_pose=Pose2D(0.5, 0.35, 0),
        peer_age_s=0,
        peer_max_speed_mps=0.16,
    )


def test_should_reject_peer_crossing_between_clear_endpoints():
    assert not is_peer_motion_safe(
        Pose2D(0.2, 0.35, 0),
        VelocityCmd(1, 0, 0),
        0.6,
        peer_pose=Pose2D(0.5, 0.35, 0),
        peer_age_s=0,
        peer_max_speed_mps=0,
    )


def test_should_allow_separating_recovery_when_peer_is_proven_stationary():
    assert is_peer_motion_safe(
        Pose2D(0.5, 0.35, 0),
        VelocityCmd(-0.1, 0, 0),
        0.05,
        peer_pose=Pose2D(0.73, 0.35, 0),
        peer_age_s=0,
        peer_max_speed_mps=0,
    )


def test_should_reject_uncertain_old_peer_occupancy():
    assert not is_peer_motion_safe(
        Pose2D(0.5, 0.35, 0),
        VelocityCmd(0.1, 0, 0),
        0.05,
        peer_pose=Pose2D(0.9, 0.35, 0),
        peer_age_s=1,
        peer_max_speed_mps=0.24,
    )


def test_should_retain_observed_peer_occupancy_after_marker_dropout():
    model = WorldModel(WorldModelConfig(robot_name=RobotName.PHINEAS, peer_name=RobotName.FERB))
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.PHINEAS))
    model.update_world(
        WorldSnapshot(
            1,
            (),
            (
                RobotObservation(RobotName.PHINEAS, 0.5, 0.35, 0, 1),
                RobotObservation(RobotName.FERB, 0.9, 0.35, 0, 1),
            ),
        )
    )
    fsm.step(model, CycleInputs(now_s=1, dt_s=0.05, line_detected=False, traffic_must_wait=True))
    fsm.step(model, CycleInputs(now_s=1.2, dt_s=0.05, line_detected=False, traffic_must_wait=True))
    assert fsm._last_peer_received_s == 1.0
    model.update_world(
        WorldSnapshot(2, (), (RobotObservation(RobotName.PHINEAS, 0.5, 0.35, 0, 1),))
    )
    result = fsm.step(
        model,
        CycleInputs(
            now_s=2, dt_s=0.05, line_detected=False, traffic_evasion_cmd=VelocityCmd(0.1, 0, 0)
        ),
    )
    assert result.cmd == ZERO_VELOCITY_CMD
    assert fsm._last_peer_received_s == 1.0


def test_should_reject_separating_centers_that_enter_rectangular_chassis_overlap():
    assert not is_peer_motion_safe(
        Pose2D(0.69, 0.45, 0),
        VelocityCmd(-0.1, 0.2, 0),
        0.05,
        peer_pose=Pose2D(0.5, 0.35, 0),
        peer_age_s=0,
        peer_max_speed_mps=0,
    )
