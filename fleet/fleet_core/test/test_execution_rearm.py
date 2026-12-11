"""Tests explicit operator-command rearm without any automatic recovery path."""

from dataclasses import replace

import pytest
from fleet_core.constants import CubeColor, PlannerState
from fleet_core.execution_rearm import RearmStatus
from fleet_core.state_machine import (
    CollectorStateMachine,
    CycleInputs,
    default_state_machine_config,
)
from fleet_core.types import (
    ZERO_VELOCITY_CMD,
    CubeObservation,
    Pose2D,
    RobotObservation,
    WorldSnapshot,
)
from fleet_core.world_model import WorldModel, WorldModelConfig

DEFAULT_POSE = Pose2D(0.75, 0.355, 0)
DEFAULT_CUBE = CubeObservation(1, CubeColor.BLUE, 0.861, 0.355, 1)


def scene(now=1.0, *, own=DEFAULT_POSE, cube=DEFAULT_CUBE):
    world = WorldModel(WorldModelConfig("phineas", "ferb"))
    world.update_world(
        WorldSnapshot(
            now,
            () if cube is None else (cube,),
            (RobotObservation("phineas", own.x_m, own.y_m, own.theta_rad, 1),),
        )
    )
    return world


def revoked(phase=PlannerState.DELIVER):
    fsm = CollectorStateMachine(default_state_machine_config("phineas"))
    fsm._state = phase
    fsm._target_cube_id = 1
    fsm._delivered_ok = phase == PlannerState.LEAVE
    fsm.invalidate_planning()
    return fsm


def inputs(now=1.0):
    return CycleInputs(
        now, 0.05, False, zone_granted=True, zone_ready=True, delivery_slot_xy=(1.205, 0.355)
    )


def test_should_rebuild_delivery_and_emit_zero_before_any_resumed_command():
    fsm = revoked()
    result = fsm.rearm_execution(scene(), inputs(), operator_request_id=1)
    assert result.status == RearmStatus.READY
    assert not fsm.execution_revoked
    assert fsm._centered_delivery is not None
    assert fsm._centered_delivery.started_s == 1
    first = fsm.step(scene(), inputs())
    assert first.cmd == ZERO_VELOCITY_CMD
    assert first.want_zone and not first.release_zone
    assert first.delivered_color is None
    second = fsm.step(scene(1.05), inputs(1.05))
    assert second.cmd != ZERO_VELOCITY_CMD


def test_should_reject_stale_pose_and_consume_operator_event_to_prevent_later_replay():
    fsm = revoked()
    assert fsm.rearm_execution(scene(0), inputs(1), operator_request_id=1).status == (
        RearmStatus.STALE_OBSERVATION
    )
    assert fsm.execution_revoked
    assert fsm.rearm_execution(scene(1), inputs(1), operator_request_id=1).status == (
        RearmStatus.REPLAYED_REQUEST
    )
    assert fsm.execution_revoked


@pytest.mark.parametrize("grant,ready", [(False, True), (True, False)])
def test_should_keep_latched_delivery_when_zone_context_is_not_live(grant, ready):
    fsm = revoked()
    result = fsm.rearm_execution(
        scene(), replace(inputs(), zone_granted=grant, zone_ready=ready), operator_request_id=1
    )
    assert result.status == RearmStatus.ZONE_UNAVAILABLE
    assert fsm.execution_revoked
    out = fsm.step(scene(), replace(inputs(), zone_granted=False))
    assert out.cmd == ZERO_VELOCITY_CMD
    assert out.want_zone and not out.release_zone


def test_should_reject_missing_or_changed_target_identity_without_reidentification():
    fsm = revoked()
    wrong = CubeObservation(2, CubeColor.BLUE, 0.861, 0.355, 1)
    result = fsm.rearm_execution(scene(cube=wrong), inputs(), operator_request_id=1)
    assert result.status == RearmStatus.MISSING_TARGET
    assert fsm.execution_revoked and fsm.target_cube_id == 1


def test_should_rebuild_leave_only_from_verified_delivery_context():
    fsm = revoked(PlannerState.LEAVE)
    world = scene(
        own=Pose2D(1.05, 0.355, 0), cube=CubeObservation(1, CubeColor.BLUE, 1.205, 0.355, 1)
    )
    cycle = replace(inputs(), zone_ready=False)
    assert fsm.rearm_execution(world, cycle, operator_request_id=1).status == RearmStatus.READY
    out = fsm.step(world, cycle)
    assert out.cmd == ZERO_VELOCITY_CMD
    assert out.want_zone and not out.release_zone
    assert out.delivered_color is None


def test_should_reject_leave_if_target_is_not_observed_in_delivery_zone():
    fsm = revoked(PlannerState.LEAVE)
    assert fsm.rearm_execution(scene(), inputs(), operator_request_id=1).status == (
        RearmStatus.AMBIGUOUS_CONTEXT
    )
    assert fsm.execution_revoked


def test_should_rebuild_recovery_origin_from_current_pose_without_old_timer():
    fsm = revoked(PlannerState.RECOVER)
    fsm._recover_start_pose = Pose2D(0.3, 0.35, 0)
    current = Pose2D(0.6, 0.35, 0)
    world = scene(own=current, cube=CubeObservation(1, CubeColor.BLUE, 0.75, 0.35, 1))
    cycle = replace(inputs(), zone_granted=False, zone_ready=False)
    assert fsm.rearm_execution(world, cycle, operator_request_id=1).status == RearmStatus.READY
    assert fsm._recover_start_pose == current
    assert fsm.step(world, cycle).cmd == ZERO_VELOCITY_CMD


@pytest.mark.parametrize("request_id", [0, -1, True])
def test_should_reject_invalid_operator_event_identifiers(request_id):
    fsm = revoked()
    assert fsm.rearm_execution(scene(), inputs(), operator_request_id=request_id).status == (
        RearmStatus.INVALID_REQUEST
    )
    assert fsm.execution_revoked


def test_should_never_reuse_helper_or_operator_event_after_another_revocation():
    fsm = revoked()
    assert fsm.rearm_execution(scene(), inputs(), operator_request_id=1).accepted
    first_helper = fsm._centered_delivery
    fsm.invalidate_planning()
    assert fsm.rearm_execution(scene(), inputs(), operator_request_id=1).status == (
        RearmStatus.REPLAYED_REQUEST
    )
    assert fsm.execution_revoked
    assert fsm.rearm_execution(scene(), inputs(), operator_request_id=2).accepted
    assert fsm._centered_delivery is not first_helper
    assert fsm.step(scene(), inputs()).cmd == ZERO_VELOCITY_CMD


@pytest.mark.parametrize("line,pose", [(True, DEFAULT_POSE), (False, Pose2D(0.02, 0.35, 0))])
def test_should_preserve_revoked_context_when_current_geometry_is_ambiguous(line, pose):
    fsm = revoked()
    phase = fsm._revoked_phase
    outcome = fsm.rearm_execution(
        scene(own=pose), replace(inputs(), line_detected=line), operator_request_id=1
    )
    assert outcome.status == RearmStatus.AMBIGUOUS_CONTEXT
    assert fsm._revoked_phase == phase
    assert fsm._centered_delivery is None
    assert fsm.execution_revoked


def test_should_require_live_grant_for_recovery_that_previously_owned_zone():
    fsm = revoked(PlannerState.RECOVER)
    fsm._revoked_zone_intent = True
    outcome = fsm.rearm_execution(
        scene(), replace(inputs(), zone_granted=False), operator_request_id=1
    )
    assert outcome.status == RearmStatus.ZONE_UNAVAILABLE
    out = fsm.step(scene(), replace(inputs(), zone_granted=False))
    assert out.want_zone and not out.release_zone
    assert out.cmd == ZERO_VELOCITY_CMD


def test_should_not_create_rearm_authority_for_nonrevoked_machine():
    fsm = CollectorStateMachine(default_state_machine_config("phineas"))
    assert fsm.rearm_execution(scene(), inputs(), operator_request_id=1).status == (
        RearmStatus.NOT_REVOKED
    )
    assert fsm.state == PlannerState.IDLE
    assert not fsm._rearm_zero_tick


def test_should_publish_recovery_leg_instead_of_stale_approach_without_erasing_route() -> None:
    fsm = revoked(PlannerState.RECOVER)
    fsm._execution_revoked = False
    own = Pose2D(0.6, 0.35, 0)
    fsm._recover_start_pose = own
    fsm._last_path = ((0.48, 0.35), (0.4, 0.35))
    fsm._accepted_route = ((0.48, 0.35), (0.4, 0.35))
    accepted = fsm._accepted_route
    world = scene(own=own, cube=CubeObservation(1, CubeColor.BLUE, 0.75, 0.35, 1))
    out = fsm.step(world, replace(inputs(), zone_granted=False))
    assert out.cmd.vx_mps < 0
    assert out.plan.state == PlannerState.RECOVER
    assert out.plan.path[0] == (own.x_m, own.y_m)
    assert out.plan.path[-1][0] < own.x_m
    assert len(out.plan.path) == 2
    assert fsm._accepted_route == accepted


def test_should_reject_rearm_for_duplicate_target_identity():
    fsm = revoked()
    model = scene()
    model.update_world(
        WorldSnapshot(
            1,
            (DEFAULT_CUBE, CubeObservation(1, CubeColor.BLUE, 0.9, 0.1, 1)),
            (RobotObservation("phineas", 0.75, 0.355, 0, 1),),
        )
    )
    outcome = fsm.rearm_execution(model, inputs(), operator_request_id=1)
    assert not outcome.accepted
    assert fsm.execution_revoked
