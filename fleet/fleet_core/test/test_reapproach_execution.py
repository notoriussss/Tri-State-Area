"""Tests observed-phase execution, independently of worker scheduling."""

from dataclasses import replace

from fleet_core.constants import CubeColor
from fleet_core.controller import ControllerConfig
from fleet_core.reapproach_execution import ReapproachCursor
from fleet_core.reapproach_transition import (
    ReapproachKind,
    ReapproachPlan,
    ReapproachStage,
    is_reapproach_leg_safe,
)
from fleet_core.types import ZERO_VELOCITY_CMD, CubeObservation, Pose2D

TARGET = CubeObservation(1, CubeColor.BLUE, 0.711, 0.35, 1)
START = Pose2D(0.6, 0.35, 0)
RELEASED = Pose2D(0.48, 0.35, 0)
GOAL = Pose2D(0.571, 0.35, 0)


def plan():
    return ReapproachPlan(
        (
            ReapproachStage(ReapproachKind.BACKOFF, START, (RELEASED,)),
            ReapproachStage(ReapproachKind.TRANSLATE_TO_TURN, RELEASED, (RELEASED,)),
            ReapproachStage(ReapproachKind.ROTATE, RELEASED, (RELEASED,)),
            ReapproachStage(ReapproachKind.TARGET_INGRESS, RELEASED, (GOAL,)),
        )
    )


def step(cursor, pose, *, others=()):
    return cursor.step(
        pose,
        target=TARGET,
        other_cubes=others,
        peer_obstacles=(),
        dt_s=0.05,
        config=ControllerConfig(),
    )


def test_should_not_advance_backoff_from_commanded_motion_without_observation():
    cursor = ReapproachCursor(plan(), target=TARGET, reserve_m=0.03)
    for _ in range(20):
        result = step(cursor, START)
        assert result.cmd.vx_mps < 0
        assert result.cmd.wz_radps == 0
        assert not result.complete
        assert not cursor.release_completed
    assert cursor.phase == ReapproachKind.BACKOFF


def test_should_observe_release_then_zero_before_next_phase():
    cursor = ReapproachCursor(plan(), target=TARGET, reserve_m=0.03)
    result = step(cursor, RELEASED)
    assert result.cmd == ZERO_VELOCITY_CMD
    assert cursor.release_completed
    assert cursor.phase == ReapproachKind.TRANSLATE_TO_TURN


def test_should_hold_whole_remaining_leg_if_new_cube_blocks_it():
    cursor = ReapproachCursor(plan(), target=TARGET, reserve_m=0.03)
    blocker = CubeObservation(2, CubeColor.YELLOW, 0.49, 0.35, 1)
    result = step(cursor, START, others=(blocker,))
    assert result.cmd == ZERO_VELOCITY_CMD
    assert result.needs_replan
    assert cursor.phase == ReapproachKind.BACKOFF


def test_should_preserve_cursor_during_own_motion_and_finish_only_on_observed_goal():
    cursor = ReapproachCursor(plan(), target=TARGET, reserve_m=0.03)
    step(cursor, RELEASED)
    step(cursor, RELEASED)
    step(cursor, RELEASED)
    assert cursor.phase == ReapproachKind.TARGET_INGRESS
    assert not step(cursor, Pose2D(0.5, 0.35, 0)).complete
    result = step(cursor, GOAL)
    assert result.complete
    assert result.cmd == ZERO_VELOCITY_CMD


def test_should_reject_actual_unsafe_turn_instead_of_using_nominal_staging_pose():
    target = CubeObservation(1, CubeColor.BLUE, 0.9, 0.5, 1)
    staging = Pose2D(0.5, 0.35, 0)
    turned = Pose2D(0.5, 0.35, 1.5707963267948966)
    proposal = ReapproachPlan(
        (
            ReapproachStage(ReapproachKind.BACKOFF, START, (RELEASED,)),
            ReapproachStage(ReapproachKind.TRANSLATE_TO_TURN, RELEASED, (staging,)),
            ReapproachStage(ReapproachKind.ROTATE, staging, (turned,)),
            ReapproachStage(
                ReapproachKind.TARGET_INGRESS, turned, (Pose2D(0.9, 0.36, turned.theta_rad),)
            ),
        )
    )
    cursor = ReapproachCursor(proposal, target=target, reserve_m=0.03)
    cursor.stage_index = 2
    out = cursor.step(
        Pose2D(0.5, 0.1, 0),
        target=target,
        other_cubes=(),
        peer_obstacles=(),
        dt_s=0.05,
        config=ControllerConfig(),
    )
    assert out.cmd == ZERO_VELOCITY_CMD
    assert out.needs_replan
    assert cursor.phase == ReapproachKind.ROTATE


def test_should_not_invalidate_same_target_geometry_for_confidence_only_update():
    cursor = ReapproachCursor(plan(), target=TARGET, reserve_m=0.03)
    out = cursor.step(
        START,
        target=replace(TARGET, confidence=0.99),
        other_cubes=(),
        peer_obstacles=(),
        dt_s=0.05,
        config=ControllerConfig(),
    )
    assert not out.needs_replan
    assert out.cmd.vx_mps < 0


def test_should_accept_observed_backoff_within_existing_arrival_tolerance():
    cursor = ReapproachCursor(plan(), target=TARGET, reserve_m=0.03)
    out = step(cursor, Pose2D(0.49, 0.35, 0))
    assert out.cmd == ZERO_VELOCITY_CMD
    assert cursor.release_completed
    assert cursor.phase == ReapproachKind.TRANSLATE_TO_TURN


def test_should_validate_actual_postrelease_leg_before_advancing_phase():
    raised = Pose2D(0.48, 0.5, 0)
    proposal = ReapproachPlan(
        (
            ReapproachStage(ReapproachKind.BACKOFF, START, (RELEASED,)),
            ReapproachStage(ReapproachKind.TRANSLATE_TO_TURN, RELEASED, (raised,)),
            ReapproachStage(ReapproachKind.ROTATE, raised, (raised,)),
            ReapproachStage(ReapproachKind.TARGET_INGRESS, raised, (GOAL,)),
        )
    )
    cursor = ReapproachCursor(proposal, target=TARGET, reserve_m=0.03)
    blocker = CubeObservation(2, CubeColor.YELLOW, 0.48, 0.61, 1)
    out = step(cursor, Pose2D(0.49, 0.35, 0), others=(blocker,))
    assert out.needs_replan
    assert out.cmd == ZERO_VELOCITY_CMD
    assert cursor.release_completed
    assert cursor.phase == ReapproachKind.BACKOFF


def test_should_validate_reverse_from_actual_lateral_offset_without_restarting_release():
    cursor = ReapproachCursor(plan(), target=TARGET, reserve_m=0.03)
    out = step(cursor, Pose2D(START.x_m, START.y_m + 0.001, START.theta_rad))
    assert not out.needs_replan
    assert out.cmd.vx_mps < 0
    assert out.cmd.vy_mps == 0
    assert out.cmd.wz_radps == 0
    assert out.target.y_m == START.y_m + 0.001


def test_should_finish_rotation_when_deadband_yaw_blocks_whole_ingress_phase():
    staging = Pose2D(0.4, 0.35, 0)
    start = Pose2D(0.52, 0.35, 0)
    proposal = ReapproachPlan(
        (
            ReapproachStage(ReapproachKind.BACKOFF, start, (staging,)),
            ReapproachStage(ReapproachKind.TRANSLATE_TO_TURN, staging, (staging,)),
            ReapproachStage(ReapproachKind.ROTATE, staging, (staging,)),
            ReapproachStage(ReapproachKind.TARGET_INGRESS, staging, (GOAL,)),
        )
    )
    cursor = ReapproachCursor(proposal, target=TARGET, reserve_m=0.03)
    cursor.stage_index = 2
    obstacle = CubeObservation(2, CubeColor.YELLOW, 0.52, 0.48, 1)
    out = step(cursor, Pose2D(0.4, 0.35, -0.06), others=(obstacle,))
    assert not out.needs_replan
    assert cursor.phase == ReapproachKind.ROTATE
    assert out.cmd.vx_mps == 0 and out.cmd.vy_mps == 0
    assert out.cmd.wz_radps > 0


def test_should_refine_bend_arrival_until_actual_outgoing_edge_is_safe():
    yaw = 0.2131626789998431
    start = Pose2D(0.6731099288783169, 0.4987532345197947, yaw)
    bend = Pose2D(0.6322368421052631, 0.302, yaw)
    following = Pose2D(0.38355263157894737, 0.23, yaw)
    observed = Pose2D(0.6338029521570381, 0.3112766150974313, yaw)
    target = CubeObservation(2, CubeColor.BLUE, 0.48153788102121164, 0.3702459895590545, 1)
    stages = (
        ReapproachStage(ReapproachKind.BACKOFF, start, (start,)),
        ReapproachStage(ReapproachKind.TRANSLATE_TO_TURN, start, (start,)),
        ReapproachStage(ReapproachKind.ROTATE, start, (start,)),
        ReapproachStage(ReapproachKind.TARGET_INGRESS, start, (bend, following)),
    )
    cursor = ReapproachCursor(ReapproachPlan(stages), target=target, reserve_m=0.03)
    cursor.stage_index = 3
    kwargs = dict(kind=ReapproachKind.TARGET_INGRESS, target=target, other_cubes=())
    assert not is_reapproach_leg_safe(observed, following, **kwargs)
    assert is_reapproach_leg_safe(bend, following, **kwargs)
    result = cursor.step(
        observed,
        target=target,
        other_cubes=(),
        peer_obstacles=(),
        dt_s=0.05,
        config=ControllerConfig(pos_deadband_m=0.0125),
    )
    assert not result.needs_replan
    assert cursor.waypoint_index == 0
    assert result.cmd != ZERO_VELOCITY_CMD
    assert result.cmd.wz_radps == 0
