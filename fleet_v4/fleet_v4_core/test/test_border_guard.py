"""Unit tests for fleet_v4_core.border_guard (rear-aware reverse border limiter)."""

import math

import pytest
from fleet_v4_core.border_guard import limit_reverse_near_border
from fleet_v4_core.constants import (
    ARENA_CENTER_X_M,
    ARENA_CENTER_Y_M,
    ARENA_HEIGHT_M,
    ARENA_WIDTH_M,
    DEFAULT_LEAVE_SPEED_MPS,
    DEFAULT_STAR_STRAFE_MPS,
    DEFAULT_STAR_TURN_RADPS,
    QUARTER_TURN_RAD,
    REVERSE_BORDER_SLOW_M,
    REVERSE_BORDER_STOP_M,
    ROBOT_REAR_REACH_M,
    ZONE_ENTRY_MAX_Y_M,
    ZONE_ENTRY_MIN_Y_M,
)
from fleet_v4_core.types import (
    Pose2D,
    VelocityCmd,
)

CLEAR_GAP_M: float = REVERSE_BORDER_SLOW_M + REVERSE_BORDER_STOP_M
NEAR_EDGE_GAP_M: float = REVERSE_BORDER_STOP_M / 2.0
ZONE_ENTRY_CENTER_Y_M: float = (ZONE_ENTRY_MIN_Y_M + ZONE_ENTRY_MAX_Y_M) / 2.0


def test_should_scale_reverse_speed_when_rear_is_between_stop_and_slow_margins() -> None:
    mid_gap_m = (REVERSE_BORDER_STOP_M + REVERSE_BORDER_SLOW_M) / 2.0
    pose = Pose2D(
        ROBOT_REAR_REACH_M + mid_gap_m,
        ARENA_CENTER_Y_M,
        0.0,
    )
    cmd = VelocityCmd(
        -DEFAULT_LEAVE_SPEED_MPS,
        0.0,
        0.0,
    )

    filtered = limit_reverse_near_border(cmd, pose)

    assert filtered.vx_mps == pytest.approx(-DEFAULT_LEAVE_SPEED_MPS / 2.0)
    assert filtered.vy_mps == 0.0
    assert filtered.wz_radps == 0.0


def test_should_zero_reverse_when_rear_is_at_or_below_stop_margin() -> None:
    pose_at_stop = Pose2D(
        ROBOT_REAR_REACH_M + REVERSE_BORDER_STOP_M,
        ARENA_CENTER_Y_M,
        0.0,
    )
    pose_below_stop = Pose2D(
        ROBOT_REAR_REACH_M + NEAR_EDGE_GAP_M,
        ARENA_CENTER_Y_M,
        0.0,
    )
    cmd = VelocityCmd(
        -DEFAULT_LEAVE_SPEED_MPS,
        0.0,
        0.0,
    )

    filtered_at_stop = limit_reverse_near_border(cmd, pose_at_stop)
    filtered_below_stop = limit_reverse_near_border(cmd, pose_below_stop)

    assert filtered_at_stop.vx_mps == 0.0
    assert filtered_below_stop.vx_mps == 0.0


def test_should_keep_reverse_unchanged_when_rear_gap_exceeds_slow_margin() -> None:
    pose = Pose2D(
        ROBOT_REAR_REACH_M + CLEAR_GAP_M,
        ARENA_CENTER_Y_M,
        0.0,
    )
    cmd = VelocityCmd(
        -DEFAULT_LEAVE_SPEED_MPS,
        0.0,
        0.0,
    )

    filtered = limit_reverse_near_border(cmd, pose)

    assert filtered == cmd


def test_should_keep_forward_motion_unchanged_even_when_rear_is_at_border() -> None:
    pose = Pose2D(
        ROBOT_REAR_REACH_M + NEAR_EDGE_GAP_M,
        ARENA_CENTER_Y_M,
        0.0,
    )
    cmd = VelocityCmd(
        DEFAULT_LEAVE_SPEED_MPS,
        0.0,
        0.0,
    )

    filtered = limit_reverse_near_border(cmd, pose)

    assert filtered == cmd


def test_should_limit_reverse_along_heading_when_facing_positive_y_near_bottom_tape() -> None:
    pose = Pose2D(
        ARENA_CENTER_X_M,
        ROBOT_REAR_REACH_M + REVERSE_BORDER_STOP_M,
        QUARTER_TURN_RAD,
    )
    cmd = VelocityCmd(
        -DEFAULT_LEAVE_SPEED_MPS,
        0.0,
        0.0,
    )

    filtered = limit_reverse_near_border(cmd, pose)

    assert filtered.vx_mps == 0.0


def test_should_zero_reverse_when_rear_is_already_outside_arena() -> None:
    pose = Pose2D(
        ROBOT_REAR_REACH_M - REVERSE_BORDER_STOP_M,
        ARENA_CENTER_Y_M,
        0.0,
    )
    cmd = VelocityCmd(
        -DEFAULT_LEAVE_SPEED_MPS,
        0.0,
        0.0,
    )

    filtered = limit_reverse_near_border(cmd, pose)

    assert filtered.vx_mps == 0.0


def test_should_not_limit_reverse_near_right_border_inside_zone_entry_range() -> None:
    pose = Pose2D(
        ARENA_WIDTH_M - ROBOT_REAR_REACH_M - NEAR_EDGE_GAP_M,
        ZONE_ENTRY_CENTER_Y_M,
        math.pi,
    )
    cmd = VelocityCmd(
        -DEFAULT_LEAVE_SPEED_MPS,
        0.0,
        0.0,
    )

    filtered = limit_reverse_near_border(cmd, pose)

    assert filtered == cmd


def test_should_keep_command_unchanged_when_own_pose_is_none() -> None:
    cmd = VelocityCmd(
        -DEFAULT_LEAVE_SPEED_MPS,
        0.0,
        0.0,
    )

    filtered = limit_reverse_near_border(cmd, None)

    assert filtered == cmd


def test_should_preserve_lateral_and_rotation_when_reverse_is_zeroed() -> None:
    pose = Pose2D(
        ROBOT_REAR_REACH_M + NEAR_EDGE_GAP_M,
        ARENA_HEIGHT_M / 2.0,
        0.0,
    )
    cmd = VelocityCmd(
        -DEFAULT_LEAVE_SPEED_MPS,
        DEFAULT_STAR_STRAFE_MPS,
        -DEFAULT_STAR_TURN_RADPS,
    )

    filtered = limit_reverse_near_border(cmd, pose)

    assert filtered.vx_mps == 0.0
    assert filtered.vy_mps == DEFAULT_STAR_STRAFE_MPS
    assert filtered.wz_radps == -DEFAULT_STAR_TURN_RADPS


def test_should_block_reverse_when_rear_corner_hits_tape_below_notch_or_zone_denied() -> None:
    pose_angled = Pose2D(ARENA_WIDTH_M - ROBOT_REAR_REACH_M - NEAR_EDGE_GAP_M, 0.30, math.pi)
    pose_centered = Pose2D(
        ARENA_WIDTH_M - ROBOT_REAR_REACH_M - NEAR_EDGE_GAP_M,
        ZONE_ENTRY_CENTER_Y_M,
        math.pi,
    )
    cmd = VelocityCmd(-DEFAULT_LEAVE_SPEED_MPS, 0.0, 0.0)

    blocked_corner = limit_reverse_near_border(cmd, pose_angled, allow_zone_notch=True)
    blocked_denied = limit_reverse_near_border(cmd, pose_centered, allow_zone_notch=False)

    assert blocked_corner.vx_mps == 0.0
    assert blocked_denied.vx_mps == 0.0
