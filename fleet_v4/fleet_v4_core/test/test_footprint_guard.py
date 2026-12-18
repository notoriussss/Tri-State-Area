"""Unit tests for fleet_v4_core.footprint_guard."""

import math

from fleet_v4_core.constants import (
    ARENA_CENTER_X_M,
    ARENA_HEIGHT_M,
    DEFAULT_DELIVER_SLOT_Y_M,
    DEFAULT_PUSH_SPEED_MPS,
    DEFAULT_STAR_STRAFE_MPS,
    DEFAULT_STAR_TURN_RADPS,
    FOOTPRINT_BORDER_STOP_M,
    ROBOT_CHASSIS_WIDTH_M,
)
from fleet_v4_core.footprint_guard import (
    can_pivot_safely,
    guard_arena_footprint,
    min_border_gap_m,
)
from fleet_v4_core.types import (
    Pose2D,
    VelocityCmd,
)


def test_should_block_lateral_strafe_toward_top_border_when_chassis_nears_tape() -> None:
    half_w = ROBOT_CHASSIS_WIDTH_M / 2.0
    pose = Pose2D(ARENA_CENTER_X_M, ARENA_HEIGHT_M - half_w - FOOTPRINT_BORDER_STOP_M, 0.0)
    cmd = VelocityCmd(0.0, DEFAULT_STAR_STRAFE_MPS, 0.0)

    filtered = guard_arena_footprint(cmd, pose)

    assert filtered.vy_mps == 0.0


def test_should_allow_lateral_strafe_away_from_top_border() -> None:
    half_w = ROBOT_CHASSIS_WIDTH_M / 2.0
    pose = Pose2D(ARENA_CENTER_X_M, ARENA_HEIGHT_M - half_w - FOOTPRINT_BORDER_STOP_M, 0.0)
    cmd = VelocityCmd(0.0, -DEFAULT_STAR_STRAFE_MPS, 0.0)

    filtered = guard_arena_footprint(cmd, pose)

    assert filtered == cmd


def test_should_block_in_place_pivot_when_scoop_would_cross_left_tape() -> None:
    pose = Pose2D(0.155, ARENA_HEIGHT_M / 2.0, math.radians(130.0))
    cmd = VelocityCmd(0.0, 0.0, DEFAULT_STAR_TURN_RADPS)

    filtered = guard_arena_footprint(cmd, pose)

    assert filtered.wz_radps == 0.0
    assert min_border_gap_m(
        Pose2D(
            pose.x_m + filtered.vx_mps * 0.25 * math.cos(pose.theta_rad)
            - filtered.vy_mps * 0.25 * math.sin(pose.theta_rad),
            pose.y_m + filtered.vx_mps * 0.25 * math.sin(pose.theta_rad)
            + filtered.vy_mps * 0.25 * math.cos(pose.theta_rad),
            pose.theta_rad,
        )
    ) >= min_border_gap_m(pose)


def test_should_allow_forward_entry_into_delivery_notch_opening() -> None:
    pose = Pose2D(1.10, DEFAULT_DELIVER_SLOT_Y_M, 0.0)
    cmd = VelocityCmd(DEFAULT_PUSH_SPEED_MPS, 0.0, 0.0)

    filtered = guard_arena_footprint(cmd, pose)

    assert filtered == cmd


def test_should_detect_unsafe_pivot_near_wall_or_red_cube_and_allow_open_arena() -> None:
    near_wall = Pose2D(0.12, ARENA_HEIGHT_M / 2.0, 0.0)
    open_pose = Pose2D(0.50, ARENA_HEIGHT_M / 2.0, 0.0)

    assert min_border_gap_m(open_pose) > FOOTPRINT_BORDER_STOP_M
    assert can_pivot_safely(near_wall) is False
    assert can_pivot_safely(open_pose, red_cubes_xy=((0.62, ARENA_HEIGHT_M / 2.0),)) is False
    assert can_pivot_safely(open_pose) is True


def test_should_allow_corridor_entry_near_right_edge_when_delivery_corridor_enabled() -> None:
    pose = Pose2D(1.06, 0.275, 0.0)
    cmd = VelocityCmd(0.12, 0.0, 0.0)

    blocked = guard_arena_footprint(cmd, pose, allow_delivery_corridor=False)
    allowed = guard_arena_footprint(cmd, pose, allow_delivery_corridor=True)

    assert blocked.vx_mps == 0.0
    assert allowed.vx_mps > 0.0


def test_should_cap_forward_motion_at_zone_back_wall_when_delivery_corridor_enabled() -> None:
    pose = Pose2D(1.15, DEFAULT_DELIVER_SLOT_Y_M, 0.0)
    cmd = VelocityCmd(DEFAULT_PUSH_SPEED_MPS, 0.0, 0.0)

    filtered = guard_arena_footprint(cmd, pose, allow_delivery_corridor=True)

    assert filtered.vx_mps == 0.0
