"""Unit tests for fleet_v4_core.carry_controller."""

import math

from fleet_v4_core.carry_controller import CarryConfig, compute_carry_cmd
from fleet_v4_core.constants import (
    ARENA_CENTER_X_M,
    ARENA_CENTER_Y_M,
    CarryPhase,
)
from fleet_v4_core.types import Pose2D


def test_should_strafe_away_from_wall_before_pivoting_when_captured_facing_border() -> None:
    pose = Pose2D(0.14, 0.31, math.pi)
    cube_xy = (0.04, 0.31)
    goal_xy = (0.85, 0.31)

    dec = compute_carry_cmd(pose, cube_xy, goal_xy, config=CarryConfig(lane_y_m=0.31))

    assert dec.phase == CarryPhase.UNSTICK
    assert dec.cmd.wz_radps == 0.0
    assert abs(dec.cmd.vy_mps) > 0.0


def test_should_pivot_in_place_with_hold_vx_when_captured_opposite_in_open_arena() -> None:
    pose = Pose2D(ARENA_CENTER_X_M, ARENA_CENTER_Y_M, math.pi)
    cube_xy = (ARENA_CENTER_X_M - 0.10, ARENA_CENTER_Y_M)
    goal_xy = (0.85, 0.31)

    dec = compute_carry_cmd(pose, cube_xy, goal_xy, config=CarryConfig(lane_y_m=0.31))

    assert dec.phase == CarryPhase.PIVOT
    assert dec.cmd.vx_mps > 0.0
    assert abs(dec.cmd.wz_radps) > 0.0


def test_should_strafe_laterally_to_align_cube_with_delivery_lane() -> None:
    pose = Pose2D(0.58, 0.54, 0.0)
    cube_xy = (0.68, 0.54)
    goal_xy = (0.85, 0.31)

    dec = compute_carry_cmd(pose, cube_xy, goal_xy, config=CarryConfig(lane_y_m=0.31))

    assert dec.phase in (CarryPhase.PIVOT, CarryPhase.STRAFE)
    if dec.phase == CarryPhase.STRAFE:
        assert dec.cmd.vy_mps < 0.0
        assert dec.cmd.wz_radps == 0.0


def test_should_push_straight_once_aligned_toward_goal() -> None:
    pose = Pose2D(0.37, 0.31, 0.0)
    cube_xy = (0.47, 0.31)
    goal_xy = (0.85, 0.31)

    dec = compute_carry_cmd(
        pose,
        cube_xy,
        goal_xy,
        config=CarryConfig(lane_y_m=0.31),
        line_start_xy=cube_xy,
    )

    assert dec.phase == CarryPhase.PUSH
    assert dec.cmd.vx_mps > 0.0
    assert dec.should_abort is False


def test_should_never_command_pivot_inside_manipulator_protected_zone() -> None:
    pose = Pose2D(1.05, 0.355, math.pi / 2.0)
    cube_xy = (1.05, 0.48)
    goal_xy = (1.205, 0.355)

    dec = compute_carry_cmd(pose, cube_xy, goal_xy, config=CarryConfig(lane_y_m=0.355))

    assert dec.phase != CarryPhase.PIVOT
    assert dec.cmd.wz_radps == 0.0


def test_should_use_creep_seat_when_full_push_speed_clips_arena_border() -> None:
    # Nose at 0.162 - 0.12 = 0.042 m: full push (0.09*0.25) clips 0.025 margin, creep fits.
    pose = Pose2D(0.162, 0.35, math.pi)
    cube_xy = (0.04, 0.35)
    goal_xy = (0.85, 0.35)

    dec = compute_carry_cmd(pose, cube_xy, goal_xy, config=CarryConfig(lane_y_m=0.35))

    assert dec.phase == CarryPhase.SEAT
    assert dec.should_abort is False
    assert 0.0 < dec.cmd.vx_mps < 0.09


def test_should_drop_hold_vx_when_forward_drift_exits_safe_pivot_circle() -> None:
    # At y=0.174 facing -y, swept scoop arc keeps >0.025 m; drifting 0.00625 m forward crosses it.
    pose = Pose2D(0.45, 0.174, -math.pi / 2.0)
    cube_xy = (0.45, pose.y_m - 0.10)
    goal_xy = (0.85, 0.35)
    cfg = CarryConfig(lane_y_m=0.35, allow_lane_strafe=False)

    dec = compute_carry_cmd(pose, cube_xy, goal_xy, config=cfg)

    assert dec.phase == CarryPhase.PIVOT
    assert dec.cmd.vx_mps == 0.0
    assert abs(dec.cmd.wz_radps) > 0.0


def test_should_escape_along_wall_tangent_when_pinched_between_border_and_red_cube() -> None:
    pose = Pose2D(0.20, 0.19, -math.pi / 2.0)
    cube_xy = (0.20, 0.09)
    goal_xy = (0.85, 0.31)
    red_cubes_xy = ((0.38, 0.19),)

    dec = compute_carry_cmd(
        pose,
        cube_xy,
        goal_xy,
        config=CarryConfig(lane_y_m=0.31),
        red_cubes_xy=red_cubes_xy,
    )

    assert dec.phase == CarryPhase.UNSTICK
    assert abs(dec.cmd.vy_mps) > 0.0


def test_should_seat_straight_before_pivoting_when_cube_is_at_wing_tips() -> None:
    pose = Pose2D(0.40, 0.35, 0.0)
    cube_xy = (0.55, 0.35)
    goal_xy = (0.85, 0.50)

    dec = compute_carry_cmd(pose, cube_xy, goal_xy, config=CarryConfig(lane_y_m=0.40))

    assert dec.phase == CarryPhase.SEAT
    assert dec.should_abort is False
    assert dec.cmd.vx_mps > 0.0
    assert dec.cmd.vy_mps == 0.0
    assert dec.cmd.wz_radps == 0.0


def test_should_strafe_center_instead_of_abort_when_cube_is_laterally_offset_in_seat() -> None:
    pose = Pose2D(0.40, 0.35, 0.0)
    cube_xy = (0.55, 0.41)
    goal_xy = (0.85, 0.40)

    dec = compute_carry_cmd(
        pose,
        cube_xy,
        goal_xy,
        config=CarryConfig(lane_y_m=0.40),
        active_phase=CarryPhase.SEAT,
    )

    assert dec.phase == CarryPhase.SEAT
    assert dec.should_abort is False
    assert dec.cmd.vy_mps > 0.0
    assert dec.cmd.vx_mps == 0.0


def test_should_abort_seat_when_cube_is_laterally_outside_scoop_envelope() -> None:
    pose = Pose2D(0.40, 0.35, 0.0)
    cube_xy = (0.55, 0.47)
    goal_xy = (0.85, 0.40)

    dec = compute_carry_cmd(
        pose,
        cube_xy,
        goal_xy,
        config=CarryConfig(lane_y_m=0.40),
        active_phase=CarryPhase.SEAT,
    )

    assert dec.phase == CarryPhase.SEAT
    assert dec.should_abort is True
