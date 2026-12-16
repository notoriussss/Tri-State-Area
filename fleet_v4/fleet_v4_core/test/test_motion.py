"""Unit tests for star-motion primitives and cube-guided push steering."""

import math

import pytest
from fleet_v4_core.constants import (
    DEFAULT_MAX_WHEEL_SPEED_MPS,
    HALF_TRACK_M,
    HALF_WHEELBASE_M,
    WHEEL_RADIUS_M,
    StarMotionPhase,
)
from fleet_v4_core.kinematics import (
    max_wheel_rad_s_from_linear,
    wheel_ratios,
)
from fleet_v4_core.motion import (
    MotionConfig,
    StarMotionController,
    compute_cube_guided_push,
    compute_star_step,
    pure_diagonal,
    pure_strafe,
    pure_straight,
    pure_turn,
)
from fleet_v4_core.types import ZERO_VELOCITY_CMD, MecanumGeometry, Pose2D


def test_should_return_single_axis_commands_when_building_star_primitives() -> None:
    turn_cmd = pure_turn(-1.0, 0.8)
    strafe_cmd = pure_strafe(1.0, 0.12)
    straight_cmd = pure_straight(0.15)

    assert turn_cmd == pytest.approx((0.0, 0.0, -0.8)) or (
        turn_cmd.vx_mps == 0.0
        and turn_cmd.vy_mps == 0.0
        and turn_cmd.wz_radps == pytest.approx(-0.8)
    )
    assert strafe_cmd.vx_mps == 0.0 and strafe_cmd.vy_mps == pytest.approx(0.12)
    assert straight_cmd.vx_mps == pytest.approx(0.15) and straight_cmd.wz_radps == 0.0


def test_should_turn_in_place_without_linear_drift_when_target_is_off_heading() -> None:
    pose = Pose2D(x_m=0.30, y_m=0.35, theta_rad=0.0)

    cmd, phase = compute_star_step(pose, (0.30, 0.65))

    assert phase == StarMotionPhase.TURN
    assert cmd.vx_mps == 0.0
    assert cmd.vy_mps == 0.0
    assert cmd.wz_radps > 0.0


def test_should_drive_pure_straight_when_aligned_with_target() -> None:
    pose = Pose2D(x_m=0.20, y_m=0.35, theta_rad=0.02)

    cmd, phase = compute_star_step(pose, (0.80, 0.35))

    assert phase == StarMotionPhase.STRAIGHT
    assert cmd.vx_mps > 0.0
    assert cmd.vy_mps == 0.0
    assert cmd.wz_radps == 0.0


def test_should_never_drop_below_min_linear_speed_floor_when_near_target() -> None:
    cfg = MotionConfig(
        forward_speed_mps=0.16,
        min_linear_mps=0.11,
        slow_down_distance_m=0.40,
        pos_tolerance_m=0.03,
    )
    pose = Pose2D(x_m=0.46, y_m=0.35, theta_rad=0.0)

    cmd, phase = compute_star_step(pose, (0.50, 0.35), config=cfg)

    assert phase == StarMotionPhase.STRAIGHT
    assert cmd.vx_mps >= cfg.min_linear_mps


def test_should_keep_turning_until_hysteresis_threshold_when_already_turning() -> None:
    cfg = MotionConfig(
        align_tolerance_rad=0.20,
        align_exit_fraction=0.50,
        close_align_distance_m=0.10,
    )
    pose = Pose2D(x_m=0.0, y_m=0.0, theta_rad=-0.14)

    _, from_stop_phase = compute_star_step(
        pose,
        (0.50, 0.0),
        active_phase=StarMotionPhase.STOP,
        config=cfg,
    )
    from_turn_cmd, from_turn_phase = compute_star_step(
        pose,
        (0.50, 0.0),
        active_phase=StarMotionPhase.TURN,
        config=cfg,
    )

    assert from_stop_phase == StarMotionPhase.STRAIGHT
    assert from_turn_phase == StarMotionPhase.TURN
    assert from_turn_cmd.vx_mps == 0.0
    assert from_turn_cmd.wz_radps > 0.0


def test_should_strafe_laterally_without_rotating_when_close_and_strafe_enabled() -> None:
    cfg = MotionConfig(
        strafe_align_distance_m=0.25,
        strafe_lateral_tolerance_m=0.02,
        strafe_speed_mps=0.12,
    )
    controller = StarMotionController(cfg)

    cmd = controller.step(
        Pose2D(x_m=0.30, y_m=0.30, theta_rad=0.0),
        (0.48, 0.35),
        allow_strafe_align=True,
    )

    assert controller.phase == StarMotionPhase.STRAFE
    assert cmd.vx_mps == 0.0
    assert cmd.vy_mps == pytest.approx(0.12)
    assert cmd.wz_radps == 0.0


def test_should_settle_final_heading_then_stop_when_at_target_position() -> None:
    turn_cmd, turn_phase = compute_star_step(
        Pose2D(0.85, 0.31, 0.50),
        (0.85, 0.31),
        final_heading_rad=0.0,
    )
    stop_cmd, stop_phase = compute_star_step(
        Pose2D(0.85, 0.31, 0.02),
        (0.85, 0.31),
        final_heading_rad=0.0,
    )

    assert turn_phase == StarMotionPhase.TURN and turn_cmd.wz_radps < 0.0
    assert stop_phase == StarMotionPhase.STOP and stop_cmd == ZERO_VELOCITY_CMD


def test_should_trim_or_abort_push_based_on_cube_cross_track_error() -> None:
    robot_pose = Pose2D(0.40, 0.31, 0.0)

    trimmed = compute_cube_guided_push(
        robot_pose,
        (0.54, 0.335),
        (0.85, 0.31),
        line_start_xy=(0.40, 0.31),
    )
    aborted = compute_cube_guided_push(
        robot_pose,
        (0.54, 0.39),
        (0.85, 0.31),
        line_start_xy=(0.40, 0.31),
        config=MotionConfig(push_max_cross_track_m=0.05),
    )

    assert not trimmed.should_abort and trimmed.cmd.wz_radps < 0.0
    assert aborted.should_abort and aborted.cmd == ZERO_VELOCITY_CMD
    assert math.isclose(aborted.cross_track_error_m, 0.08)


def test_should_scale_turn_speed_proportionally_and_steer_while_driving_straight() -> None:
    large_turn, phase_large = compute_star_step(Pose2D(0.20, 0.35, 0.0), (0.20, 0.80))
    small_turn, phase_small = compute_star_step(Pose2D(0.20, 0.35, 0.0), (0.80, 0.55))
    straight_cmd, phase_straight = compute_star_step(Pose2D(0.20, 0.35, -0.08), (0.80, 0.35))

    assert phase_large == StarMotionPhase.TURN
    assert phase_small == StarMotionPhase.TURN
    assert abs(large_turn.wz_radps) > abs(small_turn.wz_radps)
    assert phase_straight == StarMotionPhase.STRAIGHT
    assert straight_cmd.vx_mps > 0.0
    assert straight_cmd.wz_radps > 0.0


def test_should_produce_sufficient_wheel_ratio_for_mecanum_turn_floor() -> None:
    turn_cmd, phase = compute_star_step(Pose2D(0.24, 0.47, -0.13), (0.49, 0.12))
    geom = MecanumGeometry(WHEEL_RADIUS_M, HALF_WHEELBASE_M, HALF_TRACK_M)
    max_rad_s = max_wheel_rad_s_from_linear(DEFAULT_MAX_WHEEL_SPEED_MPS, geom.wheel_radius_m)
    ratios = wheel_ratios(turn_cmd, geom, max_rad_s)

    assert phase == StarMotionPhase.TURN
    assert max(abs(val) for val in ratios.values()) >= 0.23


def test_should_return_pure_diagonal_command_without_rotation() -> None:
    cmd = pure_diagonal(0.20, 0.20, 0.10)

    assert cmd.vx_mps > 0.0
    assert cmd.vy_mps > 0.0
    assert cmd.wz_radps == 0.0
    assert math.isclose(math.hypot(cmd.vx_mps, cmd.vy_mps), 0.10)


def test_should_use_diagonal_without_rotating_for_short_aligned_offset() -> None:
    cmd, phase = compute_star_step(
        Pose2D(0.50, 0.30, 0.0),
        (0.68, 0.44),
        allow_strafe_align=False,
        final_heading_rad=0.0,
    )

    assert phase == StarMotionPhase.DIAGONAL
    assert cmd.vx_mps > 0.0
    assert cmd.vy_mps > 0.0
    assert cmd.wz_radps == 0.0


def test_should_use_pure_strafe_without_rotating_for_pure_lateral_short_offset() -> None:
    cmd, phase = compute_star_step(
        Pose2D(0.50, 0.30, 0.0),
        (0.51, 0.42),
        allow_strafe_align=False,
        final_heading_rad=0.0,
    )

    assert phase == StarMotionPhase.STRAFE
    assert cmd.vx_mps == 0.0
    assert cmd.vy_mps > 0.0
    assert cmd.wz_radps == 0.0


def test_should_keep_turn_then_straight_for_long_segment() -> None:
    cmd, phase = compute_star_step(
        Pose2D(0.20, 0.20, 0.0),
        (0.85, 0.55),
        allow_strafe_align=False,
        final_heading_rad=0.0,
    )

    assert phase == StarMotionPhase.TURN
    assert cmd.vx_mps == 0.0
    assert cmd.vy_mps == 0.0
    assert cmd.wz_radps > 0.0
