"""Independent finite-yaw chassis sweep regressions and dense corner oracle."""

import math
import random

import pytest
from fleet_core.footprint import is_border_motion_safe, is_swept_footprint_inside
from fleet_core.types import Pose2D, VelocityCmd


def test_should_accept_documented_finite_rotation_without_full_circle() -> None:
    pose = Pose2D(0.5936845760374592, 0.12293978194716097, 0.42126244498522514)
    turn = 0.7170757360180675 - pose.theta_rad
    assert is_swept_footprint_inside(pose, VelocityCmd(0.0, 0.0, turn), 1.0)
    assert is_border_motion_safe(pose, VelocityCmd(0.0, 0.0, turn), 1.0)


def test_should_check_interior_angular_extremum_not_only_endpoints() -> None:
    # Endpoints fit, but the interior support maximum reaches hypot(.093, .0805).
    pose = Pose2D(0.5, 0.122, 0.0)
    assert not is_swept_footprint_inside(pose, VelocityCmd(0.0, 0.0, math.pi / 2), 1.0)


def test_should_preserve_full_turn_and_explicit_uncertainty_bounds() -> None:
    pose = Pose2D(0.5, 0.12293978194716097, 0.42126244498522514)
    cmd = VelocityCmd(0.0, 0.0, 0.2958132910328424)
    assert not is_swept_footprint_inside(pose, VelocityCmd(0.0, 0.0, 2 * math.pi), 1.0)
    assert not is_border_motion_safe(pose, cmd, 1.0, position_uncertainty_m=0.002)
    assert not is_border_motion_safe(pose, cmd, 1.0, heading_uncertainty_rad=math.pi)


@pytest.mark.parametrize("value", [math.nan, math.inf, -math.inf])
def test_should_reject_nonfinite_sweep(value: float) -> None:
    assert not is_swept_footprint_inside(
        Pose2D(0.5, 0.35, 0.0),
        VelocityCmd(0.0, 0.0, value),
        1.0,
    )


def test_should_reject_finite_input_overflow() -> None:
    assert not is_swept_footprint_inside(
        Pose2D(0.5, 0.35, 0.0),
        VelocityCmd(0.0, 0.0, 1e308),
        1e308,
    )


def test_should_contain_dense_exact_corners_of_accepted_seeded_sweeps() -> None:
    rng = random.Random(120711)
    accepted = 0
    for _ in range(350):
        pose = Pose2D(
            rng.uniform(0.08, 1.22), rng.uniform(0.07, 0.63), rng.uniform(-math.pi, math.pi)
        )
        cmd = VelocityCmd(
            rng.uniform(-0.12, 0.12), rng.uniform(-0.12, 0.12), rng.uniform(-3.0, 3.0)
        )
        horizon = rng.uniform(0.01, 0.8)
        position_error, heading_error = rng.choice([(0.0, 0.0), (0.004, 0.035)])
        if position_error:
            safe = is_border_motion_safe(
                pose,
                cmd,
                horizon,
                position_uncertainty_m=position_error,
                heading_uncertainty_rad=heading_error,
            )
        else:
            safe = is_swept_footprint_inside(pose, cmd, horizon)
        if not safe:
            continue
        accepted += 1
        for error in (-heading_error, 0.0, heading_error):
            initial = pose.theta_rad + error
            for tick in range(81):
                time = horizon * tick / 80
                yaw = initial + cmd.wz_radps * time
                # Exact integration of constant body-frame velocity, independent of bounds.
                dx = (
                    cmd.vx_mps * (math.sin(yaw) - math.sin(initial))
                    + cmd.vy_mps * (math.cos(yaw) - math.cos(initial))
                ) / cmd.wz_radps
                dy = (
                    cmd.vx_mps * (math.cos(initial) - math.cos(yaw))
                    + cmd.vy_mps * (math.sin(yaw) - math.sin(initial))
                ) / cmd.wz_radps
                for front in (-0.093, 0.093):
                    for side in (-0.0805, 0.0805):
                        x = pose.x_m + dx + front * math.cos(yaw) - side * math.sin(yaw)
                        y = pose.y_m + dy + front * math.sin(yaw) + side * math.cos(yaw)
                        for ex, ey in (
                            (position_error, 0),
                            (-position_error, 0),
                            (0, position_error),
                            (0, -position_error),
                        ):
                            px, py = x + ex, y + ey
                            assert 0 <= px <= 1.28 and 0 <= py <= 0.7
                            assert px <= 1.165 or 0.27 <= py <= 0.44
    assert accepted >= 100


@pytest.mark.parametrize("sign", [-1.0, 1.0])
def test_should_apply_exact_finite_support_at_lower_wall(sign: float) -> None:
    angle = 0.3
    support = 0.093 * math.sin(angle) + 0.0805 * math.cos(angle)
    cmd = VelocityCmd(0.0, 0.0, sign * angle)
    assert is_swept_footprint_inside(Pose2D(0.5, support + 1e-10, 0.0), cmd, 1.0)
    assert not is_swept_footprint_inside(Pose2D(0.5, support - 1e-10, 0.0), cmd, 1.0)


def test_should_include_translation_during_near_wall_rotation() -> None:
    pose = Pose2D(0.5, 0.123, 0.42)
    assert is_swept_footprint_inside(pose, VelocityCmd(0.0, 0.0, 0.29), 1.0)
    assert not is_swept_footprint_inside(pose, VelocityCmd(0.0, -0.02, 0.29), 1.0)


def test_should_allow_only_yaw_support_fitting_notch() -> None:
    pose = Pose2D(1.17, 0.355, 0.0)
    assert is_swept_footprint_inside(pose, VelocityCmd(0.0, 0.0, 0.02), 1.0)
    assert not is_swept_footprint_inside(pose, VelocityCmd(0.0, 0.0, 0.1), 1.0)
