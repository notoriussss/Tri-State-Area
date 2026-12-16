"""Unit tests for red cube detours while driving and while pushing a cube."""

import math

import pytest

from fleet_v4_core.constants import RobotName
from fleet_v4_core.footprint_guard import red_footprint_gap_m
from fleet_v4_core.red_bypass import (
    choose_bypass_shift_m,
    choose_detour_cmd,
    find_blocking_red_xy,
)
from fleet_v4_core.robot_geometry import measured_geometry_for
from fleet_v4_core.types import (
    ArenaMapConfig,
    Pose2D,
    VelocityCmd,
)

CONFIG = ArenaMapConfig(geometry=measured_geometry_for(RobotName.PHINEAS.value))
POSE = Pose2D(0.50, 0.35, 0.0)
STRAFE_RIGHT = VelocityCmd(0.0, -0.08, 0.0)


def test_should_report_red_cube_when_it_stands_in_the_push_lane() -> None:
    blocking = find_blocking_red_xy(POSE, ((0.70, 0.37),), travel_m=0.30, config=CONFIG)

    assert blocking == pytest.approx((0.20, 0.02))


def test_should_report_free_lane_when_red_cube_is_beside_it() -> None:
    blocking = find_blocking_red_xy(POSE, ((0.70, 0.47),), travel_m=0.30, config=CONFIG)

    assert blocking is None


def test_should_shift_to_the_shorter_side_when_both_sides_are_free() -> None:
    reds = ((0.70, 0.37),)

    shift_m = choose_bypass_shift_m(POSE, reds, blocking_xy=(0.20, 0.02), config=CONFIG)

    assert shift_m is not None
    assert shift_m < 0.0


def test_should_shift_to_the_far_side_when_the_border_blocks_the_short_one() -> None:
    pose = Pose2D(0.50, 0.12, 0.0)
    reds = ((0.70, 0.14),)

    shift_m = choose_bypass_shift_m(pose, reds, blocking_xy=(0.20, 0.02), config=CONFIG)

    assert shift_m is not None
    assert shift_m > 0.0


def test_should_keep_command_when_no_red_cube_blocks_it() -> None:
    cmd = choose_detour_cmd(
        STRAFE_RIGHT,
        POSE,
        red_cubes_xy=((0.50, 0.10),),
        target_theta_rad=0.0,
        config=CONFIG,
    )

    assert cmd == STRAFE_RIGHT


def test_should_drive_past_red_cube_when_it_blocks_a_strafe() -> None:
    # The cube stands beside the rear half, so it is left behind sooner by driving forward.
    cmd = choose_detour_cmd(
        STRAFE_RIGHT,
        POSE,
        red_cubes_xy=((0.40, 0.255),),
        target_theta_rad=0.0,
        config=CONFIG,
    )

    assert cmd.vx_mps > 0.0
    assert cmd.vy_mps == 0.0


def test_should_step_away_instead_of_turning_back_when_a_turn_is_blocked() -> None:
    cmd = choose_detour_cmd(
        VelocityCmd(0.0, 0.0, 0.85),
        POSE,
        red_cubes_xy=((0.60, 0.448),),
        target_theta_rad=-math.pi / 2.0,
        config=CONFIG,
    )

    assert cmd.wz_radps == 0.0
    assert math.hypot(cmd.vx_mps, cmd.vy_mps) > 0.0


def test_should_measure_negative_gap_when_red_cube_is_inside_the_scoop() -> None:
    gap_m = red_footprint_gap_m(POSE, ((0.59, 0.35),), geometry=CONFIG.geometry)

    assert gap_m < 0.0
