"""Regressions for red-cube swept chassis protection on every command path."""

from fleet_core.footprint import is_red_motion_safe
from fleet_core.types import Pose2D, VelocityCmd


def test_should_stop_reverse_toward_red_at_existing_clearance():
    assert not is_red_motion_safe(
        Pose2D(0.8, 0.355, 0), VelocityCmd(-0.12, 0, 0), 0.05, red_positions=((0.68, 0.355),)
    )


def test_should_allow_straight_separating_escape_from_close_red():
    assert is_red_motion_safe(
        Pose2D(0.8, 0.355, 0), VelocityCmd(0.12, 0, 0), 0.05, red_positions=((0.68, 0.355),)
    )


def test_should_reject_between_endpoint_red_crossing():
    assert not is_red_motion_safe(
        Pose2D(0.3, 0.35, 0), VelocityCmd(0.8, 0, 0), 0.5, red_positions=((0.5, 0.35),)
    )


def test_should_reject_rotation_when_nominal_envelope_overlaps_red():
    assert not is_red_motion_safe(
        Pose2D(0.8, 0.355, 0), VelocityCmd(0, 0, 0.5), 0.05, red_positions=((0.68, 0.355),)
    )


def test_should_fail_closed_for_invalid_red_geometry():
    assert not is_red_motion_safe(
        Pose2D(0.3, 0.35, 0), VelocityCmd(0.1, 0, 0), 0.05, red_positions=((float("nan"), 0.35),)
    )


def test_should_reject_radially_separating_motion_without_a_chassis_axis_gap():
    assert not is_red_motion_safe(
        Pose2D(0.606, 0.43, 0),
        VelocityCmd(-0.01, 0.02, 0),
        0.05,
        red_positions=((0.5, 0.35),),
    )


def test_should_reject_reverse_motion_toward_red_cube_behind() -> None:
    is_safe = is_red_motion_safe(
        Pose2D(0.60, 0.35, 0.0),
        VelocityCmd(-0.12, 0.0, 0.0),
        0.05,
        red_positions=((0.47, 0.35),),
    )

    assert is_safe is False


def test_should_reject_lateral_motion_toward_red_cube_at_side() -> None:
    is_safe = is_red_motion_safe(
        Pose2D(0.60, 0.35, 0.0),
        VelocityCmd(0.0, 0.12, 0.0),
        0.05,
        red_positions=((0.60, 0.48),),
    )

    assert is_safe is False
