"""Checks oriented support bounds without treating every yaw error as arbitrary yaw."""

import math

from fleet_core.footprint import is_border_motion_safe
from fleet_core.types import Pose2D, VelocityCmd


def test_should_accept_position_only_uncertainty_with_known_tangential_heading():
    assert is_border_motion_safe(
        Pose2D(0.5, 0.61, 0),
        VelocityCmd(0.1, 0, 0),
        0.05,
        position_uncertainty_m=0.005,
    )


def test_should_accept_only_bounded_heading_that_fits_top_wall():
    pose, cmd = Pose2D(0.5, 0.61, 0), VelocityCmd(0.1, 0, 0)
    assert is_border_motion_safe(
        pose,
        cmd,
        0.05,
        position_uncertainty_m=0.005,
        heading_uncertainty_rad=0.02,
    )
    assert not is_border_motion_safe(
        pose,
        cmd,
        0.05,
        position_uncertainty_m=0.005,
        heading_uncertainty_rad=0.1,
    )


def test_should_accept_narrow_notch_only_when_entire_uncertain_box_fits():
    pose, cmd = Pose2D(1.15, 0.355, 0), VelocityCmd(0.01, 0, 0)
    assert is_border_motion_safe(
        pose,
        cmd,
        0.05,
        position_uncertainty_m=0.002,
        heading_uncertainty_rad=0.02,
    )
    assert not is_border_motion_safe(
        pose,
        cmd,
        0.05,
        position_uncertainty_m=0.002,
        heading_uncertainty_rad=0.04,
    )


def test_should_reject_outward_translation_and_broad_heading_uncertainty():
    assert not is_border_motion_safe(
        Pose2D(0.5, 0.61, 0),
        VelocityCmd(0, 0.1, 0),
        0.1,
        position_uncertainty_m=0.005,
    )
    assert not is_border_motion_safe(
        Pose2D(0.5, 0.61, 0),
        VelocityCmd(0.1, 0, 0),
        0.05,
        heading_uncertainty_rad=math.pi,
    )


def test_should_include_support_extrema_inside_heading_interval():
    assert not is_border_motion_safe(
        Pose2D(0.5, 0.5761, math.pi / 4),
        VelocityCmd(0.001, 0, 0),
        0.05,
        position_uncertainty_m=0.001,
        heading_uncertainty_rad=0.2,
    )


def test_should_reject_overflowing_uncertain_rotation():
    assert not is_border_motion_safe(
        Pose2D(0.5, 0.35, 0),
        VelocityCmd(0, 0, 1e308),
        1e308,
        position_uncertainty_m=0.001,
    )
