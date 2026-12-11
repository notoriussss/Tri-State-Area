"""Regressions for chassis envelope containment at the narrow delivery notch."""

from fleet_core.footprint import is_swept_footprint_inside
from fleet_core.types import Pose2D, VelocityCmd


def test_should_reject_notch_corner_clip_when_center_is_legal() -> None:
    assert not is_swept_footprint_inside(
        Pose2D(1.05825, 0.28650, 0.2625),
        VelocityCmd(0.12, 0.0, 0.0),
        0.5,
    )


def test_should_allow_centered_straight_delivery_when_chassis_fits_notch() -> None:
    assert is_swept_footprint_inside(
        Pose2D(1.05, 0.355, 0.0),
        VelocityCmd(0.12, 0.0, 0.0),
        0.5,
    )


def test_should_allow_inward_escape_when_body_stays_inside_arena() -> None:
    assert is_swept_footprint_inside(
        Pose2D(0.1, 0.35, 0.0),
        VelocityCmd(0.1, 0.0, 0.0),
        0.5,
    )
