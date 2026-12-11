"""Tests nominal swept chassis bounds independently of center-only planning."""

import math

import pytest
from fleet_core.footprint import is_border_motion_safe
from fleet_core.types import Pose2D, VelocityCmd


@pytest.mark.parametrize(
    "pose,cmd,expected",
    [
        (Pose2D(0.5, 0.35, 0), VelocityCmd(0.1, 0, 0), True),
        (Pose2D(1.0582537, 0.286498, 0.2625), VelocityCmd(0.12, 0, 0), False),
        (Pose2D(1.0574, 0.41996, -0.24375), VelocityCmd(0.12, 0, 0), False),
        (Pose2D(1.10, 0.355, 0), VelocityCmd(0.1, 0, 0), True),
        (Pose2D(0.08, 0.35, 0), VelocityCmd(0.1, 0, 0), True),
        (Pose2D(0.08, 0.35, 0), VelocityCmd(-0.1, 0, 0), False),
        (Pose2D(0.11, 0.35, 0), VelocityCmd(0, 0, math.pi), False),
        (Pose2D(0.5, 0.35, float("nan")), VelocityCmd(0, 0, 0), False),
        (Pose2D(0.5, 0.35, 0), VelocityCmd(float("inf"), 0, 0), False),
    ],
)
def test_should_validate_swept_chassis(pose, cmd, expected):
    assert is_border_motion_safe(pose, cmd, 0.5) is expected


def test_should_accept_zero_command_without_moving_outside_pose():
    assert is_border_motion_safe(Pose2D(0.08, 0.35, 0), VelocityCmd(0, 0, 0), 0.05)
