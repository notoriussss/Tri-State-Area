"""Bounds unseen movement since local world receipt, independently of next command."""

from fleet_core.footprint import is_border_motion_safe, is_red_motion_safe
from fleet_core.types import Pose2D, VelocityCmd


def test_should_reject_stale_border_pose_before_repeating_escape():
    assert not is_border_motion_safe(
        Pose2D(0.717457, 0.576295, -0.897385),
        VelocityCmd(-0.00148878, 0.07498522, 0),
        0.05,
        position_uncertainty_m=0.16 * 0.05,
        heading_uncertainty_rad=0.9 * 0.05,
    )


def test_should_reject_uncertain_red_clearance_even_when_new_command_points_away():
    assert not is_red_motion_safe(
        Pose2D(0.8, 0.355, 0),
        VelocityCmd(0.1, 0, 0),
        0.05,
        red_positions=((0.65, 0.355),),
        position_uncertainty_m=0.02,
    )
