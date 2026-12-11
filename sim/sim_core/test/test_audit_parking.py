"""Independent parking acceptance does not trust a PARKED state label."""

from fleet_core.types import ZERO_VELOCITY_CMD, Pose2D, VelocityCmd
from sim_core.audit_parking import is_physically_parked


def test_should_reject_stationary_parked_label_far_from_parking_goal() -> None:
    assert not is_physically_parked(
        Pose2D(0.897, 0.356, 0), Pose2D(0.18, 0.18, 0), ZERO_VELOCITY_CMD
    )


def test_should_accept_stopped_pose_inside_position_and_heading_tolerances() -> None:
    assert is_physically_parked(Pose2D(0.20, 0.18, 0.05), Pose2D(0.18, 0.18, 0), ZERO_VELOCITY_CMD)
    assert not is_physically_parked(
        Pose2D(0.20, 0.18, 0.05), Pose2D(0.18, 0.18, 0), VelocityCmd(0.1, 0, 0)
    )
