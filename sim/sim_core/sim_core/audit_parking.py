"""Independent geometric parking acceptance, separate from planner state names."""

import math

from fleet_core.constants import DEFAULT_ANGLE_DEADBAND_RAD, DEFAULT_POS_DEADBAND_M
from fleet_core.types import ZERO_VELOCITY_CMD, Pose2D, VelocityCmd


def is_physically_parked(
    pose: Pose2D,
    goal: Pose2D,
    command: VelocityCmd,
    *,
    position_tolerance_m: float = DEFAULT_POS_DEADBAND_M,
    heading_tolerance_rad: float = DEFAULT_ANGLE_DEADBAND_RAD,
) -> bool:
    """Checks true pose against declared parking tolerances and an exactly stopped command."""
    distance_m = math.hypot(pose.x_m - goal.x_m, pose.y_m - goal.y_m)
    angle_rad = abs(
        math.atan2(
            math.sin(pose.theta_rad - goal.theta_rad), math.cos(pose.theta_rad - goal.theta_rad)
        )
    )
    return (
        distance_m <= position_tolerance_m
        and angle_rad <= heading_tolerance_rad
        and command == ZERO_VELOCITY_CMD
    )
