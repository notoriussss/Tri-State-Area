"""Camera field-of-view bounds check for the robot's rear marker arrow."""

import math
from dataclasses import dataclass

from fleet_core.constants import (
    CAMERA_VIEW_X_MAX_M,
    CAMERA_VIEW_X_MIN_M,
    CAMERA_VIEW_Y_MAX_M,
    CAMERA_VIEW_Y_MIN_M,
    REAR_ARROW_MARGIN_M,
    ROBOT_CHASSIS_LENGTH_M,
    ROBOT_CHASSIS_WIDTH_M,
)
from fleet_core.navigation import Point2D
from fleet_core.types import Pose2D


@dataclass(frozen=True)
class CameraView:
    """Arena-frame rectangular bounds visible to the overhead camera."""

    x_min_m: float = CAMERA_VIEW_X_MIN_M
    x_max_m: float = CAMERA_VIEW_X_MAX_M
    y_min_m: float = CAMERA_VIEW_Y_MIN_M
    y_max_m: float = CAMERA_VIEW_Y_MAX_M


DEFAULT_CAMERA_VIEW = CameraView()


def rear_arrow_points(pose: Pose2D) -> tuple[Point2D, Point2D, Point2D]:
    """Returns the rear centre and both lateral corners of the marker arrow.

    Args:
        pose: Robot pose in the arena frame, meters and radians.

    Returns:
        Tuple of (rear_center, rear_left_corner, rear_right_corner) in meters.
    """
    half_len_m = ROBOT_CHASSIS_LENGTH_M / 2.0
    half_width_m = ROBOT_CHASSIS_WIDTH_M / 2.0
    cos_theta = math.cos(pose.theta_rad)
    sin_theta = math.sin(pose.theta_rad)
    rear_cx = pose.x_m - cos_theta * half_len_m
    rear_cy = pose.y_m - sin_theta * half_len_m
    lat_dx = -sin_theta * half_width_m
    lat_dy = cos_theta * half_width_m
    return (
        (rear_cx, rear_cy),
        (rear_cx + lat_dx, rear_cy + lat_dy),
        (rear_cx - lat_dx, rear_cy - lat_dy),
    )


def is_rear_inside_camera_view(
    pose: Pose2D,
    *,
    view: CameraView = DEFAULT_CAMERA_VIEW,
    margin_m: float = REAR_ARROW_MARGIN_M,
) -> bool:
    """Returns True when the rear centre and both corners stay inside the camera view.

    Args:
        pose: Robot pose in the arena frame, meters and radians.
        view: Visible camera bounds in arena meters.
        margin_m: Required clearance inside each camera edge in meters.

    Returns:
        True when all three rear arrow points fall inside the margined bounds.
    """
    for px_m, py_m in rear_arrow_points(pose):
        inside_x = view.x_min_m + margin_m <= px_m <= view.x_max_m - margin_m
        inside_y = view.y_min_m + margin_m <= py_m <= view.y_max_m - margin_m
        if not (inside_x and inside_y):
            return False

    return True
