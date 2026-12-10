"""Pure geometry and scoop-envelope helpers for dead-reckoning carried cubes."""

import math
from collections.abc import Sequence

from overhead_core.constants import (
    CUBE_CARRY_MAX_AHEAD_M,
    CUBE_CARRY_MAX_BACKWARD_STEP_M,
    CUBE_CARRY_MAX_LATERAL_M,
    CUBE_CARRY_MIN_AHEAD_M,
)
from overhead_core.geometry import world_to_robot
from overhead_core.types import RobotPose


def robot_to_world(
    robot_pose: tuple[float, float, float],
    offset_xy: tuple[float, float],
) -> tuple[float, float]:
    """Transforms a robot-frame offset (ahead_m, lateral_m) to world meters.

    Args:
        robot_pose: Robot pose (x_m, y_m, theta_rad) in world coordinates.
        offset_xy: Offset (ahead_m, lateral_m) in REP 103 robot frame (x forward, y left).

    Returns:
        World coordinates (x_m, y_m) in meters.
    """
    robot_x, robot_y, robot_theta = robot_pose
    ahead_m, lateral_m = offset_xy
    cos_theta = math.cos(robot_theta)
    sin_theta = math.sin(robot_theta)
    world_x = robot_x + (ahead_m * cos_theta - lateral_m * sin_theta)
    world_y = robot_y + (ahead_m * sin_theta + lateral_m * cos_theta)
    return world_x, world_y


def robot_forward_step_m(
    prev_pose: RobotPose,
    curr_pose: RobotPose,
) -> float:
    """Computes signed displacement along the robot's heading between two frames.

    Args:
        prev_pose: Robot pose from the previous frame in world meters and radians.
        curr_pose: Robot pose from the current frame in world meters and radians.

    Returns:
        Signed displacement in meters along the robot's current heading (positive forward).
    """
    dx_m = curr_pose.x - prev_pose.x
    dy_m = curr_pose.y - prev_pose.y
    return math.cos(curr_pose.theta) * dx_m + math.sin(curr_pose.theta) * dy_m


def is_robot_reversing(
    prev_pose: RobotPose | None,
    curr_pose: RobotPose,
) -> bool:
    """Returns whether the robot moved backward beyond the carry-release threshold.

    Args:
        prev_pose: Robot pose from the previous frame, or None if newly observed.
        curr_pose: Robot pose from the current frame.

    Returns:
        True when the robot stepped backward by at least CUBE_CARRY_MAX_BACKWARD_STEP_M.
    """
    if prev_pose is None:
        return False

    forward_step_m = robot_forward_step_m(
        prev_pose,
        curr_pose,
    )
    return forward_step_m <= -CUBE_CARRY_MAX_BACKWARD_STEP_M


def find_scoop_carrier(
    cube_xy: tuple[float, float],
    robots: Sequence[RobotPose],
) -> tuple[str, tuple[float, float]] | None:
    """Finds the nearest robot carrying the cube inside its scoop envelope, if any.

    Args:
        cube_xy: Observed cube position (x_m, y_m) in world meters.
        robots: Sequence of robot poses in world meters and radians.

    Returns:
        Tuple of (robot_name, (ahead_m, lateral_m)) if the nearest robot has the cube
        inside the scoop envelope, or None otherwise.
    """
    if not robots:
        return None

    cube_x, cube_y = cube_xy
    nearest = min(
        robots,
        key=lambda robot: math.hypot(
            cube_x - robot.x,
            cube_y - robot.y,
        ),
    )
    ahead_m, lateral_m, _, _ = world_to_robot(
        (
            nearest.x,
            nearest.y,
            nearest.theta,
        ),
        cube_xy,
    )
    is_in_scoop = (
        CUBE_CARRY_MIN_AHEAD_M <= ahead_m <= CUBE_CARRY_MAX_AHEAD_M
        and abs(lateral_m) <= CUBE_CARRY_MAX_LATERAL_M
    )
    if not is_in_scoop:
        return None

    return (
        nearest.name,
        (
            ahead_m,
            lateral_m,
        ),
    )
