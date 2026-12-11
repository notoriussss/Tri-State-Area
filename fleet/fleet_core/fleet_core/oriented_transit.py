"""Fixed-yaw holonomic ingress around a target without fictitious side contact."""

import math

from fleet_core.constants import (
    ARENA_HEIGHT_M,
    ARENA_WIDTH_M,
    ROBOT_CHASSIS_LENGTH_M,
    ROBOT_CHASSIS_WIDTH_M,
)
from fleet_core.cube_guard import CubeEnvelopeConfig, is_cube_motion_safe, is_cube_pose_clear
from fleet_core.footprint import is_swept_footprint_inside
from fleet_core.navigation import CircularObstacle, Point2D, distance_point_to_segment
from fleet_core.transit_grid import search_grid_transit
from fleet_core.types import CubeObservation, Pose2D, VelocityCmd


def plan_fixed_yaw_ingress(
    start: Pose2D,
    goal: Pose2D,
    *,
    target: CubeObservation,
    obstacles: tuple[CircularObstacle, ...],
    border_margin_m: float,
) -> tuple[Point2D, ...]:
    """Keeps actual yaw fixed and validates every target/body sweep on a finite grid.

    Other obstacles retain their existing circular planning margins. The target
    alone uses the documented oriented chassis/cube geometry at the final stance;
    no contact is authorized during this ingress. Runtime guards remain mandatory.
    """
    def clear(a: Point2D, b: Point2D) -> bool:
        return is_fixed_yaw_ingress_edge_clear(
            Pose2D(a[0], a[1], start.theta_rad), b, target=target, obstacles=obstacles
        )

    a, b = (start.x_m, start.y_m), (goal.x_m, goal.y_m)
    if clear(a, b):
        return (b,)
    return search_grid_transit(
        a,
        b,
        lower=(border_margin_m, border_margin_m),
        upper=(ARENA_WIDTH_M - border_margin_m, ARENA_HEIGHT_M - border_margin_m),
        segment_clear=clear,
    )


def is_fixed_yaw_ingress_edge_clear(
    start: Pose2D,
    end_xy: Point2D,
    *,
    target: CubeObservation,
    obstacles: tuple[CircularObstacle, ...],
) -> bool:
    """Checks one complete target-aware translation edge without running search.

    Yaw remains fixed at the observed start angle. The target uses the nominal
    chassis/cube sweep; all other obstacles retain their supplied circle radii.
    Static occupancy is checked for a zero-length edge. No target contact or
    rotation is authorized, and only physical floor bounds are applied here.
    """
    values = (
        start.x_m, start.y_m, start.theta_rad, *end_xy,
        target.x_m, target.y_m, target.confidence,
        *(value for circle in obstacles for value in circle),
    )
    if not all(math.isfinite(value) for value in values):
        return False
    if any(radius < 0.0 for _, _, radius in obstacles):
        return False
    a = (start.x_m, start.y_m)
    if any(
        distance_point_to_segment((x, y), a, end_xy) < radius for x, y, radius in obstacles
    ):
        return False
    cosine, sine = math.cos(start.theta_rad), math.sin(start.theta_rad)
    dx, dy = end_xy[0] - start.x_m, end_xy[1] - start.y_m
    cmd = VelocityCmd(cosine * dx + sine * dy, -sine * dx + cosine * dy, 0.0)
    if not is_swept_footprint_inside(start, cmd, 1.0):
        return False
    envelope = CubeEnvelopeConfig(ROBOT_CHASSIS_LENGTH_M / 2.0, ROBOT_CHASSIS_WIDTH_M / 2.0)
    if a == end_xy:
        return is_cube_pose_clear(start, cubes=(target,), config=envelope)
    return is_cube_motion_safe(start, cmd, 1.0, cubes=(target,), config=envelope)
