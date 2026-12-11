"""Independent nominal-chassis and point-to-plan checks for offline audit evidence."""

import math

from fleet_core.constants import (
    ARENA_HEIGHT_M,
    ARENA_WIDTH_M,
    ZONE_GREEN_LINE_X_M,
    ZONE_MAX_X_M,
    ZONE_MAX_Y_M,
    ZONE_MIN_Y_M,
)
from fleet_core.types import Pose2D

# Nominal report dimensions from docs/arena.md, not measured collision geometry.
CHASSIS_HALF_LENGTH_M = 0.186 / 2
CHASSIS_HALF_WIDTH_M = 0.161 / 2
CUBE_HALF_SIDE_M = 0.025 / 2
Point = tuple[float, float]


def chassis_corners(pose: Pose2D) -> tuple[Point, ...]:
    """Returns nominal chassis corners in arena meters at the supplied pose."""
    cos_theta = math.cos(pose.theta_rad)
    sin_theta = math.sin(pose.theta_rad)
    return tuple(
        (
            pose.x_m + x * cos_theta - y * sin_theta,
            pose.y_m + x * sin_theta + y * cos_theta,
        )
        for x, y in (
            (CHASSIS_HALF_LENGTH_M, CHASSIS_HALF_WIDTH_M),
            (CHASSIS_HALF_LENGTH_M, -CHASSIS_HALF_WIDTH_M),
            (-CHASSIS_HALF_LENGTH_M, -CHASSIS_HALF_WIDTH_M),
            (-CHASSIS_HALF_LENGTH_M, CHASSIS_HALF_WIDTH_M),
        )
    )


def inside_arena(point: Point) -> bool:
    """Checks physical floor bounds and the finite delivery notch in arena meters."""
    x_m, y_m = point
    in_main = 0 <= x_m <= ARENA_WIDTH_M and 0 <= y_m <= ARENA_HEIGHT_M
    in_notch = ARENA_WIDTH_M <= x_m <= ZONE_MAX_X_M and ZONE_MIN_Y_M <= y_m <= ZONE_MAX_Y_M
    return in_main or in_notch


def path_error_m(point: Point, path: tuple[Point, ...]) -> float | None:
    """Returns minimum distance to the advertised polyline, not its moving endpoint."""
    if not path:
        return None
    if len(path) == 1:
        return math.dist(point, path[0])
    distances = []
    for start, end in zip(path, path[1:], strict=False):
        dx = end[0] - start[0]
        dy = end[1] - start[1]
        length_sq = dx * dx + dy * dy
        fraction = 0.0
        if length_sq > 0:
            fraction = ((point[0] - start[0]) * dx + (point[1] - start[1]) * dy) / length_sq
            fraction = max(0.0, min(1.0, fraction))
        distances.append(math.dist(point, (start[0] + fraction * dx, start[1] + fraction * dy)))
    return min(distances)


def chassis_overlap(first: Pose2D, second: Pose2D) -> bool:
    """Checks sampled nominal chassis overlap with the separating-axis theorem."""
    first_corners = chassis_corners(first)
    second_corners = chassis_corners(second)
    return _polygons_overlap(first_corners, second_corners)


def _polygons_overlap(first_corners: tuple[Point, ...], second_corners: tuple[Point, ...]) -> bool:
    for polygon in (first_corners, second_corners):
        for start, end in zip(polygon, polygon[1:] + polygon[:1], strict=True):
            axis = (-(end[1] - start[1]), end[0] - start[0])
            first_projections = [x * axis[0] + y * axis[1] for x, y in first_corners]
            second_projections = [x * axis[0] + y * axis[1] for x, y in second_corners]
            first_before_second = max(first_projections) < min(second_projections)
            second_before_first = max(second_projections) < min(first_projections)
            if first_before_second or second_before_first:
                return False
    return True


def inside_delivery_zone(point: Point) -> bool:
    """Checks a simulated cube center against the finite delivery rectangle."""
    x_m, y_m = point
    return ZONE_GREEN_LINE_X_M <= x_m <= ZONE_MAX_X_M and ZONE_MIN_Y_M <= y_m <= ZONE_MAX_Y_M


def chassis_overlaps_cube(pose: Pose2D, cube_xy: Point) -> bool:
    """Checks sampled chassis contact with a nominal axis-aligned 2.5 cm cube."""
    cube_corners = tuple(
        (cube_xy[0] + x, cube_xy[1] + y)
        for x, y in (
            (CUBE_HALF_SIDE_M, CUBE_HALF_SIDE_M),
            (CUBE_HALF_SIDE_M, -CUBE_HALF_SIDE_M),
            (-CUBE_HALF_SIDE_M, -CUBE_HALF_SIDE_M),
            (-CUBE_HALF_SIDE_M, CUBE_HALF_SIDE_M),
        )
    )
    return _polygons_overlap(chassis_corners(pose), cube_corners)
