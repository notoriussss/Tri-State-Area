"""Nominal observed straight-push geometry, never a reapproach or mission certificate.

The conservative front contact offset is derived from nominal chassis and cube
circumradius (the RELEASE_PUSH v4 model); it is not measured scoop retention.
Only zero arrival uncertainty is supported. Nonzero requested uncertainty fails
closed rather than being discarded. Runtime uncertainty/peer guards remain required.
"""

import math

from fleet_core.constants import (
    ARENA_HEIGHT_M,
    ARENA_WIDTH_M,
    CUBE_SIZE_M,
    MIN_OBSERVATION_CONFIDENCE,
    ROBOT_CHASSIS_LENGTH_M,
    ROBOT_CHASSIS_WIDTH_M,
    CubeColor,
)
from fleet_core.cube_guard import CubeEnvelopeConfig, is_cube_motion_safe, is_cube_pose_clear
from fleet_core.footprint import is_swept_footprint_inside
from fleet_core.navigation import Point2D, distance_point_to_segment
from fleet_core.types import CubeObservation, Pose2D, VelocityCmd

MIN_NON_TARGET_RESERVE_M = 0.03
CUBE_CIRCUMRADIUS_M = math.sqrt(2.0) * CUBE_SIZE_M / 2.0
NOMINAL_CONTACT_OFFSET_M = ROBOT_CHASSIS_LENGTH_M / 2.0 + CUBE_CIRCUMRADIUS_M
POINT_COMPONENT_COUNT = 2


def is_observed_push_corridor_safe(
    cube: CubeObservation,
    goal_xy: Point2D,
    *,
    other_cubes: tuple[CubeObservation, ...],
    approach_offset_m: float,
    reserve_m: float,
    arrival_reserve_m: float = 0.0,
) -> bool:
    """Checks complete fixed-yaw body and cargo sweeps in the main arena.

    Body geometry includes approach-to-contact travel; the cube moves only during
    the straight push, not while the empty robot closes the approach gap. Cube
    circumcircles bound arbitrary cube yaw. Requested non-target reserves larger
    than 30 mm are retained. Positive arrival reserves are unsupported and reject.
    This does not certify approach reachability, peer coordination or notch entry.
    """
    if not _valid(
        cube,
        goal_xy,
        other_cubes=other_cubes,
        approach_offset_m=approach_offset_m,
        reserve_m=reserve_m,
        arrival_reserve_m=arrival_reserve_m,
    ):
        return False
    start_xy = (cube.x_m, cube.y_m)
    length = math.dist(start_xy, goal_xy)
    if length == 0.0:
        return False
    heading = math.atan2(goal_xy[1] - cube.y_m, goal_xy[0] - cube.x_m)
    pose = Pose2D(
        cube.x_m - approach_offset_m * math.cos(heading),
        cube.y_m - approach_offset_m * math.sin(heading),
        heading,
    )
    travel = length + approach_offset_m - NOMINAL_CONTACT_OFFSET_M
    cmd = VelocityCmd(travel, 0.0, 0.0)
    envelope = CubeEnvelopeConfig(
        ROBOT_CHASSIS_LENGTH_M / 2.0,
        ROBOT_CHASSIS_WIDTH_M / 2.0,
        position_uncertainty_m=reserve_m,
    )
    cargo_margin = CUBE_CIRCUMRADIUS_M + reserve_m
    cargo_inside = all(
        cargo_margin <= x <= ARENA_WIDTH_M - cargo_margin
        and cargo_margin <= y <= ARENA_HEIGHT_M - cargo_margin
        for x, y in (start_xy, goal_xy)
    )
    cargo_clear = all(
        distance_point_to_segment((other.x_m, other.y_m), start_xy, goal_xy)
        > 2.0 * CUBE_CIRCUMRADIUS_M + reserve_m
        for other in other_cubes
    )
    return (
        cargo_inside
        and cargo_clear
        and is_swept_footprint_inside(pose, cmd, 1.0)
        and is_cube_pose_clear(pose, cubes=other_cubes, config=envelope)
        and is_cube_motion_safe(pose, cmd, 1.0, cubes=other_cubes, config=envelope)
    )


def _valid(
    cube: CubeObservation,
    goal: Point2D,
    *,
    other_cubes: tuple[CubeObservation, ...],
    approach_offset_m: float,
    reserve_m: float,
    arrival_reserve_m: float,
) -> bool:
    if len(goal) != POINT_COMPONENT_COUNT:
        return False
    cubes = (cube, *other_cubes)
    values = (
        *goal,
        approach_offset_m,
        reserve_m,
        arrival_reserve_m,
        *(value for c in cubes for value in (c.x_m, c.y_m, c.confidence)),
    )
    return (
        all(math.isfinite(value) for value in values)
        and cube.color in (CubeColor.BLUE, CubeColor.YELLOW)
        and MIN_OBSERVATION_CONFIDENCE <= cube.confidence <= 1.0
        and all(0.0 <= c.confidence <= 1.0 for c in other_cubes)
        and len({c.cube_id for c in cubes}) == len(cubes)
        and approach_offset_m >= NOMINAL_CONTACT_OFFSET_M
        and reserve_m >= MIN_NON_TARGET_RESERVE_M
        and arrival_reserve_m == 0.0
    )
