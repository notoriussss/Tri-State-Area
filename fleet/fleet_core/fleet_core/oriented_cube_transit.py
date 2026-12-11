"""Fixed-yaw nominal chassis transit among all cubes with an explicit reserve.

This is empty-scoop geometry, not measured attachment dimensions or permission to
carry cargo. Peer occupancy remains circular; runtime motion guards still apply.
"""

import math

from fleet_core.constants import (
    ARENA_HEIGHT_M,
    ARENA_WIDTH_M,
    ROBOT_CHASSIS_LENGTH_M,
    ROBOT_CHASSIS_WIDTH_M,
)
from fleet_core.cube_guard import CubeEnvelopeConfig, is_cube_motion_safe, is_cube_pose_clear
from fleet_core.navigation import CircularObstacle, Point2D, distance_point_to_segment
from fleet_core.transit_grid import search_grid_transit
from fleet_core.types import CubeObservation, Pose2D, VelocityCmd

CIRCLE_COMPONENT_COUNT = 3
MIN_TRANSIT_RESERVE_M = 0.03
FIXED_YAW_NUMERICAL_TOLERANCE_RAD = 1e-12
CHASSIS_HALF_LENGTH_M = ROBOT_CHASSIS_LENGTH_M / 2.0
CHASSIS_HALF_WIDTH_M = ROBOT_CHASSIS_WIDTH_M / 2.0
CHASSIS_CIRCUMRADIUS_M = math.hypot(CHASSIS_HALF_LENGTH_M, CHASSIS_HALF_WIDTH_M)


def plan_fixed_yaw_cube_transit(
    start: Pose2D,
    goal: Pose2D,
    *,
    cubes: tuple[CubeObservation, ...],
    peer_obstacles: tuple[CircularObstacle, ...] = (),
    reserve_m: float = MIN_TRANSIT_RESERVE_M,
) -> tuple[Point2D, ...]:
    """Finds a finite-grid route with all cubes treated as non-contact obstacles.

    Every entire edge is checked; cube circumcircles and a swept rectangle bound
    are conservative for diagonal translation. Failure is not an infeasibility
    proof. Only the main arena is used, not the delivery notch. No yaw change is
    planned. The reserve is additional to nominal chassis and cube dimensions.
    """
    if not _valid_geometry(start, goal, cubes=cubes, peers=peer_obstacles, reserve_m=reserve_m):
        return ()

    def clear(a: Point2D, b: Point2D) -> bool:
        return is_fixed_yaw_cube_edge_clear(
            Pose2D(*a, start.theta_rad), Pose2D(*b, start.theta_rad),
            cubes=cubes, peer_obstacles=peer_obstacles, reserve_m=reserve_m,
        )

    a, b = (start.x_m, start.y_m), (goal.x_m, goal.y_m)
    if clear(a, b):
        return (b,)
    extent_x, extent_y = _reserved_extents(start.theta_rad, reserve_m)
    return search_grid_transit(
        a, b, lower=(extent_x, extent_y),
        upper=(ARENA_WIDTH_M - extent_x, ARENA_HEIGHT_M - extent_y),
        segment_clear=clear,
    )


def is_fixed_yaw_cube_edge_clear(
    start: Pose2D,
    goal: Pose2D,
    *,
    cubes: tuple[CubeObservation, ...],
    peer_obstacles: tuple[CircularObstacle, ...] = (),
    reserve_m: float = MIN_TRANSIT_RESERVE_M,
) -> bool:
    """Proves reserved chassis clearance for a whole fixed-yaw translation segment.

    Peers use the greater of caller combined-center radius and two nominal chassis
    circumradii plus reserve. No target/contact exception or separating recovery
    is granted. This does not validate physical scoop extent or heading accuracy.
    """
    if not _valid_geometry(start, goal, cubes=cubes, peers=peer_obstacles, reserve_m=reserve_m):
        return False
    extent_x, extent_y = _reserved_extents(start.theta_rad, reserve_m)
    if any(
        not (extent_x <= pose.x_m <= ARENA_WIDTH_M - extent_x
             and extent_y <= pose.y_m <= ARENA_HEIGHT_M - extent_y)
        for pose in (start, goal)
    ):
        return False
    a, b = (start.x_m, start.y_m), (goal.x_m, goal.y_m)
    peer_floor = 2.0 * CHASSIS_CIRCUMRADIUS_M + reserve_m
    if any(
        distance_point_to_segment((x, y), a, b) <= max(radius, peer_floor)
        for x, y, radius in peer_obstacles
    ):
        return False
    envelope = CubeEnvelopeConfig(
        CHASSIS_HALF_LENGTH_M, CHASSIS_HALF_WIDTH_M, position_uncertainty_m=reserve_m
    )
    if not is_cube_pose_clear(start, cubes=cubes, config=envelope):
        return False
    cosine, sine = math.cos(start.theta_rad), math.sin(start.theta_rad)
    dx, dy = goal.x_m - start.x_m, goal.y_m - start.y_m
    cmd = VelocityCmd(cosine * dx + sine * dy, -sine * dx + cosine * dy, 0.0)
    return is_cube_motion_safe(start, cmd, 1.0, cubes=cubes, config=envelope)


def _reserved_extents(theta_rad: float, reserve_m: float) -> Point2D:
    cosine, sine = abs(math.cos(theta_rad)), abs(math.sin(theta_rad))
    return (
        cosine * CHASSIS_HALF_LENGTH_M + sine * CHASSIS_HALF_WIDTH_M + reserve_m,
        sine * CHASSIS_HALF_LENGTH_M + cosine * CHASSIS_HALF_WIDTH_M + reserve_m,
    )


def _valid_geometry(
    start: Pose2D,
    goal: Pose2D,
    *,
    cubes: tuple[CubeObservation, ...],
    peers: tuple[CircularObstacle, ...],
    reserve_m: float,
) -> bool:
    if any(len(circle) != CIRCLE_COMPONENT_COUNT for circle in peers):
        return False
    values = (
        start.x_m, start.y_m, start.theta_rad, goal.x_m, goal.y_m, goal.theta_rad,
        goal.theta_rad - start.theta_rad, reserve_m,
        *(value for cube in cubes for value in (cube.x_m, cube.y_m, cube.confidence)),
        *(value for circle in peers for value in circle),
    )
    return (
        all(math.isfinite(value) for value in values)
        and reserve_m >= MIN_TRANSIT_RESERVE_M
        and abs(math.remainder(goal.theta_rad - start.theta_rad, math.tau))
        <= FIXED_YAW_NUMERICAL_TOLERANCE_RAD
        and all(radius >= 0.0 for _, _, radius in peers)
        and all(0.0 <= cube.confidence <= 1.0 for cube in cubes)
        and len({cube.cube_id for cube in cubes}) == len(cubes)
    )
