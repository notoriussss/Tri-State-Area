"""Deterministic stage-aware holding that leaves a peer's reacquisition route open."""

import math

from fleet_core.constants import (
    ARENA_HEIGHT_M,
    ARENA_WIDTH_M,
    DEFAULT_ANGLE_DEADBAND_RAD,
    DEFAULT_POS_DEADBAND_M,
    MIN_OBSERVATION_CONFIDENCE,
    PEER_COLLISION_ALERT_M,
    PEER_PLAN_TIMEOUT_S,
    ROBOT_CHASSIS_LENGTH_M,
    ROBOT_CHASSIS_WIDTH_M,
    CubeColor,
    PlannerState,
    RobotName,
)
from fleet_core.cube_guard import CubeEnvelopeConfig, is_cube_pose_clear
from fleet_core.navigation import (
    CircularObstacle,
    NavigationConfig,
    Point2D,
    distance_point_to_segment,
    plan_transit_waypoints,
)
from fleet_core.oriented_transit import plan_fixed_yaw_ingress
from fleet_core.peer_intent import HOLD_PEER_CLEARANCE_M
from fleet_core.reapproach_transition import MIN_NON_TARGET_RESERVE_M, plan_reapproach_transition
from fleet_core.types import CubeObservation, PlanSnapshot, Pose2D

HOLD_ROUTE_RESERVE_M = HOLD_PEER_CLEARANCE_M + DEFAULT_POS_DEADBAND_M
HOLD_ARRIVAL_DISK_M = max(DEFAULT_POS_DEADBAND_M, MIN_NON_TARGET_RESERVE_M)
NOMINAL_STANCE_ROUNDOFF_M = 1e-9


def select_cooperative_hold(
    own_pose: Pose2D,
    current: Pose2D,
    *,
    peer_pose: Pose2D,
    peer_plan: PlanSnapshot,
    cubes: tuple[CubeObservation, ...],
    navigation: NavigationConfig,
    now_s: float,
    peer_release_distance_assumption_m: float | None = None,
) -> Pose2D:
    """Keeps a valid hold sticky, or finds a finite mutually reachable alternative.

    A fresh plan is an intention, not proof of immobility. Both controllers must
    retain the independent maximum-speed peer sweep guard while relocating.
    An explicit peer release-distance assumption enables at most one expensive
    release/reapproach fallback. None disables it; the helper never guesses peer
    configuration. The result remains a conditional holding proposal, not peer
    motion permission or observed arrival. The actual peer must revalidate.
    """
    if not 0.0 <= now_s - peer_plan.received_at_s <= PEER_PLAN_TIMEOUT_S:
        return current
    peer_goal = peer_plan.target_pose
    route = ((peer_pose.x_m, peer_pose.y_m), *peer_plan.path, (peer_goal.x_m, peer_goal.y_m))
    radius = navigation.red_transit_radius_m
    circles = tuple((cube.x_m, cube.y_m, radius) for cube in cubes)

    def available(hold: Pose2D) -> bool:
        point = (hold.x_m, hold.y_m)
        return all(math.dist(point, (x, y)) >= r for x, y, r in circles) and all(
            distance_point_to_segment(point, a, b) >= HOLD_ROUTE_RESERVE_M
            for a, b in zip(route, route[1:], strict=False)
        )

    if available(current):
        return current
    inset = min(current.x_m, current.y_m, ARENA_HEIGHT_M - current.y_m)
    candidates = cooperative_hold_candidates(inset)
    candidates = tuple(
        sorted(candidates, key=lambda p: math.hypot(p.x_m - own_pose.x_m, p.y_m - own_pose.y_m))
    )
    target = next((cube for cube in cubes if cube.cube_id == peer_plan.target_cube_id), None)
    release_target = _release_target(
        peer_plan, cubes, navigation, assumption=peer_release_distance_assumption_m
    )
    fallback_used = False
    for candidate in candidates:
        if not available(candidate):
            continue
        own_route = plan_transit_waypoints(
            (own_pose.x_m, own_pose.y_m),
            (candidate.x_m, candidate.y_m),
            (*circles, (peer_pose.x_m, peer_pose.y_m, PEER_COLLISION_ALERT_M)),
            config=navigation,
        )
        if not own_route:
            continue
        peer_obstacles = tuple(
            (cube.x_m, cube.y_m, radius)
            for cube in cubes
            if target is None or cube.cube_id != target.cube_id
        ) + ((candidate.x_m, candidate.y_m, HOLD_PEER_CLEARANCE_M),)
        peer_route = _ordinary_peer_route(
            peer_pose,
            peer_goal,
            target=target,
            obstacles=peer_obstacles,
            navigation=navigation,
        )
        if peer_route:
            return candidate
        if (
            not fallback_used
            and release_target is not None
            and _holding_arrival_region_clear(candidate, cubes)
        ):
            fallback_used = True
            assert peer_release_distance_assumption_m is not None
            proposal = plan_reapproach_transition(
                peer_pose,
                release_target,
                peer_goal,
                other_cubes=tuple(cube for cube in cubes if cube.cube_id != release_target.cube_id),
                peer_obstacles=(
                    (candidate.x_m, candidate.y_m, HOLD_PEER_CLEARANCE_M + HOLD_ARRIVAL_DISK_M),
                ),
                reserve_m=MIN_NON_TARGET_RESERVE_M,
                backoff_distance_m=peer_release_distance_assumption_m,
            )
            if proposal is not None:
                return candidate
    return current


def _ordinary_peer_route(
    peer_pose: Pose2D,
    peer_goal: Pose2D,
    *,
    target: CubeObservation | None,
    obstacles: tuple[CircularObstacle, ...],
    navigation: NavigationConfig,
) -> tuple[Point2D, ...]:
    if target is not None:
        return plan_fixed_yaw_ingress(
            Pose2D(peer_pose.x_m, peer_pose.y_m, peer_goal.theta_rad),
            peer_goal,
            target=target,
            obstacles=obstacles,
            border_margin_m=navigation.border_margin_m,
        )
    return plan_transit_waypoints(
        (peer_pose.x_m, peer_pose.y_m),
        (peer_goal.x_m, peer_goal.y_m),
        obstacles,
        config=navigation,
    )


def _release_target(
    peer: PlanSnapshot,
    cubes: tuple[CubeObservation, ...],
    navigation: NavigationConfig,
    *,
    assumption: float | None,
) -> CubeObservation | None:
    """Requires explicit valid release assumptions and an actual nominal next stance."""
    if (
        assumption is None
        or not math.isfinite(assumption)
        or assumption < 0.0
        or peer.state != PlannerState.PUSH
        or len({cube.cube_id for cube in cubes}) != len(cubes)
    ):
        return None
    expected = {RobotName.PHINEAS.value: CubeColor.BLUE, RobotName.FERB.value: CubeColor.YELLOW}
    target = next((cube for cube in cubes if cube.cube_id == peer.target_cube_id), None)
    if (
        target is None
        or target.color != expected.get(peer.name)
        or not MIN_OBSERVATION_CONFIDENCE <= target.confidence <= 1.0
    ):
        return None
    goal = peer.target_pose
    values = (goal.x_m, goal.y_m, goal.theta_rad, target.x_m, target.y_m)
    if not all(math.isfinite(value) for value in values):
        return None
    expected_x = goal.x_m + navigation.approach_offset_m * math.cos(goal.theta_rad)
    expected_y = goal.y_m + navigation.approach_offset_m * math.sin(goal.theta_rad)
    return (
        target
        if math.hypot(expected_x - target.x_m, expected_y - target.y_m)
        <= (NOMINAL_STANCE_ROUNDOFF_M)
        else None
    )


def _holding_arrival_region_clear(hold: Pose2D, cubes: tuple[CubeObservation, ...]) -> bool:
    """Bounds the full arrival disk and default yaw deadband, not just a hold point."""
    half_length, half_width = ROBOT_CHASSIS_LENGTH_M / 2.0, ROBOT_CHASSIS_WIDTH_M / 2.0
    # Catalogue yaw is zero. Bound |cos| by1 and |sin| bysin(deadband),
    # retaining the entire arrival disk inside the main arena (not the notch).
    extent_x = half_length + half_width * math.sin(DEFAULT_ANGLE_DEADBAND_RAD) + HOLD_ARRIVAL_DISK_M
    extent_y = half_width + half_length * math.sin(DEFAULT_ANGLE_DEADBAND_RAD) + HOLD_ARRIVAL_DISK_M
    return (
        hold.theta_rad == 0.0
        and extent_x <= hold.x_m <= ARENA_WIDTH_M - extent_x
        and extent_y <= hold.y_m <= ARENA_HEIGHT_M - extent_y
        and is_cube_pose_clear(
            hold,
            cubes=cubes,
            config=CubeEnvelopeConfig(
                half_length,
                half_width,
                position_uncertainty_m=HOLD_ARRIVAL_DISK_M,
                heading_uncertainty_rad=DEFAULT_ANGLE_DEADBAND_RAD,
            ),
        )
    )


def cooperative_hold_candidates(inset_m: float) -> tuple[Pose2D, ...]:
    """Returns the shared finite holding catalogue, not arbitrary stationary positions."""
    return (
        Pose2D(inset_m, inset_m, 0.0),
        Pose2D(inset_m, ARENA_HEIGHT_M - inset_m, 0.0),
        Pose2D(ARENA_WIDTH_M / 2.0, inset_m, 0.0),
        Pose2D(ARENA_WIDTH_M / 2.0, ARENA_HEIGHT_M - inset_m, 0.0),
        Pose2D(ARENA_WIDTH_M - inset_m, inset_m, 0.0),
        Pose2D(ARENA_WIDTH_M - inset_m, ARENA_HEIGHT_M - inset_m, 0.0),
    )
