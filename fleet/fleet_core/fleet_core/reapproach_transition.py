"""Bounded nominal release/reapproach proposals with explicit executable phases.

No commands or contact authorization are returned. An executor must revalidate
observations and every runtime guard before each phase. This is not robustness
against an arrival-error disk, a measured scoop model, or a feasibility proof.
"""

import math
from dataclasses import dataclass
from enum import StrEnum

from fleet_core.constants import (
    ARENA_HEIGHT_M,
    ARENA_WIDTH_M,
    DEFAULT_RECOVER_BACKUP_M,
    ROBOT_CHASSIS_LENGTH_M,
    ROBOT_CHASSIS_WIDTH_M,
    VIRTUAL_BORDER_MARGIN_M,
    CubeColor,
)
from fleet_core.cube_guard import CubeEnvelopeConfig, is_cube_motion_safe, is_cube_pose_clear
from fleet_core.footprint import is_swept_footprint_inside
from fleet_core.navigation import CircularObstacle, distance_point_to_segment
from fleet_core.transit_grid import search_grid_transit
from fleet_core.types import CubeObservation, Pose2D, VelocityCmd

MIN_NON_TARGET_RESERVE_M = 0.03
STAGING_FRACTIONS = (0.25, 0.5, 0.75)
GRID_BORDER_MARGIN_M = VIRTUAL_BORDER_MARGIN_M
CIRCLE_COMPONENT_COUNT = 3
GEOMETRY_ROUNDOFF_TOLERANCE = 1e-12
MAX_STAGING_CANDIDATES = 1 + len(STAGING_FRACTIONS) ** 2
CHASSIS_HALF_LENGTH_M = ROBOT_CHASSIS_LENGTH_M / 2.0
CHASSIS_HALF_WIDTH_M = ROBOT_CHASSIS_WIDTH_M / 2.0
PEER_RADIUS_FLOOR_M = 2.0 * math.hypot(CHASSIS_HALF_LENGTH_M, CHASSIS_HALF_WIDTH_M)


class ReapproachKind(StrEnum):
    """Required ordered phases; none implicitly authorizes a push."""

    BACKOFF = "backoff"
    TRANSLATE_TO_TURN = "translate_to_turn"
    ROTATE = "rotate"
    TARGET_INGRESS = "target_ingress"


@dataclass(frozen=True)
class ReapproachStage:
    """Immutable arena-frame geometry; rotation uses the shortest signed yaw arc."""

    kind: ReapproachKind
    start: Pose2D
    waypoints: tuple[Pose2D, ...]


@dataclass(frozen=True)
class ReapproachPlan:
    """Validates immutable ordered geometry, not scene safety or motion authority."""

    stages: tuple[ReapproachStage, ...]

    def __post_init__(self) -> None:
        """Rejects discontinuous, nonfinite or phase-inconsistent worker payloads."""
        if not isinstance(self.stages, tuple) or len(self.stages) != len(ReapproachKind):
            raise ValueError("Reapproach requires the four immutable phases")
        previous = None
        for stage, expected in zip(self.stages, ReapproachKind, strict=True):
            if (
                not isinstance(stage, ReapproachStage)
                or stage.kind is not expected
                or not isinstance(stage.waypoints, tuple)
                or not stage.waypoints
                or (previous is not None and stage.start != previous)
            ):
                raise ValueError("Reapproach phases must be ordered and continuous")
            current = stage.start
            for end in stage.waypoints:
                if not _phase_geometry_valid(current, end, expected):
                    raise ValueError("Reapproach phase contains invalid geometry")
                current = end
            previous = current


def _phase_geometry_valid(start: Pose2D, end: Pose2D, kind: ReapproachKind) -> bool:
    if (
        not isinstance(start, Pose2D)
        or not isinstance(end, Pose2D)
        or not isinstance(kind, ReapproachKind)
    ):
        return False
    if not all(
        math.isfinite(value)
        for pose in (start, end)
        for value in (pose.x_m, pose.y_m, pose.theta_rad)
    ):
        return False
    if kind == ReapproachKind.ROTATE:
        return start.x_m == end.x_m and start.y_m == end.y_m
    if abs(math.remainder(end.theta_rad - start.theta_rad, math.tau)) > GEOMETRY_ROUNDOFF_TOLERANCE:
        return False
    if kind == ReapproachKind.BACKOFF:
        dx, dy = end.x_m - start.x_m, end.y_m - start.y_m
        cosine, sine = math.cos(start.theta_rad), math.sin(start.theta_rad)
        return (
            cosine * dx + sine * dy <= GEOMETRY_ROUNDOFF_TOLERANCE
            and abs(-sine * dx + cosine * dy) <= GEOMETRY_ROUNDOFF_TOLERANCE
        )
    return True


def is_reapproach_leg_safe(
    start: Pose2D,
    end: Pose2D,
    *,
    kind: ReapproachKind,
    target: CubeObservation,
    other_cubes: tuple[CubeObservation, ...],
    peer_obstacles: tuple[CircularObstacle, ...] = (),
    reserve_m: float = MIN_NON_TARGET_RESERVE_M,
) -> bool:
    """Checks one complete actual connector or rotation without search or contact.

    Translating connectors use actual fixed yaw; rotation endpoints must share
    actual position. This nominal geometry gate supplements, never replaces,
    runtime uncertainty/command guards. Invalid phase geometry fails closed.
    """
    if not _phase_geometry_valid(start, end, kind) or not _valid(
        start,
        end,
        target,
        others=other_cubes,
        peers=peer_obstacles,
        reserve=reserve_m,
    ):
        return False
    return _Scene(target, other_cubes, peer_obstacles, reserve_m).clear(
        start,
        end,
        rotation=kind == ReapproachKind.ROTATE,
    )


@dataclass(frozen=True)
class _Scene:
    target: CubeObservation
    others: tuple[CubeObservation, ...]
    peers: tuple[CircularObstacle, ...]
    reserve_m: float

    def clear(self, start: Pose2D, end: Pose2D, *, rotation: bool = False) -> bool:
        """Checks the complete analytic sweep, not sampled intermediate poses."""
        dx, dy = end.x_m - start.x_m, end.y_m - start.y_m
        cosine, sine = math.cos(start.theta_rad), math.sin(start.theta_rad)
        cmd = VelocityCmd(
            cosine * dx + sine * dy,
            -sine * dx + cosine * dy,
            math.remainder(end.theta_rad - start.theta_rad, math.tau) if rotation else 0.0,
        )
        a, b = (start.x_m, start.y_m), (end.x_m, end.y_m)
        if any(
            distance_point_to_segment((x, y), a, b)
            < max(
                radius,
                PEER_RADIUS_FLOOR_M + self.reserve_m,
            )
            for x, y, radius in self.peers
        ):
            return False
        reserved = CubeEnvelopeConfig(
            CHASSIS_HALF_LENGTH_M,
            CHASSIS_HALF_WIDTH_M,
            position_uncertainty_m=self.reserve_m,
        )
        exact = CubeEnvelopeConfig(CHASSIS_HALF_LENGTH_M, CHASSIS_HALF_WIDTH_M)
        return (
            is_swept_footprint_inside(start, cmd, 1.0)
            and is_cube_pose_clear(start, cubes=self.others, config=reserved)
            and is_cube_pose_clear(start, cubes=(self.target,), config=exact)
            and is_cube_motion_safe(start, cmd, 1.0, cubes=self.others, config=reserved)
            and is_cube_motion_safe(start, cmd, 1.0, cubes=(self.target,), config=exact)
        )

    def route(self, start: Pose2D, end: Pose2D) -> tuple[Pose2D, ...]:
        """Uses the existing bounded grid, validating every fixed-yaw edge."""

        def clear(a: tuple[float, float], b: tuple[float, float]) -> bool:
            return self.clear(Pose2D(*a, start.theta_rad), Pose2D(*b, start.theta_rad))

        points = search_grid_transit(
            (start.x_m, start.y_m),
            (end.x_m, end.y_m),
            lower=(GRID_BORDER_MARGIN_M, GRID_BORDER_MARGIN_M),
            upper=(ARENA_WIDTH_M - GRID_BORDER_MARGIN_M, ARENA_HEIGHT_M - GRID_BORDER_MARGIN_M),
            segment_clear=clear,
        )
        return tuple(Pose2D(*point, start.theta_rad) for point in points)


def plan_reapproach_transition(
    start: Pose2D,
    target: CubeObservation,
    next_approach: Pose2D,
    *,
    other_cubes: tuple[CubeObservation, ...],
    peer_obstacles: tuple[CircularObstacle, ...] = (),
    reserve_m: float = MIN_NON_TARGET_RESERVE_M,
    backoff_distance_m: float = DEFAULT_RECOVER_BACKUP_M,
) -> tuple[ReapproachStage, ...] | None:
    """Proposes release, fixed-yaw staging, actual rotation and target ingress.

    The bounded catalogue is retreat plus nine arena-fraction positions. Each
    alternative uses at most two existing finite-grid searches. Failure means no
    candidate found, not physical impossibility. Non-target clearance cannot be
    reduced below 30 mm. The released target keeps nominal non-contact geometry
    rather than the unrelated non-target reserve. Floor checks retain hard bounds.
    Backoff is captured explicitly; zero skips repeated release after an observed
    successful backoff. The caller must establish that release, not infer it here.
    """
    if not _valid(
        start, next_approach, target, others=other_cubes, peers=peer_obstacles, reserve=reserve_m
    ):
        return None
    if not math.isfinite(backoff_distance_m) or backoff_distance_m < 0.0:
        return None
    scene = _Scene(target, other_cubes, peer_obstacles, reserve_m)
    retreat = Pose2D(
        start.x_m - backoff_distance_m * math.cos(start.theta_rad),
        start.y_m - backoff_distance_m * math.sin(start.theta_rad),
        start.theta_rad,
    )
    if not scene.clear(start, retreat):
        return None
    candidates = (retreat,) + tuple(
        Pose2D(x * ARENA_WIDTH_M, y * ARENA_HEIGHT_M, start.theta_rad)
        for x in STAGING_FRACTIONS
        for y in STAGING_FRACTIONS
    )
    for staging in candidates:
        turned = Pose2D(staging.x_m, staging.y_m, next_approach.theta_rad)
        if not scene.clear(staging, turned, rotation=True):
            continue
        translation = scene.route(retreat, staging)
        if not translation:
            continue
        ingress = scene.route(turned, next_approach)
        if ingress:
            return (
                ReapproachStage(ReapproachKind.BACKOFF, start, (retreat,)),
                ReapproachStage(ReapproachKind.TRANSLATE_TO_TURN, retreat, translation),
                ReapproachStage(ReapproachKind.ROTATE, staging, (turned,)),
                ReapproachStage(ReapproachKind.TARGET_INGRESS, turned, ingress),
            )
    return None


def _valid(
    start: Pose2D,
    goal: Pose2D,
    target: CubeObservation,
    *,
    others: tuple[CubeObservation, ...],
    peers: tuple[CircularObstacle, ...],
    reserve: float,
) -> bool:
    if any(len(peer) != CIRCLE_COMPONENT_COUNT for peer in peers):
        return False
    cubes = (target, *others)
    values = (
        start.x_m,
        start.y_m,
        start.theta_rad,
        goal.x_m,
        goal.y_m,
        goal.theta_rad,
        reserve,
        *(value for cube in cubes for value in (cube.x_m, cube.y_m, cube.confidence)),
        *(value for peer in peers for value in peer),
    )
    return (
        all(math.isfinite(value) for value in values)
        and reserve >= MIN_NON_TARGET_RESERVE_M
        and target.color in (CubeColor.BLUE, CubeColor.YELLOW)
        and len({cube.cube_id for cube in cubes}) == len(cubes)
        and all(0.0 <= cube.confidence <= 1.0 for cube in cubes)
        and all(radius >= 0.0 for _, _, radius in peers)
    )
