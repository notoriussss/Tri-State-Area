"""Symmetric mobility evaluation for asymmetric P2P conflict resolution."""

from dataclasses import dataclass
import math

from fleet_v4_core.constants import (
    FULL_TURN_RAD,
    MOBILITY_BORDER_NORM_M,
    MOBILITY_DIR_COUNT,
    MOBILITY_MIN_CLEARANCE_M,
    MOBILITY_PROBE_DIST_M,
    MOBILITY_RED_NORM_M,
    MOBILITY_RESTRICTED_MAX_DIRS,
    MOBILITY_TRAPPED_MAX_DIRS,
    MOBILITY_WEIGHT_BORDER,
    MOBILITY_WEIGHT_DIRS,
    MOBILITY_WEIGHT_PIVOT,
    MOBILITY_WEIGHT_RED,
    MobilityTier,
)
from fleet_v4_core.footprint_guard import (
    can_pivot_safely,
    min_border_gap_m,
    red_footprint_gap_m,
)
from fleet_v4_core.peer_footprint_guard import peer_footprint_gap_m
from fleet_v4_core.robot_geometry import MODEL_GEOMETRY, RobotGeometry
from fleet_v4_core.types import ArenaMapConfig, Point2D, Pose2D


@dataclass(frozen=True)
class MobilityAssessment:
    """Mobility summary for one robot evaluated from shared world state."""

    free_dir_count: int
    border_gap_m: float
    red_gap_m: float
    can_pivot: bool
    score: float
    tier: MobilityTier


def escape_directions(dir_count: int = MOBILITY_DIR_COUNT) -> tuple[float, ...]:
    """Returns evenly spaced world-frame heading angles in radians."""
    step_rad = FULL_TURN_RAD / dir_count

    return tuple(index * step_rad for index in range(dir_count))


def is_escape_dir_free(
    pose: Pose2D,
    angle_rad: float,
    *,
    peer_pose: Pose2D | None = None,
    red_cubes_xy: tuple[Point2D, ...] = (),
    geometry: RobotGeometry = MODEL_GEOMETRY,
    peer_geometry: RobotGeometry = MODEL_GEOMETRY,
    arena: ArenaMapConfig | None = None,
    probe_dist_m: float = MOBILITY_PROBE_DIST_M,
) -> bool:
    """Returns whether stepping probe_dist_m along angle_rad keeps clearances safe."""
    probe_pose = Pose2D(
        x_m=pose.x_m + math.cos(angle_rad) * probe_dist_m,
        y_m=pose.y_m + math.sin(angle_rad) * probe_dist_m,
        theta_rad=pose.theta_rad,
    )
    border_gap_m = min_border_gap_m(
        probe_pose,
        allow_zone_notch=True,
        config=arena,
    )
    if border_gap_m < MOBILITY_MIN_CLEARANCE_M:
        return False

    red_gap_m = red_footprint_gap_m(
        probe_pose,
        red_cubes_xy,
        geometry=geometry,
    )
    if red_gap_m < MOBILITY_MIN_CLEARANCE_M:
        return False

    if peer_pose is None:
        return True

    peer_gap_m = peer_footprint_gap_m(
        probe_pose,
        peer_pose,
        own_geometry=geometry,
        peer_geometry=peer_geometry,
    )

    return peer_gap_m >= MOBILITY_MIN_CLEARANCE_M


def count_free_escape_dirs(
    pose: Pose2D,
    *,
    peer_pose: Pose2D | None = None,
    red_cubes_xy: tuple[Point2D, ...] = (),
    geometry: RobotGeometry = MODEL_GEOMETRY,
    peer_geometry: RobotGeometry = MODEL_GEOMETRY,
    arena: ArenaMapConfig | None = None,
) -> int:
    """Counts how many of the 8 world directions allow a safe probe step."""
    count = 0
    for angle_rad in escape_directions():
        is_free = is_escape_dir_free(
            pose,
            angle_rad,
            peer_pose=peer_pose,
            red_cubes_xy=red_cubes_xy,
            geometry=geometry,
            peer_geometry=peer_geometry,
            arena=arena,
        )
        if is_free:
            count += 1

    return count


def _clamp_unit(value: float) -> float:
    """Clamps a normalized metric to [0.0, 1.0]."""
    return max(0.0, min(1.0, value))


def _classify_tier(free_dir_count: int, *, can_pivot: bool) -> MobilityTier:
    """Maps free escape direction count and pivot freedom to a mobility tier."""
    if free_dir_count <= MOBILITY_TRAPPED_MAX_DIRS and not can_pivot:
        return MobilityTier.TRAPPED
    if free_dir_count <= MOBILITY_RESTRICTED_MAX_DIRS:
        return MobilityTier.RESTRICTED

    return MobilityTier.FREE


def assess_robot_mobility(
    pose: Pose2D,
    *,
    peer_pose: Pose2D | None = None,
    red_cubes_xy: tuple[Point2D, ...] = (),
    geometry: RobotGeometry = MODEL_GEOMETRY,
    peer_geometry: RobotGeometry = MODEL_GEOMETRY,
    arena: ArenaMapConfig | None = None,
) -> MobilityAssessment:
    """Evaluates a robot's maneuverability in [0.0, 1.0] from world-state geometry."""
    free_dir_count = count_free_escape_dirs(
        pose,
        peer_pose=peer_pose,
        red_cubes_xy=red_cubes_xy,
        geometry=geometry,
        peer_geometry=peer_geometry,
        arena=arena,
    )
    border_gap_m = min_border_gap_m(
        pose,
        allow_zone_notch=True,
        config=arena,
    )
    red_gap_m = red_footprint_gap_m(
        pose,
        red_cubes_xy,
        geometry=geometry,
    )
    can_pivot = can_pivot_safely(
        pose,
        red_cubes_xy=red_cubes_xy,
        peer_pose=peer_pose,
        config=arena,
    )

    dir_ratio = _clamp_unit(free_dir_count / float(MOBILITY_DIR_COUNT))
    border_ratio = _clamp_unit(border_gap_m / MOBILITY_BORDER_NORM_M)
    red_ratio = 1.0 if math.isinf(red_gap_m) else _clamp_unit(red_gap_m / MOBILITY_RED_NORM_M)
    pivot_ratio = 1.0 if can_pivot else 0.0

    score = (
        MOBILITY_WEIGHT_DIRS * dir_ratio
        + MOBILITY_WEIGHT_BORDER * border_ratio
        + MOBILITY_WEIGHT_RED * red_ratio
        + MOBILITY_WEIGHT_PIVOT * pivot_ratio
    )
    tier = _classify_tier(free_dir_count, can_pivot=can_pivot)

    return MobilityAssessment(
        free_dir_count=free_dir_count,
        border_gap_m=border_gap_m,
        red_gap_m=red_gap_m,
        can_pivot=can_pivot,
        score=score,
        tier=tier,
    )
