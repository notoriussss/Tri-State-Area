"""Global target cube selection, scoop geometry, and hysteresis scoring."""

import math
from dataclasses import dataclass, field

from fleet_v4_core.arena_map import (
    classify_cube_for_map,
    compute_approach_pose,
    default_pre_zone_xy,
    is_cube_in_delivery_zone,
    resolve_push_goal_xy,
)
from fleet_v4_core.constants import (
    DEFAULT_CLUTTER_PENALTY_M,
    DEFAULT_CLUTTER_RADIUS_M,
    DEFAULT_CUBE_REID_RADIUS_M,
    DEFAULT_PARK_LOWER_XY,
    DEFAULT_PARK_UPPER_XY,
    DEFAULT_SCOOP_MAX_AHEAD_M,
    DEFAULT_SCOOP_MAX_LATERAL_M,
    DEFAULT_SCOOP_MIN_AHEAD_M,
    DEFAULT_TARGET_HYSTERESIS_M,
    CubeColor,
    CubeTag,
    RobotName,
)
from fleet_v4_core.path_planner import (
    PathPlannerConfig,
    PlannedPath,
    plan_arena_path,
)
from fleet_v4_core.types import (
    CubeObservation,
    PlanSnapshot,
    Point2D,
    Pose2D,
)


@dataclass(frozen=True)
class MissionConfig:
    """Identity, lane, parking, and scoring parameters for target selection."""

    robot_name: str
    target_color: CubeColor
    pre_zone_xy: Point2D
    park_pose: Pose2D
    hysteresis_margin_m: float = DEFAULT_TARGET_HYSTERESIS_M
    clutter_radius_m: float = DEFAULT_CLUTTER_RADIUS_M
    clutter_penalty_m: float = DEFAULT_CLUTTER_PENALTY_M
    planner: PathPlannerConfig = field(default_factory=PathPlannerConfig)


@dataclass(frozen=True)
class MissionTarget:
    """Selected target cube together with its safe approach pose and A* path."""

    cube: CubeObservation
    approach_pose: Pose2D
    approach_path: PlannedPath
    score_m: float


def default_mission_config(robot_name: str) -> MissionConfig:
    """Builds the default MissionConfig for Phineas (blue) or Ferb (yellow)."""
    is_ferb = robot_name == RobotName.FERB.value
    color = CubeColor.YELLOW if is_ferb else CubeColor.BLUE
    park_xy = DEFAULT_PARK_LOWER_XY if is_ferb else DEFAULT_PARK_UPPER_XY
    return MissionConfig(
        robot_name=robot_name,
        target_color=color,
        pre_zone_xy=default_pre_zone_xy(robot_name),
        park_pose=Pose2D(park_xy[0], park_xy[1], 0.0),
    )


def select_mission_target(
    own_pose: Pose2D,
    cubes: tuple[CubeObservation, ...],
    *,
    config: MissionConfig,
    current_target_id: int = 0,
    excluded_ids: frozenset[int] = frozenset(),
    peer_pose: Pose2D | None = None,
    peer_plan: PlanSnapshot | None = None,
) -> MissionTarget | None:
    """Selects the lowest-cost reachable cube with target hysteresis and deconfliction."""
    red_xy = tuple((c.x_m, c.y_m) for c in cubes if c.color == CubeColor.RED)
    own_xy = (own_pose.x_m, own_pose.y_m)
    best: MissionTarget | None = None

    for cube in cubes:
        if cube.cube_id in excluded_ids:
            continue
        candidate = _evaluate_candidate(
            cube,
            own_xy,
            cubes=cubes,
            red_xy=red_xy,
            peer_pose=peer_pose,
            peer_plan=peer_plan,
            current_target_id=current_target_id,
            config=config,
        )
        if candidate is not None and (best is None or candidate.score_m < best.score_m):
            best = candidate

    return best


def _evaluate_candidate(
    cube: CubeObservation,
    own_xy: Point2D,
    *,
    cubes: tuple[CubeObservation, ...],
    red_xy: tuple[Point2D, ...],
    peer_pose: Pose2D | None,
    peer_plan: PlanSnapshot | None,
    current_target_id: int,
    config: MissionConfig,
) -> MissionTarget | None:
    peer_target_id = peer_plan.target_cube_id if peer_plan is not None else 0
    peer_path = peer_plan.path if peer_plan is not None else ()
    tag = classify_cube_for_map(
        cube,
        target_color=config.target_color,
        pre_zone_xy=config.pre_zone_xy,
        red_cubes_xy=red_xy,
        peer_target_id=peer_target_id,
        peer_pose=peer_pose,
        config=config.planner.arena,
    )
    if tag != CubeTag.REACHABLE:
        return None
    push_goal_xy = resolve_push_goal_xy(
        (cube.x_m, cube.y_m),
        pre_zone_xy=config.pre_zone_xy,
    )
    approach = compute_approach_pose(
        (cube.x_m, cube.y_m),
        push_goal_xy,
        red_cubes_xy=red_xy,
        peer_pose=peer_pose,
        config=config.planner.arena,
    )
    if approach is None:
        return None
    path = plan_arena_path(
        own_xy,
        (approach.x_m, approach.y_m),
        cubes=cubes,
        peer_pose=peer_pose,
        peer_path=peer_path,
        excluded_cube_id=cube.cube_id,
        config=config.planner,
    )
    if not path.is_valid:
        return None
    score_m = _score_candidate(
        cube,
        path.length_m,
        cubes=cubes,
        config=config,
        is_current=cube.cube_id == current_target_id,
    )
    return MissionTarget(cube, approach, path, score_m)


def find_tracked_cube(
    cubes: tuple[CubeObservation, ...],
    *,
    target_id: int,
    target_color: CubeColor,
    last_xy: Point2D | None = None,
    reid_radius_m: float = DEFAULT_CUBE_REID_RADIUS_M,
) -> CubeObservation | None:
    """Finds a tracked cube by ID, falling back to nearest same-color cube near last_xy."""
    for cube in cubes:
        if cube.cube_id == target_id and cube.color == target_color:
            return cube

    if last_xy is None:
        return None

    best_cube: CubeObservation | None = None
    best_dist_m = reid_radius_m
    for cube in cubes:
        if cube.color != target_color:
            continue
        if is_cube_in_delivery_zone((cube.x_m, cube.y_m)):
            continue
        dist_m = math.hypot(cube.x_m - last_xy[0], cube.y_m - last_xy[1])
        if dist_m <= best_dist_m:
            best_dist_m = dist_m
            best_cube = cube

    return best_cube


def is_cube_in_scoop(
    robot_pose: Pose2D,
    cube_xy: Point2D,
    *,
    min_ahead_m: float = DEFAULT_SCOOP_MIN_AHEAD_M,
    max_ahead_m: float = DEFAULT_SCOOP_MAX_AHEAD_M,
    max_lateral_m: float = DEFAULT_SCOOP_MAX_LATERAL_M,
) -> bool:
    """Returns True when cube_xy sits inside the robot's front scoop capture box."""
    dx_m = cube_xy[0] - robot_pose.x_m
    dy_m = cube_xy[1] - robot_pose.y_m
    cos_t = math.cos(robot_pose.theta_rad)
    sin_t = math.sin(robot_pose.theta_rad)
    ahead_m = cos_t * dx_m + sin_t * dy_m
    lateral_m = -sin_t * dx_m + cos_t * dy_m
    return min_ahead_m <= ahead_m <= max_ahead_m and abs(lateral_m) <= max_lateral_m


def _score_candidate(
    cube: CubeObservation,
    path_length_m: float,
    *,
    cubes: tuple[CubeObservation, ...],
    config: MissionConfig,
    is_current: bool,
) -> float:
    """Computes total mission cost (approach + push + clutter - hysteresis bonus)."""
    push_dist_m = math.hypot(
        config.pre_zone_xy[0] - cube.x_m,
        config.pre_zone_xy[1] - cube.y_m,
    )
    clutter_count = sum(
        1
        for other in cubes
        if other.cube_id != cube.cube_id
        and math.hypot(other.x_m - cube.x_m, other.y_m - cube.y_m) < config.clutter_radius_m
    )
    bonus_m = config.hysteresis_margin_m if is_current else 0.0
    return path_length_m + push_dist_m + clutter_count * config.clutter_penalty_m - bonus_m
