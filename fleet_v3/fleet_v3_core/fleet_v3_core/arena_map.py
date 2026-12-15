"""Arena bounds, safe margins, approach poses, and obstacle circle geometry.

Centralizes all physical dimensions from docs/arena.md and enforces the 0.15 m
virtual border margin, in-zone pre-zone lanes (Ferb y=0.31, Phineas y=0.40),
and >= 0.12 m red-cube clearance circles.
"""

import math
from dataclasses import dataclass

from fleet_v3_core.constants import (
    APPROACH_ANGLE_OFFSETS_RAD,
    APPROACH_PEER_CLEARANCE_M,
    ARENA_HEIGHT_M,
    ARENA_WIDTH_M,
    DEFAULT_APPROACH_STANDOFF_M,
    DEFAULT_DELIVER_SLOT_X_M,
    DEFAULT_DELIVER_SLOT_Y_M,
    DEFAULT_PRE_ZONE_DIRECT_SLOT_MARGIN_M,
    IN_ZONE_LANE_LOWER_Y_M,
    IN_ZONE_LANE_UPPER_Y_M,
    NON_TARGET_CUBE_AVOID_RADIUS_M,
    PEER_PLANNING_RADIUS_M,
    POINT_EPSILON_M,
    PRE_ZONE_X_M,
    RED_GUARD_CUBE_DIST_M,
    RED_STOP_RADIUS_M,
    SAFE_TRANSIT_MARGIN_M,
    SEGMENT_SAMPLE_STEP_M,
    ZONE_ENTRY_MAX_Y_M,
    ZONE_ENTRY_MIN_Y_M,
    ZONE_GREEN_LINE_X_M,
    ZONE_MAX_X_M,
    ZONE_MAX_Y_M,
    ZONE_MIN_Y_M,
    CubeColor,
    CubeTag,
    ObstacleKind,
    RobotName,
)
from fleet_v3_core.math_utils import clamp, wrap_angle
from fleet_v3_core.types import (
    CubeObservation,
    Point2D,
    Pose2D,
)


@dataclass(frozen=True)
class CircularObstacle:
    """Inflated circular keep-out region in arena coordinates (meters)."""

    x_m: float
    y_m: float
    radius_m: float
    kind: ObstacleKind
    obstacle_id: int = 0


@dataclass(frozen=True)
class ArenaMapConfig:
    """Physical dimensions, safe border margins, and obstacle clearance radii."""

    width_m: float = ARENA_WIDTH_M
    height_m: float = ARENA_HEIGHT_M
    safe_margin_m: float = SAFE_TRANSIT_MARGIN_M
    zone_green_line_x_m: float = ZONE_GREEN_LINE_X_M
    zone_max_x_m: float = ZONE_MAX_X_M
    zone_min_y_m: float = ZONE_MIN_Y_M
    zone_max_y_m: float = ZONE_MAX_Y_M
    zone_entry_min_y_m: float = ZONE_ENTRY_MIN_Y_M
    zone_entry_max_y_m: float = ZONE_ENTRY_MAX_Y_M
    red_clearance_m: float = RED_STOP_RADIUS_M
    non_target_clearance_m: float = NON_TARGET_CUBE_AVOID_RADIUS_M
    peer_clearance_m: float = PEER_PLANNING_RADIUS_M
    red_guard_dist_m: float = RED_GUARD_CUBE_DIST_M
    approach_standoff_m: float = DEFAULT_APPROACH_STANDOFF_M
    approach_peer_clearance_m: float = APPROACH_PEER_CLEARANCE_M


def resolve_push_goal_xy(
    cube_xy: Point2D,
    *,
    pre_zone_xy: Point2D,
    delivery_slot_xy: Point2D | None = None,
) -> Point2D:
    """Returns the delivery slot when cube_xy is already near or inside the waiting area."""
    if cube_xy[0] >= pre_zone_xy[0] - DEFAULT_PRE_ZONE_DIRECT_SLOT_MARGIN_M:
        return delivery_slot_xy or (DEFAULT_DELIVER_SLOT_X_M, DEFAULT_DELIVER_SLOT_Y_M)

    return pre_zone_xy


def default_pre_zone_xy(robot_name: str) -> Point2D:
    """Returns the in-zone pre-zone lane goal (0.85, 0.31/0.40) for a collector."""
    if robot_name == RobotName.FERB.value:
        return (PRE_ZONE_X_M, IN_ZONE_LANE_LOWER_Y_M)

    return (PRE_ZONE_X_M, IN_ZONE_LANE_UPPER_Y_M)


def is_cube_in_delivery_zone(
    cube_xy: Point2D,
    config: ArenaMapConfig | None = None,
) -> bool:
    """Returns True when cube_xy lies past the green line inside Perry's notch."""
    cfg = config or ArenaMapConfig()
    x_m, y_m = cube_xy
    return x_m >= cfg.zone_green_line_x_m and cfg.zone_min_y_m <= y_m <= cfg.zone_max_y_m


def is_point_in_safe_arena(
    point_xy: Point2D,
    *,
    allow_zone_notch: bool = False,
    config: ArenaMapConfig | None = None,
) -> bool:
    """Returns True when a robot center at point_xy respects virtual border margins."""
    cfg = config or ArenaMapConfig()
    x_m, y_m = point_xy
    margin_m = cfg.safe_margin_m
    is_in_main_box = (
        margin_m <= x_m <= cfg.width_m - margin_m
        and margin_m <= y_m <= cfg.height_m - margin_m
    )
    if is_in_main_box:
        return True
    if not allow_zone_notch:
        return False

    return (
        cfg.width_m - margin_m < x_m <= cfg.zone_max_x_m
        and cfg.zone_entry_min_y_m <= y_m <= cfg.zone_entry_max_y_m
    )


def clamp_to_safe_arena(
    point_xy: Point2D,
    config: ArenaMapConfig | None = None,
) -> Point2D:
    """Clamps an (x_m, y_m) point into the main safe transit interior."""
    cfg = config or ArenaMapConfig()
    margin_m = cfg.safe_margin_m
    return (
        clamp(point_xy[0], margin_m, cfg.width_m - margin_m),
        clamp(point_xy[1], margin_m, cfg.height_m - margin_m),
    )


def compute_approach_pose(
    cube_xy: Point2D,
    goal_xy: Point2D,
    *,
    standoff_m: float | None = None,
    red_cubes_xy: tuple[Point2D, ...] = (),
    peer_pose: Pose2D | None = None,
    config: ArenaMapConfig | None = None,
) -> Pose2D | None:
    """Computes a safe approach pose behind cube_xy toward goal_xy, or None if blocked.

    Tries the direct line first and fans out in angle offsets when a border, red cube,
    or peer robot blocks the straight approach.
    """
    cfg = config or ArenaMapConfig()
    offset_m = cfg.approach_standoff_m if standoff_m is None else standoff_m
    dx_m = goal_xy[0] - cube_xy[0]
    dy_m = goal_xy[1] - cube_xy[1]
    dist_m = math.hypot(dx_m, dy_m)
    if dist_m <= POINT_EPSILON_M:
        return None

    base_angle_rad = math.atan2(dy_m, dx_m)
    for angle_offset_rad in APPROACH_ANGLE_OFFSETS_RAD:
        candidate = _candidate_approach_pose(
            cube_xy,
            base_angle_rad=base_angle_rad,
            angle_offset_rad=angle_offset_rad,
            standoff_m=offset_m,
        )
        if _is_approach_clear(
            candidate,
            red_cubes_xy=red_cubes_xy,
            peer_pose=peer_pose,
            config=cfg,
        ):
            return candidate

    return None


def _candidate_approach_pose(
    cube_xy: Point2D,
    *,
    base_angle_rad: float,
    angle_offset_rad: float,
    standoff_m: float,
) -> Pose2D:
    angle_rad = wrap_angle(base_angle_rad + angle_offset_rad)
    return Pose2D(
        x_m=cube_xy[0] - standoff_m * math.cos(angle_rad),
        y_m=cube_xy[1] - standoff_m * math.sin(angle_rad),
        theta_rad=angle_rad,
    )


def _is_approach_clear(
    pose: Pose2D,
    *,
    red_cubes_xy: tuple[Point2D, ...],
    peer_pose: Pose2D | None,
    config: ArenaMapConfig,
) -> bool:
    if not is_point_in_safe_arena((pose.x_m, pose.y_m), config=config):
        return False

    is_clear_of_red = all(
        math.hypot(pose.x_m - rx, pose.y_m - ry) >= config.red_clearance_m
        for rx, ry in red_cubes_xy
    )
    if not is_clear_of_red:
        return False

    if peer_pose is None:
        return True

    peer_dist_m = math.hypot(pose.x_m - peer_pose.x_m, pose.y_m - peer_pose.y_m)
    return peer_dist_m >= config.approach_peer_clearance_m


def build_transit_obstacles(
    cubes: tuple[CubeObservation, ...],
    *,
    peer_pose: Pose2D | None = None,
    excluded_cube_id: int = 0,
    red_radius_m: float | None = None,
    peer_radius_m: float | None = None,
    include_non_target_cubes: bool = True,
    config: ArenaMapConfig | None = None,
) -> tuple[CircularObstacle, ...]:
    """Builds circular keep-out regions for red cubes, loose cubes, and the peer robot."""
    cfg = config or ArenaMapConfig()
    eff_red_m = cfg.red_clearance_m if red_radius_m is None else red_radius_m
    eff_peer_m = cfg.peer_clearance_m if peer_radius_m is None else peer_radius_m
    obstacles: list[CircularObstacle] = []

    for cube in cubes:
        obs = _cube_to_obstacle(
            cube,
            excluded_cube_id=excluded_cube_id,
            eff_red_m=eff_red_m,
            include_non_target_cubes=include_non_target_cubes,
            cfg=cfg,
        )
        if obs is not None:
            obstacles.append(obs)

    if peer_pose is not None:
        obstacles.append(
            CircularObstacle(
                peer_pose.x_m,
                peer_pose.y_m,
                eff_peer_m,
                ObstacleKind.ROBOT,
            )
        )
    return tuple(obstacles)


def _cube_to_obstacle(
    cube: CubeObservation,
    *,
    excluded_cube_id: int,
    eff_red_m: float,
    include_non_target_cubes: bool,
    cfg: ArenaMapConfig,
) -> CircularObstacle | None:
    if cube.cube_id == excluded_cube_id or is_cube_in_delivery_zone((cube.x_m, cube.y_m), cfg):
        return None
    if cube.color == CubeColor.RED:
        return CircularObstacle(
            cube.x_m,
            cube.y_m,
            eff_red_m,
            ObstacleKind.RED_CUBE,
            cube.cube_id,
        )
    if include_non_target_cubes and cfg.non_target_clearance_m > 0.0:
        return CircularObstacle(
            cube.x_m,
            cube.y_m,
            cfg.non_target_clearance_m,
            ObstacleKind.CUBE,
            cube.cube_id,
        )
    return None


def distance_point_to_segment(
    point_xy: Point2D,
    seg_a: Point2D,
    seg_b: Point2D,
) -> float:
    """Returns Euclidean distance in meters from point_xy to segment seg_a->seg_b."""
    vx = seg_b[0] - seg_a[0]
    vy = seg_b[1] - seg_a[1]
    len_sq = vx * vx + vy * vy
    if len_sq <= POINT_EPSILON_M:
        return math.hypot(point_xy[0] - seg_a[0], point_xy[1] - seg_a[1])

    proj = ((point_xy[0] - seg_a[0]) * vx + (point_xy[1] - seg_a[1]) * vy) / len_sq
    t_clamped = clamp(proj, 0.0, 1.0)
    closest_x = seg_a[0] + t_clamped * vx
    closest_y = seg_a[1] + t_clamped * vy
    return math.hypot(point_xy[0] - closest_x, point_xy[1] - closest_y)


def is_segment_clear(
    seg_a: Point2D,
    seg_b: Point2D,
    obstacles: tuple[CircularObstacle, ...],
    *,
    allow_zone_notch: bool = False,
    config: ArenaMapConfig | None = None,
) -> bool:
    """Returns True when seg_a->seg_b stays inside safe bounds and clear of obstacles."""
    cfg = config or ArenaMapConfig()
    for obs in obstacles:
        if distance_point_to_segment((obs.x_m, obs.y_m), seg_a, seg_b) < obs.radius_m:
            return False

    length_m = math.hypot(seg_b[0] - seg_a[0], seg_b[1] - seg_a[1])
    steps = max(1, math.ceil(length_m / SEGMENT_SAMPLE_STEP_M))
    for idx in range(1, steps + 1):
        frac = idx / steps
        sample_xy = (
            seg_a[0] + frac * (seg_b[0] - seg_a[0]),
            seg_a[1] + frac * (seg_b[1] - seg_a[1]),
        )
        if not is_point_in_safe_arena(
            sample_xy,
            allow_zone_notch=allow_zone_notch,
            config=cfg,
        ):
            return False

    return True


def classify_cube_for_map(
    cube: CubeObservation,
    *,
    target_color: CubeColor,
    pre_zone_xy: Point2D,
    red_cubes_xy: tuple[Point2D, ...],
    peer_target_id: int = 0,
    peer_pose: Pose2D | None = None,
    config: ArenaMapConfig | None = None,
) -> CubeTag:
    """Classifies a cube's role and reachability for the :8081 live arena map."""
    cfg = config or ArenaMapConfig()
    cube_xy = (cube.x_m, cube.y_m)
    if is_cube_in_delivery_zone(cube_xy, cfg):
        return CubeTag.DELIVERED
    if cube.color == CubeColor.RED:
        return CubeTag.RED_OBSTACLE
    if cube.color != target_color:
        return CubeTag.OTHER_ROBOT
    if peer_target_id > 0 and cube.cube_id == peer_target_id:
        return CubeTag.PEER_CLAIMED
    is_guarded = any(
        math.hypot(cube.x_m - rx, cube.y_m - ry) < cfg.red_guard_dist_m
        for rx, ry in red_cubes_xy
    )
    if is_guarded:
        return CubeTag.GUARDED_BY_RED

    push_goal_xy = resolve_push_goal_xy(cube_xy, pre_zone_xy=pre_zone_xy)
    if compute_approach_pose(cube_xy, push_goal_xy, config=cfg) is None:
        return CubeTag.NEAR_BORDER
    if compute_approach_pose(
        cube_xy,
        push_goal_xy,
        red_cubes_xy=red_cubes_xy,
        config=cfg,
    ) is None:
        return CubeTag.GUARDED_BY_RED
    if (
        peer_pose is not None
        and compute_approach_pose(
            cube_xy,
            push_goal_xy,
            red_cubes_xy=red_cubes_xy,
            peer_pose=peer_pose,
            config=cfg,
        )
        is None
    ):
        return CubeTag.BLOCKED_BY_PEER

    return CubeTag.REACHABLE
