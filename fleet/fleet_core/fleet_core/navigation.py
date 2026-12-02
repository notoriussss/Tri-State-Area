"""Guided push geometry, red-cube avoidance (D7), two-stage break, and border sweep."""

import math
from dataclasses import dataclass

from fleet_core.constants import (
    ARENA_HEIGHT_M,
    ARENA_WIDTH_M,
    BORDER_PICKUP_MARGIN_M,
    BORDER_SWEEP_ANGLE_STEPS,
    CAMERA_EDGE_MARGIN_M,
    CAMERA_RIGHT_EDGE_X_M,
    DEFAULT_APPROACH_OFFSET_M,
    DEFAULT_BORDER_APPROACH_OFFSET_M,
    DEFAULT_BORDER_SCOOP_LATERAL_M,
    DEFAULT_BORDER_SWEEP_INWARD_M,
    DEFAULT_BREAK_FRACTIONS,
    DEFAULT_BREAK_OFFSETS_M,
    DEFAULT_CORRIDOR_HALF_WIDTH_M,
    DEFAULT_EXTRACT_STRAFE_DIST_M,
    DEFAULT_OUTER_EXCURSION_M,
    DEFAULT_RIGHT_BORDER_MARGIN_M,
    DEFAULT_TRANSIT_DETOUR_MARGIN_M,
    FULL_TURN_RAD,
    MAX_TRANSIT_SEGMENTS,
    OUTER_EXCURSION_COST_PENALTY_M,
    POINT_EPSILON_M,
    QUARTER_TURN_RAD,
    REAR_ARROW_EDGE_OFFSET_M,
    REAR_ARROW_HALF_WIDTH_M,
    RED_TRANSIT_RADIUS_M,
    SCOOP_ENGAGE_OFFSET_M,
    SCOOP_PIVOT_ANGLES_RAD,
    SCOOP_PIVOT_ARC_SAMPLES,
    VIRTUAL_BORDER_MARGIN_M,
    WALL_PUSH_GUARD_MARGIN_M,
    ZONE_MAX_X_M,
    ZONE_MAX_Y_M,
    ZONE_MIN_Y_M,
    ExtractMotion,
    PushMode,
)
from fleet_core.math_utils import (
    clamp,
    wrap_angle,
)
from fleet_core.types import Pose2D

Point2D = tuple[float, float]
CircularObstacle = tuple[float, float, float]


@dataclass(frozen=True)
class ArenaBounds:
    """Asymmetric drivable rectangle in the arena frame (meters)."""

    min_x_m: float
    max_x_m: float
    min_y_m: float
    max_y_m: float


def build_asymmetric_bounds(
    *,
    margin_m: float = VIRTUAL_BORDER_MARGIN_M,
    outer_excursion_m: float = 0.0,
    right_margin_m: float = DEFAULT_RIGHT_BORDER_MARGIN_M,
) -> ArenaBounds:
    """Builds drivable bounds allowing outer excursion on left/bottom/top, never right."""
    excursion = max(0.0, outer_excursion_m)
    min_bound = -excursion if excursion > 0.0 else margin_m
    max_y = ARENA_HEIGHT_M + excursion if excursion > 0.0 else ARENA_HEIGHT_M - margin_m
    return ArenaBounds(
        min_x_m=min_bound,
        max_x_m=ARENA_WIDTH_M - right_margin_m,
        min_y_m=min_bound,
        max_y_m=max_y,
    )


@dataclass(frozen=True)
class NavigationConfig:
    """Geometric clearances and radii for transit and guided cube pushing.

    Setting red_transit_radius_m to 0.12 m enables the D7 two-step variant
    (12 cm transit + clear push corridor); setting it to 0.17 m reproduces the
    full safety radius variant for comparison in simulation.
    """

    border_margin_m: float = VIRTUAL_BORDER_MARGIN_M
    border_pickup_margin_m: float = BORDER_PICKUP_MARGIN_M
    outer_excursion_m: float = DEFAULT_OUTER_EXCURSION_M
    right_border_margin_m: float = DEFAULT_RIGHT_BORDER_MARGIN_M
    outer_excursion_penalty_m: float = OUTER_EXCURSION_COST_PENALTY_M
    red_transit_radius_m: float = RED_TRANSIT_RADIUS_M
    corridor_half_width_m: float = DEFAULT_CORRIDOR_HALF_WIDTH_M
    approach_offset_m: float = DEFAULT_APPROACH_OFFSET_M
    border_approach_offset_m: float = DEFAULT_BORDER_APPROACH_OFFSET_M
    break_offsets_m: tuple[float, ...] = DEFAULT_BREAK_OFFSETS_M
    break_fractions: tuple[float, ...] = DEFAULT_BREAK_FRACTIONS
    border_sweep_inward_m: float = DEFAULT_BORDER_SWEEP_INWARD_M
    scoop_engage_offset_m: float = SCOOP_ENGAGE_OFFSET_M
    extract_strafe_dist_m: float = DEFAULT_EXTRACT_STRAFE_DIST_M
    detour_margin_m: float = DEFAULT_TRANSIT_DETOUR_MARGIN_M

    def outer_bounds(self) -> ArenaBounds:
        """Returns asymmetric drivable bounds including any configured outer excursion."""
        return build_asymmetric_bounds(
            margin_m=self.border_margin_m,
            outer_excursion_m=self.outer_excursion_m,
            right_margin_m=self.right_border_margin_m,
        )


@dataclass(frozen=True)
class PushPlan:
    """Result of guided push planning for one cube toward a destination."""

    mode: PushMode
    approach_pose: Pose2D | None
    waypoints: tuple[Point2D, ...]
    extract_motion: ExtractMotion = ExtractMotion.NONE
    extract_end_pose: Pose2D | None = None
    pivot_target_theta_rad: float | None = None
    pivot_direction: int = 0


def is_inside_virtual_margin(
    point_xy: Point2D,
    *,
    margin_m: float = VIRTUAL_BORDER_MARGIN_M,
    allow_zone_entry: bool = False,
    bounds: ArenaBounds | None = None,
) -> bool:
    """Returns True when a point stays safely inside legal drivable arena bounds.

    Args:
        point_xy: Position (x_m, y_m) in the arena frame.
        margin_m: Virtual interior inset from the black border tape in meters.
        allow_zone_entry: Permits crossing into the right-side delivery notch.
        bounds: Optional asymmetric bounds overriding the symmetric margin box.

    Returns:
        True if the point is within legal drivable bounds.
    """
    x_m, y_m = point_xy
    active = bounds or ArenaBounds(
        min_x_m=margin_m,
        max_x_m=ARENA_WIDTH_M - margin_m,
        min_y_m=margin_m,
        max_y_m=ARENA_HEIGHT_M - margin_m,
    )
    is_in_main_box = (
        active.min_x_m <= x_m <= active.max_x_m
        and active.min_y_m <= y_m <= active.max_y_m
    )
    if is_in_main_box:
        return True

    if not allow_zone_entry:
        return False

    is_in_delivery_notch = (
        active.max_x_m <= x_m <= ZONE_MAX_X_M
        and ZONE_MIN_Y_M <= y_m <= ZONE_MAX_Y_M
    )
    return is_in_delivery_notch


def is_rear_clear_for_camera(
    pose: Pose2D,
    *,
    rear_edge_m: float = REAR_ARROW_EDGE_OFFSET_M,
    half_width_m: float = REAR_ARROW_HALF_WIDTH_M,
    margin_m: float = CAMERA_EDGE_MARGIN_M,
) -> bool:
    """Returns True when rear roof-arrow corners stay inside all four camera image edges.

    Checks the rear center and both +/- half_width_m lateral corners against the left,
    bottom, top, and right (CAMERA_RIGHT_EDGE_X_M) FOV limits.
    """
    cos_theta = math.cos(pose.theta_rad)
    sin_theta = math.sin(pose.theta_rad)
    rear_x = pose.x_m - rear_edge_m * cos_theta
    rear_y = pose.y_m - rear_edge_m * sin_theta
    max_x = CAMERA_RIGHT_EDGE_X_M - margin_m
    max_y = ARENA_HEIGHT_M - margin_m

    for lateral_m in (-half_width_m, 0.0, half_width_m):
        px = rear_x - lateral_m * sin_theta
        py = rear_y + lateral_m * cos_theta
        is_x_ok = margin_m <= px <= max_x
        is_y_ok = margin_m <= py <= max_y
        if not (is_x_ok and is_y_ok):
            return False

    return True


def _does_push_enter_wall(
    cube_xy: Point2D,
    stage_goal_xy: Point2D,
) -> bool:
    """Returns True when pushing a wall-adjacent cube pushes it closer into that wall."""
    cx, cy = cube_xy
    gx, gy = stage_goal_xy
    is_outside_notch_y = not (ZONE_MIN_Y_M <= cy <= ZONE_MAX_Y_M)
    is_push_left = cx <= WALL_PUSH_GUARD_MARGIN_M and gx < cx
    is_push_bottom = cy <= WALL_PUSH_GUARD_MARGIN_M and gy < cy
    is_push_top = cy >= ARENA_HEIGHT_M - WALL_PUSH_GUARD_MARGIN_M and gy > cy
    is_push_right = (
        is_outside_notch_y
        and cx >= ARENA_WIDTH_M - WALL_PUSH_GUARD_MARGIN_M
        and gx > cx
    )
    return is_push_left or is_push_bottom or is_push_top or is_push_right


def distance_point_to_segment(
    point_xy: Point2D,
    start_xy: Point2D,
    end_xy: Point2D,
) -> float:
    """Computes Euclidean distance in meters from a point to a 2D line segment.

    Args:
        point_xy: Query point (x_m, y_m).
        start_xy: Segment start (x_m, y_m).
        end_xy: Segment end (x_m, y_m).

    Returns:
        Shortest Euclidean distance in meters.
    """
    px, py = point_xy
    sx, sy = start_xy
    ex, ey = end_xy
    dx = ex - sx
    dy = ey - sy
    seg_len_sq = dx * dx + dy * dy
    if seg_len_sq <= POINT_EPSILON_M * POINT_EPSILON_M:
        return math.hypot(
            px - sx,
            py - sy,
        )

    proj = ((px - sx) * dx + (py - sy) * dy) / seg_len_sq
    t = max(
        0.0,
        min(
            1.0,
            proj,
        ),
    )
    closest_x = sx + t * dx
    closest_y = sy + t * dy
    return math.hypot(
        px - closest_x,
        py - closest_y,
    )


def compute_approach_pose(
    cube_xy: Point2D,
    goal_xy: Point2D,
    *,
    offset_m: float = DEFAULT_APPROACH_OFFSET_M,
) -> Pose2D:
    """Computes the approach pose A behind cube C along the line toward goal G.

    Formula: A = C + d * (C - G) / |C - G|, with heading pointing from C to G.

    Args:
        cube_xy: Cube center (x_m, y_m) in arena coordinates.
        goal_xy: Target destination (x_m, y_m) in arena coordinates.
        offset_m: Stand-off distance d behind the cube in meters.

    Returns:
        Approach Pose2D behind the cube facing goal_xy.
    """
    cx, cy = cube_xy
    gx, gy = goal_xy
    dx = gx - cx
    dy = gy - cy
    dist = math.hypot(
        dx,
        dy,
    )
    if dist <= POINT_EPSILON_M:
        return Pose2D(
            x_m=cx - offset_m,
            y_m=cy,
            theta_rad=0.0,
        )

    ux = dx / dist
    uy = dy / dist
    return Pose2D(
        x_m=cx - offset_m * ux,
        y_m=cy - offset_m * uy,
        theta_rad=wrap_angle(math.atan2(dy, dx)),
    )


def is_corridor_clear(
    start_xy: Point2D,
    end_xy: Point2D,
    red_positions: tuple[Point2D, ...],
    *,
    half_width_m: float = DEFAULT_CORRIDOR_HALF_WIDTH_M,
) -> bool:
    """Returns True when no red cube intrudes inside the straight push corridor.

    Args:
        start_xy: Push start point (approach or cube position) in meters.
        end_xy: Push destination point in meters.
        red_positions: Floor centers (x_m, y_m) of all visible red cubes.
        half_width_m: Half-width of the scoop sweep corridor in meters.

    Returns:
        True if every red cube stays at least half_width_m away from the segment.
    """
    for red_xy in red_positions:
        dist_m = distance_point_to_segment(
            red_xy,
            start_xy,
            end_xy,
        )
        if dist_m < half_width_m:
            return False

    return True


def is_point_clear_of_obstacles(
    point_xy: Point2D,
    obstacles: tuple[CircularObstacle, ...],
) -> bool:
    """Returns True when point_xy lies outside every circular obstacle."""
    px, py = point_xy
    for ox, oy, radius_m in obstacles:
        if math.hypot(px - ox, py - oy) < radius_m:
            return False

    return True


def plan_push(
    cube_xy: Point2D,
    goal_xy: Point2D,
    red_positions: tuple[Point2D, ...],
    *,
    config: NavigationConfig | None = None,
) -> PushPlan:
    """Plans a direct push, border sweep, or two-stage break (C -> M -> G).

    Args:
        cube_xy: Target cube center in arena coordinates (m).
        goal_xy: Desired push destination (e.g. pre-zone line) in meters.
        red_positions: Visible red cube centers in arena coordinates (m).
        config: Navigation clearances and radii.

    Returns:
        PushPlan describing the selected mode, approach pose, and push waypoints.
    """
    cfg = config or NavigationConfig()
    red_obstacles = tuple(
        (
            rx,
            ry,
            cfg.red_transit_radius_m,
        )
        for rx, ry in red_positions
    )
    direct_approach = compute_approach_pose(
        cube_xy,
        goal_xy,
        offset_m=cfg.approach_offset_m,
    )
    approach_xy = (
        direct_approach.x_m,
        direct_approach.y_m,
    )

    is_inside_inner = is_inside_virtual_margin(approach_xy, margin_m=cfg.border_margin_m)
    is_inside_outer = cfg.outer_excursion_m > 0.0 and is_inside_virtual_margin(
        approach_xy,
        bounds=cfg.outer_bounds(),
    )
    is_rear_visible = cfg.outer_excursion_m > 0.0 or is_rear_clear_for_camera(direct_approach)
    is_direct_valid = (
        is_rear_visible
        and not _does_push_enter_wall(cube_xy, goal_xy)
        and is_point_clear_of_obstacles(
            approach_xy,
            red_obstacles,
        )
        and is_corridor_clear(
            approach_xy,
            goal_xy,
            red_positions,
            half_width_m=cfg.corridor_half_width_m,
        )
    )
    if (is_inside_inner or is_inside_outer) and is_direct_valid:
        return PushPlan(
            mode=PushMode.DIRECT,
            approach_pose=direct_approach,
            waypoints=(goal_xy,),
        )

    if not is_inside_inner or not is_rear_visible:
        fallback_plan = _plan_border_sweep(
            cube_xy,
            goal_xy,
            red_positions,
            red_obstacles=red_obstacles,
            config=cfg,
        )
    else:
        fallback_plan = _plan_two_stage_break(
            cube_xy,
            goal_xy,
            red_positions,
            red_obstacles=red_obstacles,
            config=cfg,
        )

    if fallback_plan.mode != PushMode.UNREACHABLE:
        return fallback_plan

    return _plan_scoop_extract(
        cube_xy,
        goal_xy,
        red_positions,
        red_obstacles=red_obstacles,
        config=cfg,
    )


def plan_transit_waypoints(
    start_xy: Point2D,
    goal_xy: Point2D,
    obstacles: tuple[CircularObstacle, ...],
    *,
    config: NavigationConfig | None = None,
) -> tuple[Point2D, ...]:
    """Plans collision-free transit waypoints around circular obstacles.

    Args:
        start_xy: Current robot center in arena coordinates (m).
        goal_xy: Desired transit destination (e.g. approach point A) in meters.
        obstacles: Circular obstacles as (x_m, y_m, radius_m).
        config: Border margin and detour clearance parameters.

    Returns:
        Ordered tuple of waypoints ending at goal_xy, or empty tuple if blocked.
    """
    cfg = config or NavigationConfig()
    waypoints: list[Point2D] = []
    current = start_xy

    for _ in range(MAX_TRANSIT_SEGMENTS):
        blocker = _first_blocking_obstacle(
            current,
            goal_xy,
            obstacles,
        )
        if blocker is None:
            waypoints.append(goal_xy)
            return tuple(waypoints)

        detour = _pick_detour_point(
            current,
            goal_xy,
            blocker,
            obstacles=obstacles,
            config=cfg,
        )
        if detour is None:
            return ()

        waypoints.append(detour)
        current = detour

    is_final_clear = _first_blocking_obstacle(current, goal_xy, obstacles) is None
    if is_final_clear:
        waypoints.append(goal_xy)
        return tuple(waypoints)

    return ()


def _plan_border_sweep(
    cube_xy: Point2D,
    goal_xy: Point2D,
    red_positions: tuple[Point2D, ...],
    *,
    red_obstacles: tuple[CircularObstacle, ...],
    config: NavigationConfig,
) -> PushPlan:
    """Computes an inward border sweep even when approach nears the black tape."""
    exact_plan = _find_border_sweep_candidate(
        cube_xy,
        goal_xy,
        red_positions,
        red_obstacles=red_obstacles,
        config=config,
        clamp_approach=False,
    )
    if exact_plan is not None:
        return exact_plan

    clamped_plan = _find_border_sweep_candidate(
        cube_xy,
        goal_xy,
        red_positions,
        red_obstacles=red_obstacles,
        config=config,
        clamp_approach=True,
    )
    if clamped_plan is not None:
        return clamped_plan

    return PushPlan(
        mode=PushMode.UNREACHABLE,
        approach_pose=None,
        waypoints=(),
    )


def _find_border_sweep_candidate(
    cube_xy: Point2D,
    goal_xy: Point2D,
    red_positions: tuple[Point2D, ...],
    *,
    red_obstacles: tuple[CircularObstacle, ...],
    config: NavigationConfig,
    clamp_approach: bool,
) -> PushPlan | None:
    """Finds the best inward sweep candidate with optional border-clamped approach."""
    cx, cy = cube_xy
    pickup_margin = config.border_pickup_margin_m
    best_plan: PushPlan | None = None
    best_cost = math.inf

    for step_idx in range(BORDER_SWEEP_ANGLE_STEPS):
        angle_rad = (FULL_TURN_RAD * step_idx) / BORDER_SWEEP_ANGLE_STEPS
        stage1_goal = (
            cx + config.border_sweep_inward_m * math.cos(angle_rad),
            cy + config.border_sweep_inward_m * math.sin(angle_rad),
        )
        raw_approach = compute_approach_pose(
            cube_xy,
            stage1_goal,
            offset_m=config.border_approach_offset_m,
        )
        approach = (
            _clamp_border_approach(
                raw_approach,
                cube_xy,
                stage1_goal=stage1_goal,
                pickup_margin_m=pickup_margin,
                bounds=(config.outer_bounds() if config.outer_excursion_m > 0.0 else None),
            )
            if clamp_approach
            else raw_approach
        )
        if approach is None:
            continue

        approach_xy = (
            approach.x_m,
            approach.y_m,
        )
        approach_margin = pickup_margin if clamp_approach else config.border_margin_m
        is_approach_inner = is_inside_virtual_margin(approach_xy, margin_m=approach_margin)
        is_approach_outer = (
            config.outer_excursion_m > 0.0
            and is_inside_virtual_margin(approach_xy, bounds=config.outer_bounds())
        )
        is_rear_visible = (
            config.outer_excursion_m > 0.0 or is_rear_clear_for_camera(approach)
        )
        is_valid = (
            (is_approach_inner or is_approach_outer)
            and is_rear_visible
            and not _does_push_enter_wall(cube_xy, stage1_goal)
            and is_inside_virtual_margin(stage1_goal, margin_m=config.border_margin_m)
            and is_point_clear_of_obstacles(approach_xy, red_obstacles)
            and is_corridor_clear(
                approach_xy,
                stage1_goal,
                red_positions,
                half_width_m=config.corridor_half_width_m,
            )
        )
        if not is_valid:
            continue

        excursion_penalty = 0.0 if is_approach_inner else config.outer_excursion_penalty_m
        remaining_m = (
            math.hypot(
                goal_xy[0] - stage1_goal[0],
                goal_xy[1] - stage1_goal[1],
            )
            + excursion_penalty
        )
        if remaining_m < best_cost:
            best_cost = remaining_m
            best_plan = PushPlan(
                mode=PushMode.BORDER_SWEEP,
                approach_pose=approach,
                waypoints=(
                    stage1_goal,
                    goal_xy,
                ),
            )

    return best_plan


def _clamp_border_approach(
    approach: Pose2D,
    cube_xy: Point2D,
    *,
    stage1_goal: Point2D,
    pickup_margin_m: float,
    bounds: ArenaBounds | None = None,
) -> Pose2D | None:
    """Clamps a border approach inside legal bounds if cube stays within scoop."""
    active = bounds or ArenaBounds(
        min_x_m=pickup_margin_m,
        max_x_m=ARENA_WIDTH_M - pickup_margin_m,
        min_y_m=pickup_margin_m,
        max_y_m=ARENA_HEIGHT_M - pickup_margin_m,
    )
    clamped_x = clamp(
        approach.x_m,
        active.min_x_m,
        active.max_x_m,
    )
    clamped_y = clamp(
        approach.y_m,
        active.min_y_m,
        active.max_y_m,
    )
    dx = cube_xy[0] - clamped_x
    dy = cube_xy[1] - clamped_y
    heading = wrap_angle(
        math.atan2(
            stage1_goal[1] - clamped_y,
            stage1_goal[0] - clamped_x,
        )
    )
    forward_m = math.cos(heading) * dx + math.sin(heading) * dy
    lateral_m = abs(-math.sin(heading) * dx + math.cos(heading) * dy)
    if forward_m <= 0.0 or lateral_m > DEFAULT_BORDER_SCOOP_LATERAL_M:
        return None

    return Pose2D(
        x_m=clamped_x,
        y_m=clamped_y,
        theta_rad=heading,
    )


def _plan_two_stage_break(
    cube_xy: Point2D,
    goal_xy: Point2D,
    red_positions: tuple[Point2D, ...],
    *,
    red_obstacles: tuple[CircularObstacle, ...],
    config: NavigationConfig,
) -> PushPlan:
    """Finds the shortest safe intermediate point M for a two-stage push C -> M -> G."""
    cx, cy = cube_xy
    gx, gy = goal_xy
    dx = gx - cx
    dy = gy - cy
    dist = math.hypot(
        dx,
        dy,
    )
    if dist <= POINT_EPSILON_M:
        return PushPlan(
            mode=PushMode.UNREACHABLE,
            approach_pose=None,
            waypoints=(),
        )

    perp_x = -dy / dist
    perp_y = dx / dist
    candidates = [
        (
            cx + frac * dx + sign * offset_m * perp_x,
            cy + frac * dy + sign * offset_m * perp_y,
        )
        for frac in config.break_fractions
        for offset_m in config.break_offsets_m
        for sign in (1.0, -1.0)
    ]

    best_plan: PushPlan | None = None
    best_cost = math.inf

    for candidate in candidates:
        plan, cost = _evaluate_break_candidate(
            cube_xy,
            candidate,
            goal_xy,
            red_positions=red_positions,
            red_obstacles=red_obstacles,
            config=config,
        )
        if plan is not None and cost < best_cost:
            best_plan = plan
            best_cost = cost

    if best_plan is not None:
        return best_plan

    return PushPlan(
        mode=PushMode.UNREACHABLE,
        approach_pose=None,
        waypoints=(),
    )


def _evaluate_break_candidate(
    cube_xy: Point2D,
    mid_xy: Point2D,
    goal_xy: Point2D,
    *,
    red_positions: tuple[Point2D, ...],
    red_obstacles: tuple[CircularObstacle, ...],
    config: NavigationConfig,
) -> tuple[PushPlan | None, float]:
    """Validates both stages (C -> M and M -> G) of a break candidate."""
    if not is_inside_virtual_margin(mid_xy, margin_m=config.border_margin_m):
        return None, math.inf

    if not is_point_clear_of_obstacles(mid_xy, red_obstacles):
        return None, math.inf

    stage1_approach = compute_approach_pose(
        cube_xy,
        mid_xy,
        offset_m=config.approach_offset_m,
    )
    stage2_approach = compute_approach_pose(
        mid_xy,
        goal_xy,
        offset_m=config.approach_offset_m,
    )
    a1_xy = (
        stage1_approach.x_m,
        stage1_approach.y_m,
    )
    a2_xy = (
        stage2_approach.x_m,
        stage2_approach.y_m,
    )

    is_rear_stage1_ok = (
        config.outer_excursion_m > 0.0 or is_rear_clear_for_camera(stage1_approach)
    )
    is_stage1_ok = (
        is_rear_stage1_ok
        and is_inside_virtual_margin(a1_xy, margin_m=config.border_margin_m)
        and is_point_clear_of_obstacles(a1_xy, red_obstacles)
        and is_corridor_clear(
            a1_xy,
            mid_xy,
            red_positions,
            half_width_m=config.corridor_half_width_m,
        )
    )
    is_stage2_ok = (
        is_inside_virtual_margin(a2_xy, margin_m=config.border_margin_m)
        and is_point_clear_of_obstacles(a2_xy, red_obstacles)
        and is_corridor_clear(
            a2_xy,
            goal_xy,
            red_positions,
            half_width_m=config.corridor_half_width_m,
        )
    )
    if not (is_stage1_ok and is_stage2_ok):
        return None, math.inf

    total_cost = math.hypot(
        mid_xy[0] - cube_xy[0],
        mid_xy[1] - cube_xy[1],
    ) + math.hypot(
        goal_xy[0] - mid_xy[0],
        goal_xy[1] - mid_xy[1],
    )
    plan = PushPlan(
        mode=PushMode.TWO_STAGE,
        approach_pose=stage1_approach,
        waypoints=(
            mid_xy,
            goal_xy,
        ),
    )
    return plan, total_cost


def _first_blocking_obstacle(
    start_xy: Point2D,
    end_xy: Point2D,
    obstacles: tuple[CircularObstacle, ...],
) -> CircularObstacle | None:
    """Returns the blocking obstacle closest to start_xy along the segment."""
    closest_obs: CircularObstacle | None = None
    closest_dist = math.inf

    for obs in obstacles:
        ox, oy, radius_m = obs
        seg_dist = distance_point_to_segment(
            (ox, oy),
            start_xy,
            end_xy,
        )
        if seg_dist < radius_m:
            dist_from_start = math.hypot(
                ox - start_xy[0],
                oy - start_xy[1],
            )
            if dist_from_start < closest_dist:
                closest_dist = dist_from_start
                closest_obs = obs

    return closest_obs


def _pick_detour_point(
    start_xy: Point2D,
    goal_xy: Point2D,
    blocker: CircularObstacle,
    *,
    obstacles: tuple[CircularObstacle, ...],
    config: NavigationConfig,
) -> Point2D | None:
    """Chooses the shorter valid lateral detour point around a blocking obstacle."""
    dx = goal_xy[0] - start_xy[0]
    dy = goal_xy[1] - start_xy[1]
    dist = math.hypot(
        dx,
        dy,
    )
    if dist <= POINT_EPSILON_M:
        return None

    perp_x = -dy / dist
    perp_y = dx / dist
    ox, oy, radius_m = blocker
    clearance_m = radius_m + config.detour_margin_m

    best_point: Point2D | None = None
    best_length = math.inf

    for sign in (1.0, -1.0):
        candidate = (
            ox + sign * clearance_m * perp_x,
            oy + sign * clearance_m * perp_y,
        )
        is_inner = is_inside_virtual_margin(candidate, margin_m=config.border_margin_m)
        is_outer = (
            config.outer_excursion_m > 0.0
            and is_inside_virtual_margin(candidate, bounds=config.outer_bounds())
        )
        is_valid = (is_inner or is_outer) and is_point_clear_of_obstacles(candidate, obstacles)
        if not is_valid:
            continue

        excursion_penalty = 0.0 if is_inner else config.outer_excursion_penalty_m
        total_length = (
            math.hypot(
                candidate[0] - start_xy[0],
                candidate[1] - start_xy[1],
            )
            + math.hypot(
                goal_xy[0] - candidate[0],
                goal_xy[1] - candidate[1],
            )
            + excursion_penalty
        )
        if total_length < best_length:
            best_length = total_length
            best_point = candidate

    return best_point


def _is_extract_pose_valid(
    pose: Pose2D,
    *,
    red_obstacles: tuple[CircularObstacle, ...],
    config: NavigationConfig,
) -> bool:
    """Checks drivable bounds, camera rear-arrow visibility, and red-cube clearance."""
    point_xy = (
        pose.x_m,
        pose.y_m,
    )
    if config.outer_excursion_m > 0.0:
        is_in_bounds = is_inside_virtual_margin(
            point_xy,
            bounds=config.outer_bounds(),
        )
    else:
        is_in_bounds = is_inside_virtual_margin(
            point_xy,
            margin_m=config.border_margin_m,
        ) and is_rear_clear_for_camera(pose)

    return is_in_bounds and is_point_clear_of_obstacles(
        point_xy,
        red_obstacles,
    )


def _extract_excursion_penalty(
    poses: tuple[Pose2D, ...],
    *,
    config: NavigationConfig,
) -> float:
    """Adds outer excursion penalty when any pose steps beyond the inner border margin."""
    is_all_inner = all(
        is_inside_virtual_margin(
            (pose.x_m, pose.y_m),
            margin_m=config.border_margin_m,
        )
        for pose in poses
    )
    return 0.0 if is_all_inner else config.outer_excursion_penalty_m


def _plan_scoop_extract(
    cube_xy: Point2D,
    goal_xy: Point2D,
    red_positions: tuple[Point2D, ...],
    *,
    red_obstacles: tuple[CircularObstacle, ...],
    config: NavigationConfig,
) -> PushPlan:
    """Plans lateral strafe or in-place pivot extraction to drag blocked cubes inward."""
    strafe_plan, strafe_cost = _find_lateral_strafe_extract(
        cube_xy,
        goal_xy,
        red_positions,
        red_obstacles=red_obstacles,
        config=config,
    )
    pivot_plan, pivot_cost = _find_pivot_rotate_extract(
        cube_xy,
        goal_xy,
        red_obstacles=red_obstacles,
        config=config,
    )
    if strafe_plan is not None and strafe_cost <= pivot_cost:
        return strafe_plan

    if pivot_plan is not None:
        return pivot_plan

    return PushPlan(
        mode=PushMode.UNREACHABLE,
        approach_pose=None,
        waypoints=(),
    )


def _find_lateral_strafe_extract(
    cube_xy: Point2D,
    goal_xy: Point2D,
    red_positions: tuple[Point2D, ...],
    *,
    red_obstacles: tuple[CircularObstacle, ...],
    config: NavigationConfig,
) -> tuple[PushPlan | None, float]:
    """Finds the lowest-cost lateral strafe drag away from borders or red cubes."""
    best_plan: PushPlan | None = None
    best_cost = math.inf

    for step_idx in range(BORDER_SWEEP_ANGLE_STEPS):
        pull_angle = (FULL_TURN_RAD * step_idx) / BORDER_SWEEP_ANGLE_STEPS
        plan, cost = _best_strafe_for_direction(
            cube_xy,
            goal_xy,
            pull_angle,
            red_positions=red_positions,
            red_obstacles=red_obstacles,
            config=config,
        )
        if plan is not None and cost < best_cost:
            best_cost = cost
            best_plan = plan

    return best_plan, best_cost


def _best_strafe_for_direction(
    cube_xy: Point2D,
    goal_xy: Point2D,
    pull_angle_rad: float,
    *,
    red_positions: tuple[Point2D, ...],
    red_obstacles: tuple[CircularObstacle, ...],
    config: NavigationConfig,
) -> tuple[PushPlan | None, float]:
    """Evaluates left/right perpendicular headings for one lateral drag direction."""
    dist_m = config.extract_strafe_dist_m
    delta_xy = (
        dist_m * math.cos(pull_angle_rad),
        dist_m * math.sin(pull_angle_rad),
    )
    stage1_goal = (
        cube_xy[0] + delta_xy[0],
        cube_xy[1] + delta_xy[1],
    )
    is_stage1_ok = (
        not _does_push_enter_wall(cube_xy, stage1_goal)
        and is_inside_virtual_margin(stage1_goal, margin_m=config.border_margin_m)
        and is_point_clear_of_obstacles(stage1_goal, red_obstacles)
        and is_corridor_clear(
            cube_xy,
            stage1_goal,
            red_positions,
            half_width_m=config.corridor_half_width_m,
        )
    )
    if not is_stage1_ok:
        return None, math.inf

    best_plan: PushPlan | None = None
    best_cost = math.inf
    for sign in (1.0, -1.0):
        heading = wrap_angle(pull_angle_rad + sign * QUARTER_TURN_RAD)
        plan, cost = _evaluate_strafe_heading(
            cube_xy,
            goal_xy,
            heading,
            delta_xy=delta_xy,
            stage1_goal=stage1_goal,
            red_positions=red_positions,
            red_obstacles=red_obstacles,
            config=config,
        )
        if plan is not None and cost < best_cost:
            best_cost = cost
            best_plan = plan

    return best_plan, best_cost


def _evaluate_strafe_heading(
    cube_xy: Point2D,
    goal_xy: Point2D,
    heading_rad: float,
    *,
    delta_xy: Point2D,
    stage1_goal: Point2D,
    red_positions: tuple[Point2D, ...],
    red_obstacles: tuple[CircularObstacle, ...],
    config: NavigationConfig,
) -> tuple[PushPlan | None, float]:
    """Validates one engage/end pair for lateral strafe extraction."""
    engage_r = config.scoop_engage_offset_m
    engage_pose = Pose2D(
        x_m=cube_xy[0] - engage_r * math.cos(heading_rad),
        y_m=cube_xy[1] - engage_r * math.sin(heading_rad),
        theta_rad=heading_rad,
    )
    end_pose = Pose2D(
        x_m=engage_pose.x_m + delta_xy[0],
        y_m=engage_pose.y_m + delta_xy[1],
        theta_rad=heading_rad,
    )
    is_poses_ok = (
        _is_extract_pose_valid(engage_pose, red_obstacles=red_obstacles, config=config)
        and _is_extract_pose_valid(end_pose, red_obstacles=red_obstacles, config=config)
        and is_corridor_clear(
            (engage_pose.x_m, engage_pose.y_m),
            (end_pose.x_m, end_pose.y_m),
            red_positions,
            half_width_m=config.red_transit_radius_m,
        )
    )
    if not is_poses_ok:
        return None, math.inf

    penalty = _extract_excursion_penalty(
        (engage_pose, end_pose),
        config=config,
    )
    cost = (
        math.hypot(
            goal_xy[0] - stage1_goal[0],
            goal_xy[1] - stage1_goal[1],
        )
        + penalty
    )
    plan = PushPlan(
        mode=PushMode.SCOOP_EXTRACT,
        approach_pose=engage_pose,
        waypoints=(
            stage1_goal,
            goal_xy,
        ),
        extract_motion=ExtractMotion.LATERAL_STRAFE,
        extract_end_pose=end_pose,
    )
    return plan, cost


def _find_pivot_rotate_extract(
    cube_xy: Point2D,
    goal_xy: Point2D,
    *,
    red_obstacles: tuple[CircularObstacle, ...],
    config: NavigationConfig,
) -> tuple[PushPlan | None, float]:
    """Finds the lowest-cost engage-and-pivot sweep around the robot center."""
    best_plan: PushPlan | None = None
    best_cost = math.inf
    engage_r = config.scoop_engage_offset_m

    for step_idx in range(BORDER_SWEEP_ANGLE_STEPS):
        heading = wrap_angle((FULL_TURN_RAD * step_idx) / BORDER_SWEEP_ANGLE_STEPS)
        engage_pose = Pose2D(
            x_m=cube_xy[0] - engage_r * math.cos(heading),
            y_m=cube_xy[1] - engage_r * math.sin(heading),
            theta_rad=heading,
        )
        if not _is_extract_pose_valid(engage_pose, red_obstacles=red_obstacles, config=config):
            continue

        plan, cost = _best_pivot_from_engage(
            engage_pose,
            goal_xy,
            cube_xy=cube_xy,
            red_obstacles=red_obstacles,
            config=config,
        )
        if plan is not None and cost < best_cost:
            best_cost = cost
            best_plan = plan

    return best_plan, best_cost


def _best_pivot_from_engage(
    engage_pose: Pose2D,
    goal_xy: Point2D,
    *,
    cube_xy: Point2D,
    red_obstacles: tuple[CircularObstacle, ...],
    config: NavigationConfig,
) -> tuple[PushPlan | None, float]:
    """Selects the shortest safe pivot angle from one validated engage pose."""
    best_plan: PushPlan | None = None
    best_cost = math.inf
    engage_r = config.scoop_engage_offset_m

    for delta_rad in SCOOP_PIVOT_ANGLES_RAD:
        end_heading = wrap_angle(engage_pose.theta_rad + delta_rad)
        stage1_goal = (
            engage_pose.x_m + engage_r * math.cos(end_heading),
            engage_pose.y_m + engage_r * math.sin(end_heading),
        )
        is_goal_ok = (
            not _does_push_enter_wall(cube_xy, stage1_goal)
            and is_inside_virtual_margin(stage1_goal, margin_m=config.border_margin_m)
            and is_point_clear_of_obstacles(stage1_goal, red_obstacles)
            and _is_pivot_arc_valid(
                engage_pose,
                delta_rad,
                red_obstacles=red_obstacles,
                config=config,
            )
        )
        if not is_goal_ok:
            continue

        end_pose = Pose2D(
            x_m=engage_pose.x_m,
            y_m=engage_pose.y_m,
            theta_rad=end_heading,
        )
        penalty = _extract_excursion_penalty(
            (engage_pose, end_pose),
            config=config,
        )
        cost = (
            math.hypot(
                goal_xy[0] - stage1_goal[0],
                goal_xy[1] - stage1_goal[1],
            )
            + penalty
        )
        if cost < best_cost:
            best_cost = cost
            best_plan = PushPlan(
                mode=PushMode.SCOOP_EXTRACT,
                approach_pose=engage_pose,
                waypoints=(
                    stage1_goal,
                    goal_xy,
                ),
                extract_motion=ExtractMotion.PIVOT_ROTATE,
                extract_end_pose=end_pose,
            )

    return best_plan, best_cost


def _is_pivot_arc_valid(
    engage_pose: Pose2D,
    delta_rad: float,
    *,
    red_obstacles: tuple[CircularObstacle, ...],
    config: NavigationConfig,
) -> bool:
    """Verifies robot visibility/clearance and cube clearance along the pivot arc."""
    engage_r = config.scoop_engage_offset_m
    for sample_idx in range(1, SCOOP_PIVOT_ARC_SAMPLES + 1):
        theta_k = wrap_angle(
            engage_pose.theta_rad + (delta_rad * sample_idx) / SCOOP_PIVOT_ARC_SAMPLES
        )
        robot_k = Pose2D(
            x_m=engage_pose.x_m,
            y_m=engage_pose.y_m,
            theta_rad=theta_k,
        )
        cube_k = (
            engage_pose.x_m + engage_r * math.cos(theta_k),
            engage_pose.y_m + engage_r * math.sin(theta_k),
        )
        is_cube_in_arena = (
            0.0 <= cube_k[0] <= ARENA_WIDTH_M
            and 0.0 <= cube_k[1] <= ARENA_HEIGHT_M
        )
        is_step_ok = (
            is_cube_in_arena
            and _is_extract_pose_valid(robot_k, red_obstacles=red_obstacles, config=config)
            and is_point_clear_of_obstacles(cube_k, red_obstacles)
        )
        if not is_step_ok:
            return False

    return True
