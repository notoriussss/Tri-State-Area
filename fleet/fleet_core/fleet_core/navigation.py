"""Guided push geometry, red-cube avoidance (D7), two-stage break, and border sweep."""

import math
from dataclasses import dataclass, replace

from fleet_core.constants import (
    ARENA_HEIGHT_M,
    ARENA_WIDTH_M,
    CUBE_SIZE_M,
    DEFAULT_APPROACH_OFFSET_M,
    DEFAULT_BORDER_SWEEP_INWARD_M,
    DEFAULT_BREAK_FRACTIONS,
    DEFAULT_BREAK_OFFSETS_M,
    DEFAULT_CORRIDOR_HALF_WIDTH_M,
    DEFAULT_POS_DEADBAND_M,
    DEFAULT_RECOVER_BACKUP_M,
    DEFAULT_TRANSIT_DETOUR_MARGIN_M,
    MAX_TRANSIT_SEGMENTS,
    NOMINAL_RED_CHASSIS_CLEARANCE_M,
    POINT_EPSILON_M,
    RED_TRANSIT_RADIUS_M,
    ROBOT_CHASSIS_LENGTH_M,
    ROBOT_CHASSIS_WIDTH_M,
    VIRTUAL_BORDER_MARGIN_M,
    ZONE_MAX_X_M,
    ZONE_MAX_Y_M,
    ZONE_MIN_Y_M,
    PushMode,
)
from fleet_core.math_utils import wrap_angle
from fleet_core.multi_push import search_three_pushes
from fleet_core.transit_grid import search_grid_transit
from fleet_core.types import Pose2D, VelocityCmd

Point2D = tuple[float, float]
CircularObstacle = tuple[float, float, float]


@dataclass(frozen=True)
class NavigationConfig:
    """Geometric clearances and radii for transit and guided cube pushing.

    Red clearances cannot be smaller than the documented chassis/cube envelope.
    Larger configured margins remain unchanged.
    """

    border_margin_m: float = VIRTUAL_BORDER_MARGIN_M
    red_transit_radius_m: float = RED_TRANSIT_RADIUS_M
    corridor_half_width_m: float = DEFAULT_CORRIDOR_HALF_WIDTH_M
    approach_offset_m: float = DEFAULT_APPROACH_OFFSET_M
    break_offsets_m: tuple[float, ...] = DEFAULT_BREAK_OFFSETS_M
    break_fractions: tuple[float, ...] = DEFAULT_BREAK_FRACTIONS
    border_sweep_inward_m: float = DEFAULT_BORDER_SWEEP_INWARD_M
    detour_margin_m: float = DEFAULT_TRANSIT_DETOUR_MARGIN_M
    # Zero means a conditional nominal proposal, revalidated at observed arrivals.
    stage_arrival_reserve_m: float = 0.0

    def __post_init__(self) -> None:
        """Reserves the controller position deadband beyond the physical red envelope."""
        for name in ("red_transit_radius_m", "corridor_half_width_m"):
            object.__setattr__(
                self,
                name,
                max(getattr(self, name), NOMINAL_RED_CHASSIS_CLEARANCE_M + DEFAULT_POS_DEADBAND_M),
            )


@dataclass(frozen=True)
class PushPlan:
    """Result of guided push planning for one cube toward a destination."""

    mode: PushMode
    approach_pose: Pose2D | None
    waypoints: tuple[Point2D, ...]


def is_inside_virtual_margin(
    point_xy: Point2D,
    *,
    margin_m: float = VIRTUAL_BORDER_MARGIN_M,
    allow_zone_entry: bool = False,
) -> bool:
    """Returns True when a point stays safely inside the black border tape margin.

    Args:
        point_xy: Position (x_m, y_m) in the arena frame.
        margin_m: Virtual interior inset from the black border tape in meters.
        allow_zone_entry: Permits crossing into the right-side delivery notch.

    Returns:
        True if the point is within legal drivable bounds.
    """
    x_m, y_m = point_xy
    is_in_main_box = (
        margin_m <= x_m <= ARENA_WIDTH_M - margin_m and margin_m <= y_m <= ARENA_HEIGHT_M - margin_m
    )
    if is_in_main_box:
        return True

    if not allow_zone_entry:
        return False

    is_in_delivery_notch = (
        ARENA_WIDTH_M - margin_m <= x_m <= ZONE_MAX_X_M and ZONE_MIN_Y_M <= y_m <= ZONE_MAX_Y_M
    )
    return is_in_delivery_notch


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
    segment_length = math.hypot(dx, dy)
    if segment_length == 0.0:
        return math.hypot(
            px - sx,
            py - sy,
        )

    # A positioning deadband must not erase a real safety sweep. Normalized
    # projection also avoids squaring tiny lengths into floating-point zero.
    unit_x, unit_y = dx / segment_length, dy / segment_length
    projection_m = (px - sx) * unit_x + (py - sy) * unit_y
    along_m = max(0.0, min(segment_length, projection_m))
    closest_x = sx + along_m * unit_x
    closest_y = sy + along_m * unit_y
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
    return all(not math.hypot(px - ox, py - oy) < radius_m for ox, oy, radius_m in obstacles)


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
    if not is_inside_virtual_margin(goal_xy, margin_m=cfg.border_margin_m):
        return PushPlan(mode=PushMode.UNREACHABLE, approach_pose=None, waypoints=())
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

    if not is_inside_virtual_margin(approach_xy, margin_m=cfg.border_margin_m):
        return _plan_border_sweep(
            cube_xy,
            goal_xy,
            red_positions,
            red_obstacles=red_obstacles,
            config=cfg,
        )

    is_direct_valid = is_point_clear_of_obstacles(
        approach_xy,
        red_obstacles,
    ) and is_corridor_clear(
        approach_xy,
        goal_xy,
        red_positions,
        half_width_m=cfg.corridor_half_width_m,
    )
    if is_direct_valid:
        return PushPlan(
            mode=PushMode.DIRECT,
            approach_pose=direct_approach,
            waypoints=(goal_xy,),
        )

    return _plan_two_stage_break(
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
    has_invalid_points = not all(
        math.isfinite(value) for point in (start_xy, goal_xy) for value in point
    )
    has_invalid_obstacles = any(
        not all(math.isfinite(value) for value in obstacle) or obstacle[2] < 0.0
        for obstacle in obstacles
    )
    has_valid_endpoints = all(
        is_inside_virtual_margin(point, margin_m=cfg.border_margin_m)
        for point in (start_xy, goal_xy)
    )
    if has_invalid_points or has_invalid_obstacles or not has_valid_endpoints:
        return ()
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
            return _transit_grid_fallback(start_xy, goal_xy, obstacles, config=cfg)

        waypoints.append(detour)
        current = detour

    is_final_clear = _first_blocking_obstacle(current, goal_xy, obstacles) is None
    if is_final_clear:
        waypoints.append(goal_xy)
        return tuple(waypoints)

    return _transit_grid_fallback(start_xy, goal_xy, obstacles, config=cfg)


def _transit_grid_fallback(
    start: Point2D,
    goal: Point2D,
    obstacles: tuple[CircularObstacle, ...],
    *,
    config: NavigationConfig,
) -> tuple[Point2D, ...]:
    """Retains every existing clearance while searching beyond greedy one-bend choices."""

    def segment_clear(first: Point2D, second: Point2D) -> bool:
        return _first_blocking_obstacle(first, second, obstacles) is None

    margin = config.border_margin_m
    return search_grid_transit(
        start,
        goal,
        lower=(margin, margin),
        upper=(ARENA_WIDTH_M - margin, ARENA_HEIGHT_M - margin),
        segment_clear=segment_clear,
    )


def _plan_border_sweep(
    cube_xy: Point2D,
    goal_xy: Point2D,
    red_positions: tuple[Point2D, ...],
    *,
    red_obstacles: tuple[CircularObstacle, ...],
    config: NavigationConfig,
) -> PushPlan:
    """Searches bounded collinear push/reapproach pairs near a border.

    The old perpendicular stance could leave the cube outside the scoop. Every
    returned stance now points through the cube toward its actual first goal.
    This finite directional search is conservative, not a completeness claim.
    """
    direction_count = 32
    distance_multipliers = (1.0, 2.0, 3.0)
    best_plan: PushPlan | None = None
    best_cost = math.inf
    for index in range(direction_count):
        heading = math.tau * index / direction_count
        for multiplier in distance_multipliers:
            distance = config.border_sweep_inward_m * multiplier
            intermediate = (
                cube_xy[0] + distance * math.cos(heading),
                cube_xy[1] + distance * math.sin(heading),
            )
            plan, cost = _evaluate_break_candidate(
                cube_xy,
                intermediate,
                goal_xy,
                red_positions=red_positions,
                red_obstacles=red_obstacles,
                config=config,
            )
            if plan is not None and cost < best_cost:
                best_plan = plan
                best_cost = cost
    if best_plan is not None:
        return PushPlan(PushMode.BORDER_SWEEP, best_plan.approach_pose, best_plan.waypoints)
    return _plan_three_pushes(cube_xy, goal_xy, red_positions, config=config)


def _plan_three_pushes(
    cube_xy: Point2D,
    goal_xy: Point2D,
    obstacles: tuple[Point2D, ...],
    *,
    config: NavigationConfig,
) -> PushPlan:
    """Checks three collinear pushes and conservative released-cube reapproaches."""
    # Footprint depends on segment geometry from this module; defer to call time.
    from fleet_core.footprint import is_swept_footprint_inside  # noqa: PLC0415

    def edge_safe(start: Point2D, end: Point2D) -> bool:
        if math.dist(start, end) <= POINT_EPSILON_M or (
            start != cube_xy
            and not is_stage_reapproach_clear(
                start,
                end,
                obstacles,
                config=config,
                arrival_tolerance_m=config.stage_arrival_reserve_m,
            )
        ):
            return False
        approach = compute_approach_pose(start, end, offset_m=config.approach_offset_m)
        if not is_inside_virtual_margin(
            (approach.x_m, approach.y_m), margin_m=config.border_margin_m
        ):
            return False
        if not is_corridor_clear(
            (approach.x_m, approach.y_m), end, obstacles, half_width_m=config.corridor_half_width_m
        ):
            return False
        center_travel = math.dist(start, end) + config.approach_offset_m
        center_travel -= (ROBOT_CHASSIS_LENGTH_M + CUBE_SIZE_M) / 2.0
        return is_swept_footprint_inside(approach, VelocityCmd(center_travel, 0.0, 0.0), 1.0)

    def transition_safe(before: Point2D, cube: Point2D, after: Point2D) -> bool:
        heading = math.atan2(cube[1] - before[1], cube[0] - before[0])
        release_distance = (ROBOT_CHASSIS_LENGTH_M + CUBE_SIZE_M) / 2.0 + DEFAULT_RECOVER_BACKUP_M
        retreat = (
            cube[0] - release_distance * math.cos(heading),
            cube[1] - release_distance * math.sin(heading),
        )
        approach = compute_approach_pose(cube, after, offset_m=config.approach_offset_m)
        # Rotate only after releasing; then validate the oriented lateral
        # reapproach against the released cube as well as every other cube.
        from fleet_core.constants import CubeColor  # noqa: PLC0415
        from fleet_core.cube_guard import CubeEnvelopeConfig, is_cube_motion_safe  # noqa: PLC0415
        from fleet_core.types import CubeObservation  # noqa: PLC0415

        pose = Pose2D(retreat[0], retreat[1], approach.theta_rad)
        cubes = tuple(
            CubeObservation(index, CubeColor.RED, x, y, 1.0)
            for index, (x, y) in enumerate((*obstacles, cube))
        )
        envelope = CubeEnvelopeConfig(ROBOT_CHASSIS_LENGTH_M / 2.0, ROBOT_CHASSIS_WIDTH_M / 2.0)
        rotation = VelocityCmd(0.0, 0.0, 1.0)
        if not is_stage_reapproach_clear(
            cube,
            after,
            obstacles,
            config=config,
            arrival_tolerance_m=config.stage_arrival_reserve_m,
        ) or not is_swept_footprint_inside(pose, rotation, 1.0):
            return False
        if not is_cube_motion_safe(pose, rotation, 1.0, cubes=cubes, config=envelope):
            return False
        dx, dy = approach.x_m - retreat[0], approach.y_m - retreat[1]
        cosine, sine = math.cos(approach.theta_rad), math.sin(approach.theta_rad)
        command = VelocityCmd(cosine * dx + sine * dy, -sine * dx + cosine * dy, 0.0)
        if is_swept_footprint_inside(pose, command, 1.0) and is_cube_motion_safe(
            pose,
            command,
            1.0,
            cubes=cubes,
            config=envelope,
        ):
            return True
        preapproach = compute_approach_pose(
            cube,
            after,
            offset_m=config.approach_offset_m + DEFAULT_POS_DEADBAND_M,
        )
        transit_config = replace(
            config,
            border_margin_m=max(
                config.border_margin_m,
                math.hypot(ROBOT_CHASSIS_LENGTH_M, ROBOT_CHASSIS_WIDTH_M) / 2.0,
            ),
        )
        circles = tuple((x, y, config.red_transit_radius_m) for x, y in obstacles)
        circles += ((cube[0], cube[1], NOMINAL_RED_CHASSIS_CLEARANCE_M),)
        return bool(
            plan_transit_waypoints(
                retreat, (preapproach.x_m, preapproach.y_m), circles, config=transit_config
            )
        )

    margin = config.border_margin_m
    waypoints = search_three_pushes(
        cube_xy,
        goal_xy,
        bounds=(margin, ARENA_WIDTH_M - margin, margin, ARENA_HEIGHT_M - margin),
        edge_is_safe=edge_safe,
        transition_is_safe=transition_safe,
    )
    if not waypoints:
        return PushPlan(PushMode.UNREACHABLE, None, ())
    approach = compute_approach_pose(cube_xy, waypoints[0], offset_m=config.approach_offset_m)
    return PushPlan(PushMode.BORDER_SWEEP, approach, waypoints)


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

    is_stage1_ok = (
        is_inside_virtual_margin(a1_xy, margin_m=config.border_margin_m)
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
    if not (is_stage1_ok and is_stage2_ok) or not is_stage_reapproach_clear(
        mid_xy,
        goal_xy,
        red_positions,
        config=config,
        arrival_tolerance_m=config.stage_arrival_reserve_m,
    ):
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
        is_valid = (
            is_inside_virtual_margin(candidate, margin_m=config.border_margin_m)
            and is_point_clear_of_obstacles(candidate, obstacles)
            and _first_blocking_obstacle(start_xy, candidate, obstacles) is None
        )
        if not is_valid:
            continue

        total_length = math.hypot(
            candidate[0] - start_xy[0],
            candidate[1] - start_xy[1],
        ) + math.hypot(
            goal_xy[0] - candidate[0],
            goal_xy[1] - candidate[1],
        )
        if total_length < best_length:
            best_length = total_length
            best_point = candidate

    return best_point


def is_stage_reapproach_clear(
    cube_xy: Point2D,
    goal_xy: Point2D,
    obstacles: tuple[Point2D, ...],
    *,
    config: NavigationConfig,
    arrival_tolerance_m: float = CUBE_SIZE_M / 2.0,
) -> bool:
    """Bounds the next stance and straight corridor over a stage-arrival error disk.

    The normalized heading map has derivative norm at most 1/(length-error).
    Thus the approach endpoint moves at most error*(1+offset/(length-error));
    the entire segment to the fixed next goal stays inside that same reserve.
    This is a geometric model bound, not an estimate of physical localization error.

    Args:
        cube_xy: Planned or newly observed intermediate cube position.
        goal_xy: Following fixed push destination.
        obstacles: Non-target cube centers.
        config: Existing navigation margins and approach distance.
        arrival_tolerance_m: Allowed intermediate arrival displacement in metres.

    Returns:
        Whether the whole next approach corridor retains the configured margins.
    """
    length = math.dist(cube_xy, goal_xy)
    if not math.isfinite(arrival_tolerance_m) or not 0.0 <= arrival_tolerance_m < length:
        return False
    reserve = arrival_tolerance_m * (
        1.0 + config.approach_offset_m / (length - arrival_tolerance_m)
    )
    approach = compute_approach_pose(cube_xy, goal_xy, offset_m=config.approach_offset_m)
    return is_inside_virtual_margin(
        (approach.x_m, approach.y_m), margin_m=config.border_margin_m + reserve
    ) and is_corridor_clear(
        (approach.x_m, approach.y_m),
        goal_xy,
        obstacles,
        half_width_m=config.corridor_half_width_m + reserve,
    )
