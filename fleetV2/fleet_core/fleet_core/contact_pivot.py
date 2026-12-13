"""Unified contact-first and in-place pivot planning for holonomic cube collection."""

import math
from dataclasses import dataclass

from fleet_core.constants import (
    ARENA_HEIGHT_M,
    ARENA_WIDTH_M,
    BORDER_SWEEP_ANGLE_STEPS,
    CONTACT_CUBE_OBSTACLE_MARGIN_M,
    CUBE_ARENA_MARGIN_M,
    DEFAULT_LINE_SENSOR_AHEAD_M,
    DEFAULT_LINE_SENSOR_MARGIN_M,
    DEFAULT_PIVOT_COST_PER_RAD_M,
    DEFAULT_PIVOT_MIN_ANGLE_RAD,
    DEFAULT_PIVOT_PUSH_WEIGHT,
    DEFAULT_PIVOT_STAGE_PUSH_M,
    FULL_TURN_RAD,
    POINT_EPSILON_M,
    SCOOP_PIVOT_STEP_RAD,
    ZONE_MAX_Y_M,
    ZONE_MIN_Y_M,
    ExtractMotion,
    PushMode,
)
from fleet_core.math_utils import wrap_angle
from fleet_core.navigation import (
    CircularObstacle,
    NavigationConfig,
    Point2D,
    PushPlan,
    _does_push_enter_wall,
    is_corridor_clear,
    is_inside_virtual_margin,
    is_point_clear_of_obstacles,
    is_rear_clear_for_camera,
    plan_transit_waypoints,
)
from fleet_core.types import Pose2D


@dataclass(frozen=True)
class _ScoredPlan:
    """Internal candidate wrapper ranking valid plans by total path/turn cost."""

    cost: float
    plan: PushPlan


def plan_contact_and_pivot(
    robot_xy: Point2D,
    cube_xy: Point2D,
    goal_xy: Point2D,
    *,
    red_positions: tuple[Point2D, ...] = (),
    config: NavigationConfig | None = None,
) -> PushPlan:
    """Plans direct cube contact followed by optional in-place axis pivot to push.

    Evaluates approach angles around the target cube, verifies transit clearance,
    validates clockwise and counterclockwise pivot arcs against camera edges,
    border tape, and red cubes, and returns the lowest-cost 1-stage or 2-stage plan.

    Args:
        robot_xy: Current robot center in arena coordinates (m).
        cube_xy: Target cube center in arena coordinates (m).
        goal_xy: Final destination (e.g., pre-zone line) in meters.
        red_positions: Visible red cube centers in arena coordinates (m).
        config: Navigation geometry clearances and radii.

    Returns:
        Lowest-cost reachable PushPlan, or UNREACHABLE when pivot-based options fail.
    """
    cfg = config or NavigationConfig()
    red_obs = tuple(
        (rx, ry, cfg.red_transit_radius_m)
        for rx, ry in red_positions
    )
    best_direct: _ScoredPlan | None = None
    best_two_stage: _ScoredPlan | None = None

    for step_idx in range(BORDER_SWEEP_ANGLE_STEPS):
        engage_theta = wrap_angle((FULL_TURN_RAD * step_idx) / BORDER_SWEEP_ANGLE_STEPS)
        cand_direct, cand_stage = _evaluate_engage_angle(
            robot_xy,
            cube_xy,
            goal_xy,
            engage_theta=engage_theta,
            red_positions=red_positions,
            red_obs=red_obs,
            config=cfg,
        )
        if cand_direct is not None and (best_direct is None or cand_direct.cost < best_direct.cost):
            best_direct = cand_direct
        if cand_stage is not None and (
            best_two_stage is None or cand_stage.cost < best_two_stage.cost
        ):
            best_two_stage = cand_stage

    if best_direct is not None:
        return best_direct.plan

    if best_two_stage is not None:
        return best_two_stage.plan

    return PushPlan(
        mode=PushMode.UNREACHABLE,
        approach_pose=None,
        waypoints=(),
    )


def find_stage_pivot(
    own_pose: Pose2D,
    next_goal_xy: Point2D,
    red_positions: tuple[Point2D, ...],
    *,
    config: NavigationConfig | None = None,
) -> tuple[float, int] | None:
    """Finds a safe in-place pivot from own_pose to point directly toward next_goal_xy.

    Used at intermediate stage arrival so the robot rotates with the cube still
    engaged instead of backing out and re-approaching.
    """
    cfg = config or NavigationConfig()
    red_obs = tuple(
        (rx, ry, cfg.red_transit_radius_m)
        for rx, ry in red_positions
    )
    own_xy = (own_pose.x_m, own_pose.y_m)
    if not is_corridor_clear(
        own_xy,
        next_goal_xy,
        red_positions,
        half_width_m=cfg.corridor_half_width_m,
    ):
        return None

    target_theta = wrap_angle(
        math.atan2(
            next_goal_xy[1] - own_pose.y_m,
            next_goal_xy[0] - own_pose.x_m,
        )
    )
    pivot_result = best_safe_pivot_delta(
        own_pose,
        target_theta,
        red_obs=red_obs,
        config=cfg,
    )
    if pivot_result is None:
        return None

    _, pivot_dir = pivot_result
    return target_theta, pivot_dir


def best_safe_pivot_delta(
    engage_pose: Pose2D,
    target_theta_rad: float,
    *,
    red_obs: tuple[CircularObstacle, ...],
    config: NavigationConfig,
) -> tuple[float, int] | None:
    """Returns shortest valid (delta_rad, direction) from engage_pose to target_theta_rad."""
    delta_short = wrap_angle(target_theta_rad - engage_pose.theta_rad)
    if abs(delta_short) <= POINT_EPSILON_M:
        candidates: tuple[float, ...] = (0.0,)
    else:
        delta_long = delta_short - math.copysign(FULL_TURN_RAD, delta_short)
        candidates = (
            delta_short,
            delta_long,
        )

    for delta in candidates:
        if _is_arc_safe(
            engage_pose,
            delta,
            red_obs=red_obs,
            config=config,
        ):
            direction = 0 if abs(delta) <= DEFAULT_PIVOT_MIN_ANGLE_RAD else (
                1 if delta > 0.0 else -1
            )
            return delta, direction

    return None


def _evaluate_engage_angle(
    robot_xy: Point2D,
    cube_xy: Point2D,
    goal_xy: Point2D,
    *,
    engage_theta: float,
    red_positions: tuple[Point2D, ...],
    red_obs: tuple[CircularObstacle, ...],
    config: NavigationConfig,
) -> tuple[_ScoredPlan | None, _ScoredPlan | None]:
    """Evaluates one candidate contact angle for direct and 2-stage exit paths."""
    engage_r = config.scoop_engage_offset_m
    engage_xy = (
        cube_xy[0] - engage_r * math.cos(engage_theta),
        cube_xy[1] - engage_r * math.sin(engage_theta),
    )
    engage_pose = Pose2D(
        x_m=engage_xy[0],
        y_m=engage_xy[1],
        theta_rad=engage_theta,
    )
    if not _is_engage_valid(engage_pose, red_obs=red_obs, config=config):
        return None, None

    transit_dist_m = _transit_distance(
        robot_xy,
        engage_xy,
        cube_xy=cube_xy,
        red_obs=red_obs,
        config=config,
    )
    if transit_dist_m is None:
        return None, None

    direct = _try_direct_exit(
        engage_pose,
        cube_xy,
        goal_xy,
        transit_dist_m=transit_dist_m,
        red_positions=red_positions,
        red_obs=red_obs,
        config=config,
    )
    two_stage = _try_two_stage_exit(
        engage_pose,
        cube_xy,
        goal_xy,
        transit_dist_m=transit_dist_m,
        red_positions=red_positions,
        red_obs=red_obs,
        config=config,
    )
    return direct, two_stage


def _try_direct_exit(
    engage_pose: Pose2D,
    cube_xy: Point2D,
    goal_xy: Point2D,
    *,
    transit_dist_m: float,
    red_positions: tuple[Point2D, ...],
    red_obs: tuple[CircularObstacle, ...],
    config: NavigationConfig,
) -> _ScoredPlan | None:
    """Scores a direct push (after optional in-place pivot) all the way to goal_xy."""
    engage_xy = (engage_pose.x_m, engage_pose.y_m)
    target_theta = wrap_angle(
        math.atan2(
            goal_xy[1] - engage_pose.y_m,
            goal_xy[0] - engage_pose.x_m,
        )
    )
    if _does_push_enter_wall(cube_xy, goal_xy):
        return None

    if not is_corridor_clear(
        engage_xy,
        goal_xy,
        red_positions,
        half_width_m=config.corridor_half_width_m,
    ):
        return None

    pivot_result = best_safe_pivot_delta(
        engage_pose,
        target_theta,
        red_obs=red_obs,
        config=config,
    )
    if pivot_result is None:
        return None

    delta_rad, pivot_dir = pivot_result
    engage_r = config.scoop_engage_offset_m
    cube_after_x = engage_pose.x_m + engage_r * math.cos(target_theta)
    cube_after_y = engage_pose.y_m + engage_r * math.sin(target_theta)
    rem_push_m = math.hypot(
        goal_xy[0] - cube_after_x,
        goal_xy[1] - cube_after_y,
    )
    cost = (
        transit_dist_m
        + DEFAULT_PIVOT_COST_PER_RAD_M * abs(delta_rad)
        + DEFAULT_PIVOT_PUSH_WEIGHT * rem_push_m
    )
    plan = _build_pivot_push_plan(
        PushMode.DIRECT,
        engage_pose,
        waypoints=(goal_xy,),
        target_theta_rad=target_theta,
        pivot_dir=pivot_dir,
    )
    return _ScoredPlan(cost=cost, plan=plan)


def _try_two_stage_exit(
    engage_pose: Pose2D,
    cube_xy: Point2D,
    goal_xy: Point2D,
    *,
    transit_dist_m: float,
    red_positions: tuple[Point2D, ...],
    red_obs: tuple[CircularObstacle, ...],
    config: NavigationConfig,
) -> _ScoredPlan | None:
    """Scores the best 2-stage exit when direct push corridor or rotation is blocked."""
    best: _ScoredPlan | None = None
    engage_xy = (engage_pose.x_m, engage_pose.y_m)
    engage_r = config.scoop_engage_offset_m

    for step_idx in range(BORDER_SWEEP_ANGLE_STEPS):
        exit_theta = wrap_angle((FULL_TURN_RAD * step_idx) / BORDER_SWEEP_ANGLE_STEPS)
        stage1_xy = (
            engage_pose.x_m + DEFAULT_PIVOT_STAGE_PUSH_M * math.cos(exit_theta),
            engage_pose.y_m + DEFAULT_PIVOT_STAGE_PUSH_M * math.sin(exit_theta),
        )
        is_stage1_valid = (
            not _does_push_enter_wall(cube_xy, stage1_xy)
            and is_inside_virtual_margin(stage1_xy, margin_m=config.border_margin_m)
            and is_point_clear_of_obstacles(stage1_xy, red_obs)
            and is_corridor_clear(
                engage_xy,
                stage1_xy,
                red_positions,
                half_width_m=config.corridor_half_width_m,
            )
        )
        if not is_stage1_valid:
            continue

        pivot_result = best_safe_pivot_delta(
            engage_pose,
            exit_theta,
            red_obs=red_obs,
            config=config,
        )
        if pivot_result is None:
            continue

        delta_rad, pivot_dir = pivot_result
        rem_m = math.hypot(
            goal_xy[0] - stage1_xy[0],
            goal_xy[1] - stage1_xy[1],
        )
        cost = (
            transit_dist_m
            + DEFAULT_PIVOT_COST_PER_RAD_M * abs(delta_rad)
            + DEFAULT_PIVOT_PUSH_WEIGHT * (engage_r + rem_m)
        )
        if best is None or cost < best.cost:
            best = _ScoredPlan(
                cost=cost,
                plan=_build_pivot_push_plan(
                    PushMode.TWO_STAGE,
                    engage_pose,
                    waypoints=(
                        stage1_xy,
                        goal_xy,
                    ),
                    target_theta_rad=exit_theta,
                    pivot_dir=pivot_dir,
                ),
            )

    return best


def _build_pivot_push_plan(
    mode: PushMode,
    engage_pose: Pose2D,
    *,
    waypoints: tuple[Point2D, ...],
    target_theta_rad: float,
    pivot_dir: int,
) -> PushPlan:
    """Constructs a PushPlan with optional in-place pivot metadata."""
    has_pivot = pivot_dir != 0
    end_pose = (
        Pose2D(
            x_m=engage_pose.x_m,
            y_m=engage_pose.y_m,
            theta_rad=target_theta_rad,
        )
        if has_pivot
        else None
    )
    return PushPlan(
        mode=mode,
        approach_pose=engage_pose,
        waypoints=waypoints,
        extract_motion=ExtractMotion.PIVOT_ROTATE if has_pivot else ExtractMotion.NONE,
        extract_end_pose=end_pose,
        pivot_target_theta_rad=target_theta_rad if has_pivot else None,
        pivot_direction=pivot_dir,
    )


def _is_engage_valid(
    engage_pose: Pose2D,
    *,
    red_obs: tuple[CircularObstacle, ...],
    config: NavigationConfig,
) -> bool:
    """Checks border bounds, camera FOV, and red-cube clearance at the contact pose."""
    engage_xy = (engage_pose.x_m, engage_pose.y_m)
    is_inner = is_inside_virtual_margin(
        engage_xy,
        margin_m=config.border_pickup_margin_m,
    )
    is_outer = config.outer_excursion_m > 0.0 and is_inside_virtual_margin(
        engage_xy,
        bounds=config.outer_bounds(),
    )
    is_rear_ok = config.outer_excursion_m > 0.0 or is_rear_clear_for_camera(engage_pose)
    return (
        (is_inner or is_outer)
        and is_rear_ok
        and _is_line_sensor_safe(engage_pose, config=config)
        and is_point_clear_of_obstacles(engage_xy, red_obs)
    )


def _transit_distance(
    robot_xy: Point2D,
    engage_xy: Point2D,
    *,
    cube_xy: Point2D,
    red_obs: tuple[CircularObstacle, ...],
    config: NavigationConfig,
) -> float | None:
    """Computes transit path length around red cubes (and target cube when outside)."""
    engage_r = config.scoop_engage_offset_m
    robot_to_cube_m = math.hypot(
        robot_xy[0] - cube_xy[0],
        robot_xy[1] - cube_xy[1],
    )
    obstacles = list(red_obs)
    if robot_to_cube_m > engage_r and engage_r > CONTACT_CUBE_OBSTACLE_MARGIN_M:
        obstacles.append((cube_xy[0], cube_xy[1], engage_r - CONTACT_CUBE_OBSTACLE_MARGIN_M))

    waypoints = plan_transit_waypoints(
        robot_xy,
        engage_xy,
        tuple(obstacles),
        config=config,
    )
    if not waypoints:
        return None

    total_m = 0.0
    prev = robot_xy
    for point in waypoints:
        total_m += math.hypot(
            point[0] - prev[0],
            point[1] - prev[1],
        )
        prev = point

    return total_m


def _is_arc_safe(
    engage_pose: Pose2D,
    delta_rad: float,
    *,
    red_obs: tuple[CircularObstacle, ...],
    config: NavigationConfig,
) -> bool:
    """Verifies camera visibility, line tape clearance, and red safety across pivot arc."""
    steps = max(
        1,
        int(math.ceil(abs(delta_rad) / SCOOP_PIVOT_STEP_RAD)),
    )
    engage_r = config.scoop_engage_offset_m
    for sample_idx in range(steps + 1):
        theta_k = wrap_angle(engage_pose.theta_rad + (delta_rad * sample_idx) / steps)
        pose_k = Pose2D(
            x_m=engage_pose.x_m,
            y_m=engage_pose.y_m,
            theta_rad=theta_k,
        )
        cube_k = (
            engage_pose.x_m + engage_r * math.cos(theta_k),
            engage_pose.y_m + engage_r * math.sin(theta_k),
        )
        is_rear_ok = config.outer_excursion_m > 0.0 or is_rear_clear_for_camera(pose_k)
        is_cube_in_arena = (
            is_inside_virtual_margin(
                cube_k,
                bounds=config.outer_bounds(),
            )
            if config.outer_excursion_m > 0.0
            else (
                CUBE_ARENA_MARGIN_M <= cube_k[0] <= ARENA_WIDTH_M - CUBE_ARENA_MARGIN_M
                and CUBE_ARENA_MARGIN_M <= cube_k[1] <= ARENA_HEIGHT_M - CUBE_ARENA_MARGIN_M
            )
        )
        is_step_ok = (
            is_rear_ok
            and is_cube_in_arena
            and _is_line_sensor_safe(pose_k, config=config)
            and is_point_clear_of_obstacles(cube_k, red_obs)
        )
        if not is_step_ok:
            return False

    return True


def _is_line_sensor_safe(
    pose: Pose2D,
    *,
    config: NavigationConfig,
) -> bool:
    """Returns True when the front floor sensor stays clear of black border tape."""
    if config.outer_excursion_m > 0.0:
        return True

    sx = pose.x_m + DEFAULT_LINE_SENSOR_AHEAD_M * math.cos(pose.theta_rad)
    sy = pose.y_m + DEFAULT_LINE_SENSOR_AHEAD_M * math.sin(pose.theta_rad)
    is_in_notch = sx >= ARENA_WIDTH_M and ZONE_MIN_Y_M <= sy <= ZONE_MAX_Y_M
    if is_in_notch:
        return True

    margin = DEFAULT_LINE_SENSOR_MARGIN_M
    return margin <= sx <= ARENA_WIDTH_M - margin and margin <= sy <= ARENA_HEIGHT_M - margin
