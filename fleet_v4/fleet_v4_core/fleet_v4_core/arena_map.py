"""Arena bounds, safe margins, approach poses, and obstacle circle geometry.

Centralizes all physical dimensions from docs/arena.md and enforces the 0.15 m
virtual border margin, in-zone pre-zone lanes (Ferb y=0.31, Phineas y=0.40),
and the red-cube clearance circles.
"""

import math
from dataclasses import dataclass, replace

from fleet_v4_core.constants import (
    APPROACH_ANGLE_HYSTERESIS_M,
    APPROACH_ANGLE_OFFSETS_RAD,
    APPROACH_CONTACT_STANDOFF_M,
    APPROACH_TURN_COST_M_PER_RAD,
    CLOSE_APPROACH_PENALTY_M,
    CUBE_SIZE_M,
    DEFAULT_DELIVER_SLOT_X_M,
    DEFAULT_DELIVER_SLOT_Y_M,
    DEFAULT_PRE_ZONE_DIRECT_SLOT_MARGIN_M,
    DIRECT_PUSH_MAX_ANGLE_RAD,
    FULL_CIRCLE_DEG,
    IN_ZONE_LANE_LOWER_Y_M,
    IN_ZONE_LANE_UPPER_Y_M,
    OMNI_ANGLE_DEDUP_RAD,
    OMNI_APPROACH_STEP_DEG,
    PIVOT_APPROACH_ANGLES_RAD,
    POINT_EPSILON_M,
    PRE_ZONE_X_M,
    REAR_VISIBILITY_MARGIN_M,
    SEAT_ENTRY_MAX_AHEAD_M,
    SEAT_LATERAL_STRAFE_TOL_M,
    SEGMENT_SAMPLE_STEP_M,
    STANDOFF_TURN_GAP_M,
    STRAFE_APPROACH_MAX_HEADING_RAD,
    TWO_STAGE_MIN_WAYPOINTS,
    CubeColor,
    CubeTag,
    ObstacleKind,
    PushStrategy,
    RobotName,
)
from fleet_v4_core.footprint_guard import (
    min_border_gap_m,
    red_footprint_gap_m,
)
from fleet_v4_core.math_utils import clamp, wrap_angle
from fleet_v4_core.types import (
    ArenaMapConfig,
    CubeObservation,
    Point2D,
    Pose2D,
)
from fleet_v4_core.zone_rotation_guard import is_scoop_in_protected_zone


@dataclass(frozen=True)
class CircularObstacle:
    """Inflated circular keep-out region in arena coordinates (meters)."""

    x_m: float
    y_m: float
    radius_m: float
    kind: ObstacleKind
    obstacle_id: int = 0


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


def doorway_y_bounds_at_x(
    x_m: float,
    config: ArenaMapConfig | None = None,
) -> tuple[float, float]:
    """Returns the flared doorway funnel ``(min_y_m, max_y_m)`` at world coordinate ``x_m``.

    Opens from ``[zone_funnel_min_y_m, zone_funnel_max_y_m]`` at the right transit margin
    (``width_m - safe_margin_m``) and converges linearly to ``[zone_min_y_m, zone_max_y_m]``
    at the delivery opening (``width_m``).
    """
    cfg = config or ArenaMapConfig()
    mouth_x_m = cfg.width_m - cfg.safe_margin_m
    if x_m <= mouth_x_m:
        return (cfg.zone_funnel_min_y_m, cfg.zone_funnel_max_y_m)
    if x_m >= cfg.width_m or cfg.safe_margin_m <= POINT_EPSILON_M:
        return (cfg.zone_min_y_m, cfg.zone_max_y_m)

    frac = (x_m - mouth_x_m) / cfg.safe_margin_m
    min_y_m = cfg.zone_funnel_min_y_m + frac * (cfg.zone_min_y_m - cfg.zone_funnel_min_y_m)
    max_y_m = cfg.zone_funnel_max_y_m + frac * (cfg.zone_max_y_m - cfg.zone_funnel_max_y_m)
    return (min_y_m, max_y_m)


def is_point_in_doorway_corridor(
    point_xy: Point2D,
    config: ArenaMapConfig | None = None,
) -> bool:
    """Returns True when point_xy lies past the right transit margin inside the delivery funnel."""
    cfg = config or ArenaMapConfig()
    x_m, y_m = point_xy
    min_y_m, max_y_m = doorway_y_bounds_at_x(x_m, cfg)
    return x_m > cfg.width_m - cfg.safe_margin_m and min_y_m <= y_m <= max_y_m


def is_point_in_safe_arena(
    point_xy: Point2D,
    *,
    allow_zone_notch: bool = False,
    config: ArenaMapConfig | None = None,
) -> bool:
    """Returns True when point_xy stays inside the flared-doorway safe arena polygon."""
    cfg = config or ArenaMapConfig()
    x_m, y_m = point_xy
    margin_m = cfg.safe_margin_m
    is_in_main_box = (
        margin_m <= x_m <= cfg.width_m - margin_m and margin_m <= y_m <= cfg.height_m - margin_m
    )
    if is_in_main_box:
        return True

    max_corridor_x_m = cfg.zone_max_x_m if allow_zone_notch else cfg.width_m
    min_y_m, max_y_m = doorway_y_bounds_at_x(x_m, cfg)
    return cfg.width_m - margin_m < x_m <= max_corridor_x_m and min_y_m <= y_m <= max_y_m


def clamp_to_safe_arena(
    point_xy: Point2D,
    config: ArenaMapConfig | None = None,
    *,
    allow_zone_notch: bool = False,
) -> Point2D:
    """Clamps an (x_m, y_m) point into the flared-doorway safe arena polygon."""
    cfg = config or ArenaMapConfig()
    margin_m = cfg.safe_margin_m
    min_y_m, max_y_m = doorway_y_bounds_at_x(point_xy[0], cfg)
    is_in_funnel_y = min_y_m <= point_xy[1] <= max_y_m
    if is_in_funnel_y and point_xy[0] > cfg.width_m - margin_m:
        max_x_m = cfg.zone_max_x_m if allow_zone_notch else cfg.width_m
        return (clamp(point_xy[0], margin_m, max_x_m), point_xy[1])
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


def is_robot_pose_visible(
    pose: Pose2D,
    *,
    config: ArenaMapConfig | None = None,
) -> bool:
    """Returns True when both robot center and roof-arrow rear stay visible inside bounds."""
    cfg = config or ArenaMapConfig()
    if not is_point_in_safe_arena((pose.x_m, pose.y_m), config=cfg):
        return False

    rear_reach_m = cfg.geometry.rear_reach_m
    rear_x_m = pose.x_m - rear_reach_m * math.cos(pose.theta_rad)
    rear_y_m = pose.y_m - rear_reach_m * math.sin(pose.theta_rad)
    is_rear_x_ok = REAR_VISIBILITY_MARGIN_M <= rear_x_m <= (cfg.width_m - REAR_VISIBILITY_MARGIN_M)
    is_rear_y_ok = REAR_VISIBILITY_MARGIN_M <= rear_y_m <= (cfg.height_m - REAR_VISIBILITY_MARGIN_M)
    return is_rear_x_ok and is_rear_y_ok


def _is_approach_clear(
    pose: Pose2D,
    *,
    red_cubes_xy: tuple[Point2D, ...],
    peer_pose: Pose2D | None,
    config: ArenaMapConfig,
) -> bool:
    if not is_robot_pose_visible(pose, config=config):
        return False

    red_gap_m = red_footprint_gap_m(
        pose,
        red_cubes_xy,
        geometry=config.geometry,
    )
    if red_gap_m < config.red_gap_m:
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
    target_cube_id: int = 0,
    config: ArenaMapConfig | None = None,
) -> tuple[CircularObstacle, ...]:
    """Builds circular keep-out regions for red cubes, loose cubes, and the peer robot.

    The target cube gets the wider circle in which the robot can also turn, because the route
    ends with a turn beside it.
    """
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
        if obs is None:
            continue
        if target_cube_id > 0 and cube.cube_id == target_cube_id:
            obs = replace(obs, radius_m=turn_clearance_m(cfg))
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


@dataclass(frozen=True)
class PushPlan:
    """Chosen push strategy, approach pose, and lane/waypoints for a cube."""

    strategy: PushStrategy
    approach_pose: Pose2D
    push_goal_xy: Point2D
    lane_y_m: float
    waypoints: tuple[Point2D, ...] = ()
    is_standoff: bool = False
    """Whether approach_pose leaves room to turn without sweeping the cube."""


def turn_clearance_m(config: ArenaMapConfig) -> float:
    """Returns the pose-to-cube distance at which turning cannot hit the cube, in meters."""
    cube_half_diagonal_m = math.hypot(CUBE_SIZE_M, CUBE_SIZE_M) / 2.0
    return config.geometry.scoop_sweep_radius_m + cube_half_diagonal_m


def is_straight_entry_clear(
    pose: Pose2D,
    cube_xy: Point2D,
    *,
    red_cubes_xy: tuple[Point2D, ...] = (),
    peer_pose: Pose2D | None = None,
    config: ArenaMapConfig | None = None,
) -> bool:
    """Returns True when driving straight from pose seats the cube without touching anything.

    Args:
        pose: Current robot pose (meters, radians).
        cube_xy: Target cube coordinates in the arena frame (meters).
        red_cubes_xy: Red obstacle cube positions (meters).
        peer_pose: Peer robot pose (meters, radians), or ``None``.
        config: Arena dimensions, clearances, and robot geometry.

    Returns:
        ``True`` if the cube is centered ahead and the contact pose is free.
    """
    cfg = config or ArenaMapConfig()
    cos_t = math.cos(pose.theta_rad)
    sin_t = math.sin(pose.theta_rad)
    dx_m = cube_xy[0] - pose.x_m
    dy_m = cube_xy[1] - pose.y_m
    ahead_m = cos_t * dx_m + sin_t * dy_m
    lateral_m = -sin_t * dx_m + cos_t * dy_m
    is_in_reach = cfg.geometry.body_front_x_m <= ahead_m <= SEAT_ENTRY_MAX_AHEAD_M
    if not is_in_reach or abs(lateral_m) > SEAT_LATERAL_STRAFE_TOL_M:
        return False
    travel_m = max(0.0, ahead_m - cfg.geometry.contact_x_m)
    contact = Pose2D(
        pose.x_m + travel_m * cos_t,
        pose.y_m + travel_m * sin_t,
        pose.theta_rad,
    )
    return _is_omni_approach_clear(
        contact,
        red_cubes_xy=red_cubes_xy,
        peer_pose=peer_pose,
        config=cfg,
    )


def select_omni_approach_candidates(
    cube_xy: Point2D,
    push_goal_xy: Point2D,
    *,
    own_pose: Pose2D | None = None,
    red_cubes_xy: tuple[Point2D, ...] = (),
    peer_pose: Pose2D | None = None,
    extract_waypoints: tuple[Point2D, ...] = (),
    standoff_m: float | None = None,
    preferred_theta_rad: float | None = None,
    config: ArenaMapConfig | None = None,
) -> tuple[PushPlan, ...]:
    """Generates and ranks safe 360-degree contact PushPlans around cube_xy.

    Args:
        cube_xy: Target cube coordinates in the arena frame (meters).
        push_goal_xy: Destination point toward Perry's pre-zone or delivery slot.
        own_pose: Current robot pose used to rank candidates by travel + reorientation cost.
        red_cubes_xy: Red obstacle cube positions (meters).
        peer_pose: Peer robot pose (meters, radians), or ``None``.
        extract_waypoints: Multi-segment cube detour waypoints when a red cube blocks straight push.
        standoff_m: Optional override for robot-center-to-cube contact standoff (meters).
        config: Arena dimensions and clearance configuration.

    Returns:
        Tuple of valid ``PushPlan`` options ordered from lowest estimated cost to highest.
    """
    cfg = config or ArenaMapConfig()
    if math.hypot(push_goal_xy[0] - cube_xy[0], push_goal_xy[1] - cube_xy[1]) <= POINT_EPSILON_M:
        return ()

    plans: list[tuple[float, PushPlan]] = []
    if len(extract_waypoints) >= TWO_STAGE_MIN_WAYPOINTS:
        two_stage = _build_two_stage_plan(
            cube_xy,
            push_goal_xy,
            extract_waypoints=extract_waypoints,
            red_cubes_xy=red_cubes_xy,
            peer_pose=peer_pose,
            config=cfg,
        )
        if two_stage is not None:
            plans.append((-1.0, two_stage))

    goal_angle_rad = math.atan2(push_goal_xy[1] - cube_xy[1], push_goal_xy[0] - cube_xy[0])
    eff_standoff_m = APPROACH_CONTACT_STANDOFF_M if standoff_m is None else standoff_m
    angles_rad = _collect_360_angles(
        cube_xy,
        own_pose=own_pose,
        goal_angle_rad=goal_angle_rad,
    )
    for angle_rad in angles_rad:
        candidate = _candidate_approach_pose(
            cube_xy,
            base_angle_rad=angle_rad,
            angle_offset_rad=0.0,
            standoff_m=eff_standoff_m,
        )
        allow_doorway_scoop = (
            is_point_in_doorway_corridor(cube_xy, cfg)
            and abs(candidate.theta_rad) <= STRAFE_APPROACH_MAX_HEADING_RAD
            and candidate.x_m <= cfg.width_m
        )
        if not _is_omni_approach_clear(
            candidate,
            red_cubes_xy=red_cubes_xy,
            peer_pose=peer_pose,
            allow_doorway_scoop=allow_doorway_scoop,
            config=cfg,
        ):
            continue
        if not _is_contact_clear(
            cube_xy,
            angle_rad,
            red_cubes_xy=red_cubes_xy,
            config=cfg,
        ):
            continue

        # The close pose must be free in both cases: the straight entry passes through it.
        standoff = _candidate_approach_pose(
            cube_xy,
            base_angle_rad=angle_rad,
            angle_offset_rad=0.0,
            standoff_m=turn_clearance_m(cfg) + STANDOFF_TURN_GAP_M,
        )
        is_standoff = standoff_m is None and _is_omni_approach_clear(
            standoff,
            red_cubes_xy=red_cubes_xy,
            peer_pose=peer_pose,
            allow_doorway_scoop=allow_doorway_scoop,
            config=cfg,
        )
        if is_standoff:
            candidate = standoff

        turn_err_rad = abs(wrap_angle(goal_angle_rad - candidate.theta_rad))
        travel_m = (
            math.hypot(candidate.x_m - own_pose.x_m, candidate.y_m - own_pose.y_m)
            if own_pose is not None
            else 0.0
        )
        hysteresis_bonus_m = (
            APPROACH_ANGLE_HYSTERESIS_M
            if preferred_theta_rad is not None
            and abs(wrap_angle(candidate.theta_rad - preferred_theta_rad))
            <= DIRECT_PUSH_MAX_ANGLE_RAD
            else 0.0
        )
        close_penalty_m = 0.0 if is_standoff else CLOSE_APPROACH_PENALTY_M
        cost_m = (
            travel_m
            + APPROACH_TURN_COST_M_PER_RAD * turn_err_rad
            + close_penalty_m
            - hysteresis_bonus_m
        )
        strategy = strategy_for_approach_angle(
            candidate.theta_rad,
            goal_angle_rad=goal_angle_rad,
        )
        plans.append(
            (
                cost_m,
                PushPlan(
                    strategy=strategy,
                    approach_pose=candidate,
                    push_goal_xy=push_goal_xy,
                    lane_y_m=push_goal_xy[1],
                    is_standoff=is_standoff,
                ),
            )
        )

    plans.sort(key=lambda item: item[0])
    return tuple(plan for _, plan in plans)


def select_omni_approach_pose(
    cube_xy: Point2D,
    push_goal_xy: Point2D,
    *,
    own_pose: Pose2D | None = None,
    red_cubes_xy: tuple[Point2D, ...] = (),
    peer_pose: Pose2D | None = None,
    extract_waypoints: tuple[Point2D, ...] = (),
    standoff_m: float | None = None,
    preferred_theta_rad: float | None = None,
    config: ArenaMapConfig | None = None,
) -> PushPlan | None:
    """Returns the lowest-cost safe 360-degree PushPlan around cube_xy, or None."""
    candidates = select_omni_approach_candidates(
        cube_xy,
        push_goal_xy,
        own_pose=own_pose,
        red_cubes_xy=red_cubes_xy,
        peer_pose=peer_pose,
        extract_waypoints=extract_waypoints,
        standoff_m=standoff_m,
        preferred_theta_rad=preferred_theta_rad,
        config=config,
    )
    return candidates[0] if candidates else None


def _collect_360_angles(
    cube_xy: Point2D,
    *,
    own_pose: Pose2D | None,
    goal_angle_rad: float,
) -> tuple[float, ...]:
    raw_angles = [wrap_angle(goal_angle_rad), 0.0]
    if own_pose is not None:
        dx_m = cube_xy[0] - own_pose.x_m
        dy_m = cube_xy[1] - own_pose.y_m
        if math.hypot(dx_m, dy_m) > POINT_EPSILON_M:
            raw_angles.append(wrap_angle(math.atan2(dy_m, dx_m)))
    for deg in range(0, FULL_CIRCLE_DEG, OMNI_APPROACH_STEP_DEG):
        raw_angles.append(wrap_angle(math.radians(deg)))

    deduped: list[float] = []
    for angle in raw_angles:
        if all(abs(wrap_angle(angle - existing)) >= OMNI_ANGLE_DEDUP_RAD for existing in deduped):
            deduped.append(angle)
    return tuple(deduped)


def _is_contact_clear(
    cube_xy: Point2D,
    theta_rad: float,
    *,
    red_cubes_xy: tuple[Point2D, ...],
    config: ArenaMapConfig,
) -> bool:
    """Returns True when the robot fits where the cube finally touches the blade."""
    contact = _candidate_approach_pose(
        cube_xy,
        base_angle_rad=theta_rad,
        angle_offset_rad=0.0,
        standoff_m=config.geometry.contact_x_m,
    )
    red_gap_m = red_footprint_gap_m(
        contact,
        red_cubes_xy,
        geometry=config.geometry,
    )
    return (
        red_gap_m >= config.red_gap_m
        and min_border_gap_m(contact, config=config) >= config.border_stop_m
    )


def _is_omni_approach_clear(
    pose: Pose2D,
    *,
    red_cubes_xy: tuple[Point2D, ...],
    peer_pose: Pose2D | None,
    allow_doorway_scoop: bool = False,
    config: ArenaMapConfig,
) -> bool:
    if min_border_gap_m(pose, config=config) < config.border_stop_m:
        return False
    if not allow_doorway_scoop and is_scoop_in_protected_zone(pose, config=config):
        return False
    return _is_approach_clear(
        pose,
        red_cubes_xy=red_cubes_xy,
        peer_pose=peer_pose,
        config=config,
    )


def strategy_for_approach_angle(
    theta_rad: float,
    *,
    goal_angle_rad: float,
) -> PushStrategy:
    """Returns how a cube captured at heading theta_rad is brought toward the goal."""
    is_direct = (
        abs(wrap_angle(goal_angle_rad - theta_rad)) <= DIRECT_PUSH_MAX_ANGLE_RAD
        and abs(theta_rad) <= DIRECT_PUSH_MAX_ANGLE_RAD
    )
    if is_direct:
        return PushStrategy.DIRECT_PUSH
    if abs(theta_rad) <= STRAFE_APPROACH_MAX_HEADING_RAD:
        return PushStrategy.STRAFE_TO_LANE
    return PushStrategy.CAPTURE_AND_PIVOT


def choose_push_plan(
    cube_xy: Point2D,
    push_goal_xy: Point2D,
    *,
    red_cubes_xy: tuple[Point2D, ...] = (),
    peer_pose: Pose2D | None = None,
    extract_waypoints: tuple[Point2D, ...] = (),
    config: ArenaMapConfig | None = None,
) -> PushPlan | None:
    """Selects DIRECT_PUSH, STRAFE_TO_LANE, or TWO_STAGE_EXTRACT from geometry."""
    cfg = config or ArenaMapConfig()
    dx_m = push_goal_xy[0] - cube_xy[0]
    dy_m = push_goal_xy[1] - cube_xy[1]
    if math.hypot(dx_m, dy_m) <= POINT_EPSILON_M:
        return None

    if len(extract_waypoints) >= TWO_STAGE_MIN_WAYPOINTS:
        two_stage = _build_two_stage_plan(
            cube_xy,
            push_goal_xy,
            extract_waypoints=extract_waypoints,
            red_cubes_xy=red_cubes_xy,
            peer_pose=peer_pose,
            config=cfg,
        )
        if two_stage is not None:
            return two_stage

    direct_angle_rad = abs(math.atan2(dy_m, dx_m))
    direct_approach = compute_approach_pose(
        cube_xy,
        push_goal_xy,
        red_cubes_xy=red_cubes_xy,
        peer_pose=peer_pose,
        config=cfg,
    )
    if (
        direct_approach is not None
        and direct_angle_rad <= DIRECT_PUSH_MAX_ANGLE_RAD
        and abs(direct_approach.theta_rad) <= DIRECT_PUSH_MAX_ANGLE_RAD
    ):
        return PushPlan(
            strategy=PushStrategy.DIRECT_PUSH,
            approach_pose=direct_approach,
            push_goal_xy=push_goal_xy,
            lane_y_m=push_goal_xy[1],
        )

    front_capture = _candidate_approach_pose(
        cube_xy,
        base_angle_rad=0.0,
        angle_offset_rad=0.0,
        standoff_m=cfg.approach_standoff_m,
    )
    is_front_clear = _is_approach_clear(
        front_capture,
        red_cubes_xy=red_cubes_xy,
        peer_pose=peer_pose,
        config=cfg,
    )
    if is_front_clear:
        return PushPlan(
            strategy=PushStrategy.STRAFE_TO_LANE,
            approach_pose=front_capture,
            push_goal_xy=push_goal_xy,
            lane_y_m=push_goal_xy[1],
        )

    pivot_approach = _find_pivot_approach(
        cube_xy,
        push_goal_xy,
        red_cubes_xy=red_cubes_xy,
        peer_pose=peer_pose,
        config=cfg,
    )
    if pivot_approach is not None:
        return PushPlan(
            strategy=PushStrategy.CAPTURE_AND_PIVOT,
            approach_pose=pivot_approach,
            push_goal_xy=push_goal_xy,
            lane_y_m=push_goal_xy[1],
        )

    if direct_approach is not None:
        return PushPlan(
            strategy=PushStrategy.DIRECT_PUSH,
            approach_pose=direct_approach,
            push_goal_xy=push_goal_xy,
            lane_y_m=push_goal_xy[1],
        )

    if len(extract_waypoints) >= 2:
        return _build_two_stage_plan(
            cube_xy,
            push_goal_xy,
            extract_waypoints=extract_waypoints,
            red_cubes_xy=red_cubes_xy,
            peer_pose=peer_pose,
            config=cfg,
        )

    return None


def _find_pivot_approach(
    cube_xy: Point2D,
    push_goal_xy: Point2D,
    *,
    red_cubes_xy: tuple[Point2D, ...],
    peer_pose: Pose2D | None,
    config: ArenaMapConfig,
) -> Pose2D | None:
    if cube_xy[0] < config.geometry.rear_reach_m + REAR_VISIBILITY_MARGIN_M:
        return None

    base_angle_rad = math.atan2(push_goal_xy[1] - cube_xy[1], push_goal_xy[0] - cube_xy[0])
    for angle_offset_rad in PIVOT_APPROACH_ANGLES_RAD:
        candidate = _candidate_approach_pose(
            cube_xy,
            base_angle_rad=base_angle_rad,
            angle_offset_rad=angle_offset_rad,
            standoff_m=config.approach_standoff_m,
        )
        if _is_approach_clear(
            candidate,
            red_cubes_xy=red_cubes_xy,
            peer_pose=peer_pose,
            config=config,
        ):
            return candidate

    return None


def _build_two_stage_plan(
    cube_xy: Point2D,
    push_goal_xy: Point2D,
    *,
    extract_waypoints: tuple[Point2D, ...],
    red_cubes_xy: tuple[Point2D, ...],
    peer_pose: Pose2D | None,
    config: ArenaMapConfig,
) -> PushPlan | None:
    stage1_goal = extract_waypoints[1]
    stage1_approach = compute_approach_pose(
        cube_xy,
        stage1_goal,
        red_cubes_xy=red_cubes_xy,
        peer_pose=peer_pose,
        config=config,
    )
    if stage1_approach is None:
        return None

    return PushPlan(
        strategy=PushStrategy.TWO_STAGE_EXTRACT,
        approach_pose=stage1_approach,
        push_goal_xy=stage1_goal,
        lane_y_m=push_goal_xy[1],
        waypoints=extract_waypoints,
    )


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
        math.hypot(cube.x_m - rx, cube.y_m - ry) < cfg.red_guard_dist_m for rx, ry in red_cubes_xy
    )
    if is_guarded:
        return CubeTag.GUARDED_BY_RED

    push_goal_xy = resolve_push_goal_xy(cube_xy, pre_zone_xy=pre_zone_xy)
    if select_omni_approach_pose(cube_xy, push_goal_xy, config=cfg) is None:
        return CubeTag.NEAR_BORDER
    if (
        select_omni_approach_pose(
            cube_xy,
            push_goal_xy,
            red_cubes_xy=red_cubes_xy,
            config=cfg,
        )
        is None
    ):
        return CubeTag.GUARDED_BY_RED
    if (
        peer_pose is not None
        and select_omni_approach_pose(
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
