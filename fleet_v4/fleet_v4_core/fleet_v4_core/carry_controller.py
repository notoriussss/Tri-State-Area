"""Unified single-axis cube transport controller (strafe, pivot, and straight push)."""

import math
from dataclasses import dataclass, field

from fleet_v4_core.constants import (
    ARENA_CENTER_X_M,
    ARENA_CENTER_Y_M,
    CUBE_CARRY_ALIGN_TOL_RAD,
    CUBE_CARRY_EXIT_TOL_RAD,
    CUBE_CARRY_STRAFE_LANE_MARGIN_M,
    CUBE_CARRY_STRAFE_MIN_COS,
    CUBE_PIVOT_HOLD_VX_MPS,
    CUBE_PIVOT_TURN_RADPS,
    DEFAULT_CUBE_STRAFE_HOLD_VX_MPS,
    DEFAULT_CUBE_STRAFE_SPEED_MPS,
    DEFAULT_DELIVER_SLOT_Y_M,
    DEFAULT_SCOOP_MAX_LATERAL_M,
    FOOTPRINT_LOOKAHEAD_S,
    FOOTPRINT_SLOW_MIN_SCALE,
    FOOTPRINT_UNSTICK_SPEED_MPS,
    FULL_TURN_RAD,
    PINCH_OPPOSE_DOT_THRESHOLD,
    POINT_EPSILON_M,
    PRE_ZONE_X_M,
    QUARTER_TURN_RAD,
    SCOOP_CONTACT_MAX_AHEAD_M,
    SCOOP_CONTACT_MAX_LATERAL_M,
    SEAT_LATERAL_STRAFE_TOL_M,
    STRAFE_LANE_ARRIVAL_Y_TOL_M,
    CarryPhase,
)
from fleet_v4_core.footprint_guard import (
    can_pivot_safely,
    guard_arena_footprint,
    pivot_red_radius_m,
)
from fleet_v4_core.math_utils import wrap_angle
from fleet_v4_core.motion import (
    MotionConfig,
    compute_cube_guided_push,
    pure_strafe,
    pure_straight,
)
from fleet_v4_core.types import (
    ZERO_VELOCITY_CMD,
    ArenaMapConfig,
    Point2D,
    Pose2D,
    VelocityCmd,
)


@dataclass(frozen=True)
class CarryConfig:
    """Lane, speed, and geometry tuning parameters for cube carry control."""

    lane_y_m: float = DEFAULT_DELIVER_SLOT_Y_M
    allow_lane_strafe: bool = True
    strafe_speed_mps: float = DEFAULT_CUBE_STRAFE_SPEED_MPS
    strafe_hold_vx_mps: float = DEFAULT_CUBE_STRAFE_HOLD_VX_MPS
    contact_max_ahead_m: float = SCOOP_CONTACT_MAX_AHEAD_M
    motion_cfg: MotionConfig = field(default_factory=MotionConfig)
    arena_cfg: ArenaMapConfig = field(default_factory=ArenaMapConfig)


@dataclass(frozen=True)
class CarryDecision:
    """Velocity command, active carry sub-phase, and abort signal for one tick."""

    cmd: VelocityCmd
    phase: CarryPhase
    should_abort: bool = False


def compute_carry_cmd(
    own_pose: Pose2D,
    cube_xy: Point2D,
    goal_xy: Point2D,
    *,
    config: CarryConfig | None = None,
    red_cubes_xy: tuple[Point2D, ...] = (),
    peer_pose: Pose2D | None = None,
    line_start_xy: Point2D | None = None,
    active_phase: CarryPhase = CarryPhase.PUSH,
) -> CarryDecision:
    """Chooses safe strafe, pivot, or straight push to move a captured cube to goal_xy.

    Args:
        own_pose: Robot center pose in the arena frame (meters, radians).
        cube_xy: Captured cube coordinates in the arena frame (meters).
        goal_xy: Next push waypoint or pre-zone target (meters).
        config: Lane y-coordinate, strafe speeds, and motion/arena parameters.
        red_cubes_xy: Red obstacle cube coordinates (meters).
        peer_pose: Peer robot pose (meters, radians), or ``None``.
        line_start_xy: Straight-push reference origin for cross-track steering.
        active_phase: Previous CarryPhase used for pivot exit hysteresis.

    Returns:
        ``CarryDecision`` containing a single-axis-dominant VelocityCmd and phase.
    """
    cfg = config or CarryConfig()
    m_cfg = cfg.motion_cfg
    a_cfg = cfg.arena_cfg

    ahead_m, lateral_m = _cube_body_xy(own_pose, cube_xy)
    is_near_lane_handoff = (
        cfg.allow_lane_strafe
        and cube_xy[0] >= PRE_ZONE_X_M - CUBE_CARRY_STRAFE_LANE_MARGIN_M
        and abs(wrap_angle(own_pose.theta_rad)) <= CUBE_CARRY_ALIGN_TOL_RAD
        and abs(math.cos(own_pose.theta_rad)) >= CUBE_CARRY_STRAFE_MIN_COS
    )
    dy_lane_m = cfg.lane_y_m - cube_xy[1]
    will_strafe = is_near_lane_handoff and abs(dy_lane_m) > STRAFE_LANE_ARRIVAL_Y_TOL_M

    desired_rad = math.atan2(goal_xy[1] - cube_xy[1], goal_xy[0] - cube_xy[0])
    err_rad = wrap_angle(desired_rad - own_pose.theta_rad)
    align_tol_rad = (
        CUBE_CARRY_EXIT_TOL_RAD
        if active_phase == CarryPhase.PIVOT
        else CUBE_CARRY_ALIGN_TOL_RAD
    )
    will_pivot_or_unstick = abs(err_rad) > align_tol_rad
    needs_lateral_center = abs(lateral_m) > SCOOP_CONTACT_MAX_LATERAL_M or (
        active_phase == CarryPhase.SEAT and abs(lateral_m) > SEAT_LATERAL_STRAFE_TOL_M
    )
    needs_seat_before_maneuver = (
        active_phase != CarryPhase.PUSH
        or will_strafe
        or will_pivot_or_unstick
        or needs_lateral_center
    )
    if ahead_m > cfg.contact_max_ahead_m and needs_seat_before_maneuver:
        return _compute_seat_cmd(
            own_pose,
            lateral_m=lateral_m,
            needs_lateral_center=needs_lateral_center,
            cfg=cfg,
        )

    if will_strafe:
        vy_sign = dy_lane_m * math.cos(own_pose.theta_rad)
        return CarryDecision(
            VelocityCmd(
                cfg.strafe_hold_vx_mps,
                math.copysign(cfg.strafe_speed_mps, vy_sign),
                0.0,
            ),
            CarryPhase.STRAFE,
        )

    if will_pivot_or_unstick:
        pivot_delta_rad = _choose_safe_pivot_delta(
            own_pose,
            err_rad=err_rad,
            red_cubes_xy=red_cubes_xy,
            peer_pose=peer_pose,
            arena_cfg=a_cfg,
        )
        if pivot_delta_rad is not None:
            drift_m = CUBE_PIVOT_HOLD_VX_MPS * FOOTPRINT_LOOKAHEAD_S
            drifted_pose = Pose2D(
                own_pose.x_m + drift_m * math.cos(own_pose.theta_rad),
                own_pose.y_m + drift_m * math.sin(own_pose.theta_rad),
                own_pose.theta_rad,
            )
            hold_vx = (
                CUBE_PIVOT_HOLD_VX_MPS
                if can_pivot_safely(
                    drifted_pose,
                    red_cubes_xy=red_cubes_xy,
                    peer_pose=peer_pose,
                    turn_delta_rad=pivot_delta_rad,
                    config=a_cfg,
                )
                else 0.0
            )
            return CarryDecision(
                VelocityCmd(
                    hold_vx,
                    0.0,
                    math.copysign(CUBE_PIVOT_TURN_RADPS, pivot_delta_rad),
                ),
                CarryPhase.PIVOT,
            )
        return CarryDecision(
            _compute_border_unstick_cmd(
                own_pose,
                red_cubes_xy=red_cubes_xy,
                peer_pose=peer_pose,
                arena_cfg=a_cfg,
                push_speed_mps=m_cfg.push_speed_mps,
                strafe_speed_mps=cfg.strafe_speed_mps,
                strafe_hold_vx_mps=cfg.strafe_hold_vx_mps,
            ),
            CarryPhase.UNSTICK,
        )

    push_res = compute_cube_guided_push(
        own_pose,
        cube_xy,
        goal_xy,
        line_start_xy=line_start_xy,
        config=m_cfg,
    )
    if push_res.should_abort:
        return CarryDecision(ZERO_VELOCITY_CMD, CarryPhase.PUSH, should_abort=True)

    return CarryDecision(push_res.cmd, CarryPhase.PUSH)


def _compute_seat_cmd(
    own_pose: Pose2D,
    *,
    lateral_m: float,
    needs_lateral_center: bool,
    cfg: CarryConfig,
) -> CarryDecision:
    """Centers the cube laterally inside the scoop wings and advances to contact."""
    m_cfg = cfg.motion_cfg
    a_cfg = cfg.arena_cfg
    if abs(lateral_m) > DEFAULT_SCOOP_MAX_LATERAL_M:
        return CarryDecision(ZERO_VELOCITY_CMD, CarryPhase.SEAT, should_abort=True)

    if needs_lateral_center:
        strafe_cmd = pure_strafe(lateral_m, cfg.strafe_speed_mps)
        guarded_strafe = guard_arena_footprint(strafe_cmd, own_pose, config=a_cfg)
        if guarded_strafe != ZERO_VELOCITY_CMD:
            return CarryDecision(guarded_strafe, CarryPhase.SEAT)
        if abs(lateral_m) > SCOOP_CONTACT_MAX_LATERAL_M:
            return CarryDecision(ZERO_VELOCITY_CMD, CarryPhase.SEAT, should_abort=True)

    seat_cmd = pure_straight(m_cfg.push_speed_mps)
    if guard_arena_footprint(seat_cmd, own_pose, config=a_cfg) != ZERO_VELOCITY_CMD:
        return CarryDecision(seat_cmd, CarryPhase.SEAT)

    creep_cmd = pure_straight(m_cfg.push_speed_mps * FOOTPRINT_SLOW_MIN_SCALE)
    if guard_arena_footprint(creep_cmd, own_pose, config=a_cfg) == ZERO_VELOCITY_CMD:
        return CarryDecision(ZERO_VELOCITY_CMD, CarryPhase.SEAT, should_abort=True)

    return CarryDecision(creep_cmd, CarryPhase.SEAT)


def _choose_safe_pivot_delta(
    own_pose: Pose2D,
    *,
    err_rad: float,
    red_cubes_xy: tuple[Point2D, ...],
    peer_pose: Pose2D | None,
    arena_cfg: ArenaMapConfig,
) -> float | None:
    """Returns a collision-free rotation delta, checking long-way arc if >90 deg."""
    if can_pivot_safely(
        own_pose,
        red_cubes_xy=red_cubes_xy,
        peer_pose=peer_pose,
        turn_delta_rad=err_rad,
        config=arena_cfg,
    ):
        return err_rad
    if abs(err_rad) > QUARTER_TURN_RAD:
        alt_rad = err_rad - math.copysign(FULL_TURN_RAD, err_rad)
        if can_pivot_safely(
            own_pose,
            red_cubes_xy=red_cubes_xy,
            peer_pose=peer_pose,
            turn_delta_rad=alt_rad,
            config=arena_cfg,
        ):
            return alt_rad
    return None


def _cube_body_xy(own_pose: Pose2D, cube_xy: Point2D) -> Point2D:
    dx_m = cube_xy[0] - own_pose.x_m
    dy_m = cube_xy[1] - own_pose.y_m
    cos_t = math.cos(own_pose.theta_rad)
    sin_t = math.sin(own_pose.theta_rad)
    return (
        cos_t * dx_m + sin_t * dy_m,
        -sin_t * dx_m + cos_t * dy_m,
    )


def _pinched_wall_normal(
    own_pose: Pose2D,
    *,
    hazard_xy: Point2D,
    arena_cfg: ArenaMapConfig,
) -> Point2D:
    """Returns inward normal of walls within pivot margin that a hazard pushes toward."""
    pinch_req_m = arena_cfg.geometry.scoop_sweep_radius_m + 2.0 * arena_cfg.border_stop_m
    bx = 0.0
    by = 0.0
    if own_pose.x_m < pinch_req_m and hazard_xy[0] < -POINT_EPSILON_M:
        bx = 1.0
    elif own_pose.x_m > arena_cfg.width_m - pinch_req_m and hazard_xy[0] > POINT_EPSILON_M:
        bx = -1.0
    if own_pose.y_m < pinch_req_m and hazard_xy[1] < -POINT_EPSILON_M:
        by = 1.0
    elif own_pose.y_m > arena_cfg.height_m - pinch_req_m and hazard_xy[1] > POINT_EPSILON_M:
        by = -1.0
    b_norm = math.hypot(bx, by)
    if b_norm <= POINT_EPSILON_M:
        return (0.0, 0.0)
    return (bx / b_norm, by / b_norm)


def _pinch_tangent_escape(
    own_pose: Pose2D,
    *,
    hazard_xy: Point2D,
    wall_clear_m: float,
    arena_cfg: ArenaMapConfig,
) -> Point2D | None:
    """Returns wall-parallel escape along heading when pinched between wall and obstacle."""
    if wall_clear_m < arena_cfg.geometry.scoop_sweep_radius_m:
        return None
    h_norm = math.hypot(hazard_xy[0], hazard_xy[1])
    if h_norm <= POINT_EPSILON_M:
        return None
    bx, by = _pinched_wall_normal(own_pose, hazard_xy=hazard_xy, arena_cfg=arena_cfg)
    if bx == 0.0 and by == 0.0:
        return None
    hx, hy = hazard_xy[0] / h_norm, hazard_xy[1] / h_norm
    if bx * hx + by * hy >= PINCH_OPPOSE_DOT_THRESHOLD:
        return None
    perp_x, perp_y = -by, bx
    fwd_dot = math.cos(own_pose.theta_rad) * perp_x + math.sin(own_pose.theta_rad) * perp_y
    if abs(fwd_dot) <= POINT_EPSILON_M:
        return None
    sign = 1.0 if fwd_dot > 0.0 else -1.0
    tan_x, tan_y = perp_x * sign, perp_y * sign
    probe_x = own_pose.x_m + tan_x * arena_cfg.border_stop_m
    probe_y = own_pose.y_m + tan_y * arena_cfg.border_stop_m
    next_clear_m = min(
        probe_x,
        arena_cfg.width_m - probe_x,
        probe_y,
        arena_cfg.height_m - probe_y,
    )
    if next_clear_m < wall_clear_m - POINT_EPSILON_M:
        return None
    return (tan_x, tan_y)


def _pivot_escape_vector(
    own_pose: Pose2D,
    *,
    red_cubes_xy: tuple[Point2D, ...],
    peer_pose: Pose2D | None,
    arena_cfg: ArenaMapConfig,
) -> Point2D:
    """Computes an escape vector away from borders, red cubes, or peer blocking pivot."""
    border_x_m = 0.0
    border_y_m = 0.0
    border_req_m = arena_cfg.geometry.scoop_sweep_radius_m + arena_cfg.border_stop_m
    wall_clear_m = min(
        own_pose.x_m,
        arena_cfg.width_m - own_pose.x_m,
        own_pose.y_m,
        arena_cfg.height_m - own_pose.y_m,
    )
    if wall_clear_m < border_req_m:
        border_weight = (border_req_m - wall_clear_m) / max(
            arena_cfg.border_stop_m,
            POINT_EPSILON_M,
        )
        inward_x_m = ARENA_CENTER_X_M - own_pose.x_m
        inward_y_m = ARENA_CENTER_Y_M - own_pose.y_m
        inward_norm_m = math.hypot(inward_x_m, inward_y_m)
        if inward_norm_m > POINT_EPSILON_M:
            border_x_m = (inward_x_m / inward_norm_m) * border_weight
            border_y_m = (inward_y_m / inward_norm_m) * border_weight

    hazard_x_m = 0.0
    hazard_y_m = 0.0
    red_req_m = pivot_red_radius_m(arena_cfg)
    red_scale_m = max(arena_cfg.red_clearance_m, POINT_EPSILON_M)
    for rx, ry in red_cubes_xy:
        dx_m = own_pose.x_m - rx
        dy_m = own_pose.y_m - ry
        dist_m = math.hypot(dx_m, dy_m)
        if POINT_EPSILON_M < dist_m < red_req_m:
            red_weight = (red_req_m - dist_m) / red_scale_m
            hazard_x_m += (dx_m / dist_m) * red_weight
            hazard_y_m += (dy_m / dist_m) * red_weight

    if peer_pose is not None:
        dx_m = own_pose.x_m - peer_pose.x_m
        dy_m = own_pose.y_m - peer_pose.y_m
        dist_m = math.hypot(dx_m, dy_m)
        if POINT_EPSILON_M < dist_m < arena_cfg.peer_clearance_m:
            hazard_x_m += dx_m / dist_m
            hazard_y_m += dy_m / dist_m

    tangent = _pinch_tangent_escape(
        own_pose,
        hazard_xy=(hazard_x_m, hazard_y_m),
        wall_clear_m=wall_clear_m,
        arena_cfg=arena_cfg,
    )
    if tangent is not None:
        return tangent

    esc_x_m = border_x_m + hazard_x_m
    esc_y_m = border_y_m + hazard_y_m
    if math.hypot(esc_x_m, esc_y_m) > POINT_EPSILON_M:
        return (esc_x_m, esc_y_m)
    return (ARENA_CENTER_X_M - own_pose.x_m, ARENA_CENTER_Y_M - own_pose.y_m)


def _compute_border_unstick_cmd(
    own_pose: Pose2D,
    *,
    red_cubes_xy: tuple[Point2D, ...],
    peer_pose: Pose2D | None,
    arena_cfg: ArenaMapConfig,
    push_speed_mps: float,
    strafe_speed_mps: float,
    strafe_hold_vx_mps: float,
) -> VelocityCmd:
    escape_x_m, escape_y_m = _pivot_escape_vector(
        own_pose,
        red_cubes_xy=red_cubes_xy,
        peer_pose=peer_pose,
        arena_cfg=arena_cfg,
    )
    cos_t = math.cos(own_pose.theta_rad)
    sin_t = math.sin(own_pose.theta_rad)
    body_x = cos_t * escape_x_m + sin_t * escape_y_m
    body_y = -sin_t * escape_x_m + cos_t * escape_y_m
    vy_sign = body_y if abs(body_y) > POINT_EPSILON_M else 1.0
    strafe_primary = VelocityCmd(
        strafe_hold_vx_mps,
        math.copysign(strafe_speed_mps, vy_sign),
        0.0,
    )
    strafe_secondary = VelocityCmd(
        strafe_hold_vx_mps,
        -math.copysign(strafe_speed_mps, vy_sign),
        0.0,
    )
    straight_forward = pure_straight(push_speed_mps)
    bare_strafe_primary = VelocityCmd(0.0, strafe_primary.vy_mps, 0.0)
    bare_strafe_secondary = VelocityCmd(0.0, strafe_secondary.vy_mps, 0.0)
    candidates = (
        (
            straight_forward,
            strafe_primary,
            bare_strafe_primary,
            strafe_secondary,
            bare_strafe_secondary,
        )
        if body_x > abs(body_y) and body_x > POINT_EPSILON_M
        else (
            strafe_primary,
            bare_strafe_primary,
            straight_forward,
            strafe_secondary,
            bare_strafe_secondary,
        )
    )
    min_acceptable_mps = FOOTPRINT_UNSTICK_SPEED_MPS * FOOTPRINT_SLOW_MIN_SCALE
    fallback_cmd = candidates[0]
    best_speed_mps = 0.0
    for cand in candidates:
        guarded = guard_arena_footprint(cand, own_pose, config=arena_cfg)
        speed_mps = math.hypot(guarded.vx_mps, guarded.vy_mps)
        if speed_mps >= min_acceptable_mps:
            return guarded
        if speed_mps > best_speed_mps:
            best_speed_mps = speed_mps
            fallback_cmd = guarded
    return fallback_cmd
