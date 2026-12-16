"""Star-motion primitives and cube-guided push steering for mecanum collectors.

Implements Ferb-Recolector's star-motion discipline: never mix translation and
rotation during approach on encoderless TT mecanum wheels, apply exit hysteresis
during alignment, and enforce a minimum speed floor so wheels never stall.
"""

import math
from dataclasses import dataclass

from fleet_v4_core.constants import (
    DEFAULT_DIAGONAL_HEADING_TOL_RAD,
    DEFAULT_DIAGONAL_LATERAL_MIN_M,
    DEFAULT_DIAGONAL_MAX_DIST_M,
    DEFAULT_DIAGONAL_SPEED_MPS,
    DEFAULT_POS_TOLERANCE_M,
    DEFAULT_PUSH_CTE_GAIN_RAD_PER_M,
    DEFAULT_PUSH_KP_ANGULAR,
    DEFAULT_PUSH_MAX_ANGULAR_RADPS,
    DEFAULT_PUSH_MAX_CROSS_TRACK_M,
    DEFAULT_PUSH_MAX_CTE_CORR_RAD,
    DEFAULT_PUSH_SPEED_MPS,
    DEFAULT_STAR_ALIGN_EXIT_FRACTION,
    DEFAULT_STAR_ALIGN_TOL_RAD,
    DEFAULT_STAR_CLOSE_ALIGN_DIST_M,
    DEFAULT_STAR_CLOSE_ALIGN_FACTOR,
    DEFAULT_STAR_FORWARD_MPS,
    DEFAULT_STAR_MIN_LINEAR_MPS,
    DEFAULT_STAR_MIN_SLOW_SPAN_M,
    DEFAULT_STAR_MIN_TURN_RADPS,
    DEFAULT_STAR_SLOW_DIST_M,
    DEFAULT_STAR_STRAFE_ALIGN_DIST_M,
    DEFAULT_STAR_STRAFE_MPS,
    DEFAULT_STAR_STRAFE_TOL_M,
    DEFAULT_STAR_STRAIGHT_KP_ANGULAR,
    DEFAULT_STAR_STRAIGHT_MAX_WZ_RADPS,
    DEFAULT_STAR_TURN_KP,
    DEFAULT_STAR_TURN_RADPS,
    POINT_EPSILON_M,
    QUARTER_TURN_RAD,
    STRAIGHT_HEADING_DEADBAND_RAD,
    StarMotionPhase,
)
from fleet_v4_core.math_utils import (
    clamp,
    wrap_angle,
)
from fleet_v4_core.types import (
    ZERO_VELOCITY_CMD,
    Point2D,
    Pose2D,
    VelocityCmd,
)


@dataclass(frozen=True)
class MotionConfig:
    """Speeds, alignment tolerances, hysteresis, and push-steering parameters."""

    forward_speed_mps: float = DEFAULT_STAR_FORWARD_MPS
    min_linear_mps: float = DEFAULT_STAR_MIN_LINEAR_MPS
    strafe_speed_mps: float = DEFAULT_STAR_STRAFE_MPS
    turn_speed_radps: float = DEFAULT_STAR_TURN_RADPS
    min_turn_speed_radps: float = DEFAULT_STAR_MIN_TURN_RADPS
    turn_kp: float = DEFAULT_STAR_TURN_KP
    straight_kp_angular: float = DEFAULT_STAR_STRAIGHT_KP_ANGULAR
    straight_max_wz_radps: float = DEFAULT_STAR_STRAIGHT_MAX_WZ_RADPS
    slow_down_distance_m: float = DEFAULT_STAR_SLOW_DIST_M
    min_slow_span_m: float = DEFAULT_STAR_MIN_SLOW_SPAN_M
    pos_tolerance_m: float = DEFAULT_POS_TOLERANCE_M
    align_tolerance_rad: float = DEFAULT_STAR_ALIGN_TOL_RAD
    align_exit_fraction: float = DEFAULT_STAR_ALIGN_EXIT_FRACTION
    close_align_distance_m: float = DEFAULT_STAR_CLOSE_ALIGN_DIST_M
    close_align_factor: float = DEFAULT_STAR_CLOSE_ALIGN_FACTOR
    strafe_align_distance_m: float = DEFAULT_STAR_STRAFE_ALIGN_DIST_M
    strafe_lateral_tolerance_m: float = DEFAULT_STAR_STRAFE_TOL_M
    diagonal_speed_mps: float = DEFAULT_DIAGONAL_SPEED_MPS
    diagonal_max_dist_m: float = DEFAULT_DIAGONAL_MAX_DIST_M
    diagonal_heading_tol_rad: float = DEFAULT_DIAGONAL_HEADING_TOL_RAD
    push_speed_mps: float = DEFAULT_PUSH_SPEED_MPS
    push_kp_angular: float = DEFAULT_PUSH_KP_ANGULAR
    push_max_angular_radps: float = DEFAULT_PUSH_MAX_ANGULAR_RADPS
    push_cte_gain_rad_per_m: float = DEFAULT_PUSH_CTE_GAIN_RAD_PER_M
    push_max_cte_corr_rad: float = DEFAULT_PUSH_MAX_CTE_CORR_RAD
    push_max_cross_track_m: float = DEFAULT_PUSH_MAX_CROSS_TRACK_M


@dataclass(frozen=True)
class PushTrimResult:
    """Command and cross-track diagnostics for one cube-guided push tick."""

    cmd: VelocityCmd
    cross_track_error_m: float
    should_abort: bool


def pure_turn(direction_sign: float, speed_radps: float) -> VelocityCmd:
    """Returns a pure in-place rotation command (0, 0, wz)."""
    if abs(direction_sign) <= POINT_EPSILON_M or speed_radps <= 0.0:
        return ZERO_VELOCITY_CMD

    return VelocityCmd(0.0, 0.0, math.copysign(speed_radps, direction_sign))


def pure_strafe(direction_sign: float, speed_mps: float) -> VelocityCmd:
    """Returns a pure lateral strafe command (0, vy, 0) in REP 103 (+vy is left)."""
    if abs(direction_sign) <= POINT_EPSILON_M or speed_mps <= 0.0:
        return ZERO_VELOCITY_CMD

    return VelocityCmd(0.0, math.copysign(speed_mps, direction_sign), 0.0)


def pure_straight(speed_mps: float) -> VelocityCmd:
    """Returns a pure longitudinal command (vx, 0, 0) in REP 103 (+vx is forward)."""
    if abs(speed_mps) <= POINT_EPSILON_M:
        return ZERO_VELOCITY_CMD

    return VelocityCmd(speed_mps, 0.0, 0.0)


def pure_diagonal(
    vx_body_m: float,
    vy_body_m: float,
    speed_mps: float,
) -> VelocityCmd:
    """Returns a pure translational mecanum command (vx, vy, 0) without rotation."""
    norm_m = math.hypot(vx_body_m, vy_body_m)
    if norm_m <= POINT_EPSILON_M or speed_mps <= 0.0:
        return ZERO_VELOCITY_CMD

    return VelocityCmd(
        speed_mps * (vx_body_m / norm_m),
        speed_mps * (vy_body_m / norm_m),
        0.0,
    )


def compute_star_step(
    current: Pose2D,
    target_xy: Point2D,
    *,
    active_phase: StarMotionPhase = StarMotionPhase.STOP,
    allow_strafe_align: bool = False,
    final_heading_rad: float | None = None,
    config: MotionConfig | None = None,
) -> tuple[VelocityCmd, StarMotionPhase]:
    """Computes one discrete star-motion step toward target_xy without mixing axes."""
    cfg = config or MotionConfig()
    dx_m = target_xy[0] - current.x_m
    dy_m = target_xy[1] - current.y_m
    dist_m = math.hypot(dx_m, dy_m)

    if dist_m <= cfg.pos_tolerance_m:
        return _arrival_heading_step(
            current.theta_rad,
            final_heading_rad,
            active_phase=active_phase,
            config=cfg,
        )

    bearing_rad = wrap_angle(math.atan2(dy_m, dx_m) - current.theta_rad)
    cos_t = math.cos(current.theta_rad)
    sin_t = math.sin(current.theta_rad)
    ex_body_m = cos_t * dx_m + sin_t * dy_m
    ey_body_m = -sin_t * dx_m + cos_t * dy_m

    can_strafe_center = (
        allow_strafe_align
        and 0.0 < ex_body_m <= cfg.strafe_align_distance_m
        and abs(bearing_rad) <= QUARTER_TURN_RAD
    )
    if can_strafe_center:
        lat_tol_m = cfg.strafe_lateral_tolerance_m
        if active_phase == StarMotionPhase.STRAFE:
            lat_tol_m *= cfg.align_exit_fraction
        if abs(ey_body_m) > lat_tol_m:
            return pure_strafe(ey_body_m, cfg.strafe_speed_mps), StarMotionPhase.STRAFE

    can_mecanum_translate = (
        final_heading_rad is not None
        and dist_m <= cfg.diagonal_max_dist_m
        and abs(wrap_angle(final_heading_rad - current.theta_rad)) <= cfg.diagonal_heading_tol_rad
    )
    if can_mecanum_translate:
        if (
            abs(ex_body_m) <= cfg.pos_tolerance_m
            and abs(ey_body_m) > cfg.strafe_lateral_tolerance_m
        ):
            return pure_strafe(ey_body_m, cfg.strafe_speed_mps), StarMotionPhase.STRAFE
        if ex_body_m >= 0.0 and abs(ey_body_m) > DEFAULT_DIAGONAL_LATERAL_MIN_M:
            diag_speed_mps = min(cfg.diagonal_speed_mps, _linear_approach_speed(dist_m, cfg))
            return (
                pure_diagonal(ex_body_m, ey_body_m, diag_speed_mps),
                StarMotionPhase.DIAGONAL,
            )

    tol_rad = _effective_align_tolerance(
        dist_m,
        active_phase=active_phase,
        allow_strafe_align=allow_strafe_align,
        config=cfg,
    )
    if abs(bearing_rad) > tol_rad:
        return (
            pure_turn(bearing_rad, _proportional_turn_speed(bearing_rad, cfg)),
            StarMotionPhase.TURN,
        )

    wz_radps = (
        0.0
        if abs(bearing_rad) <= STRAIGHT_HEADING_DEADBAND_RAD
        else clamp(
            cfg.straight_kp_angular * bearing_rad,
            -cfg.straight_max_wz_radps,
            cfg.straight_max_wz_radps,
        )
    )
    return (
        VelocityCmd(_linear_approach_speed(dist_m, cfg), 0.0, wz_radps),
        StarMotionPhase.STRAIGHT,
    )


def compute_cube_guided_push(
    robot_pose: Pose2D,
    cube_xy: Point2D,
    goal_xy: Point2D,
    *,
    line_start_xy: Point2D | None = None,
    config: MotionConfig | None = None,
) -> PushTrimResult:
    """Steers an active push by the cube's cross-track error to the goal line."""
    cfg = config or MotionConfig()
    origin_xy = line_start_xy or (robot_pose.x_m, robot_pose.y_m)
    signed_cte_m = _signed_cross_track_error(cube_xy, origin_xy, goal_xy)
    abs_cte_m = abs(signed_cte_m)
    if abs_cte_m > cfg.push_max_cross_track_m:
        return PushTrimResult(
            cmd=ZERO_VELOCITY_CMD,
            cross_track_error_m=abs_cte_m,
            should_abort=True,
        )

    line_heading_rad = math.atan2(goal_xy[1] - cube_xy[1], goal_xy[0] - cube_xy[0])
    cte_trim_rad = clamp(
        -cfg.push_cte_gain_rad_per_m * signed_cte_m,
        -cfg.push_max_cte_corr_rad,
        cfg.push_max_cte_corr_rad,
    )
    desired_heading_rad = wrap_angle(line_heading_rad + cte_trim_rad)
    heading_err_rad = wrap_angle(desired_heading_rad - robot_pose.theta_rad)
    wz_radps = clamp(
        cfg.push_kp_angular * heading_err_rad,
        -cfg.push_max_angular_radps,
        cfg.push_max_angular_radps,
    )
    return PushTrimResult(
        cmd=VelocityCmd(cfg.push_speed_mps, 0.0, wz_radps),
        cross_track_error_m=abs_cte_m,
        should_abort=False,
    )


class StarMotionController:
    """Stateful star-motion controller remembering the active phase for hysteresis."""

    def __init__(self, config: MotionConfig | None = None) -> None:
        """Initializes in the STOP phase."""
        self._config = config or MotionConfig()
        self._phase: StarMotionPhase = StarMotionPhase.STOP

    @property
    def phase(self) -> StarMotionPhase:
        """Returns the current star-motion phase."""
        return self._phase

    def reset(self) -> None:
        """Resets hysteresis phase memory back to STOP."""
        self._phase = StarMotionPhase.STOP

    def step(
        self,
        current: Pose2D,
        target_xy: Point2D,
        *,
        allow_strafe_align: bool = False,
        final_heading_rad: float | None = None,
    ) -> VelocityCmd:
        """Computes the next single-axis star-motion VelocityCmd."""
        cmd, self._phase = compute_star_step(
            current,
            target_xy,
            active_phase=self._phase,
            allow_strafe_align=allow_strafe_align,
            final_heading_rad=final_heading_rad,
            config=self._config,
        )
        return cmd


def _arrival_heading_step(
    current_theta_rad: float,
    final_heading_rad: float | None,
    *,
    active_phase: StarMotionPhase,
    config: MotionConfig,
) -> tuple[VelocityCmd, StarMotionPhase]:
    """Settles into final_heading_rad after reaching target position."""
    if final_heading_rad is None:
        return ZERO_VELOCITY_CMD, StarMotionPhase.STOP

    heading_err_rad = wrap_angle(final_heading_rad - current_theta_rad)
    tol_rad = config.align_tolerance_rad
    if active_phase == StarMotionPhase.TURN:
        tol_rad *= config.align_exit_fraction
    if abs(heading_err_rad) > tol_rad:
        return (
            pure_turn(heading_err_rad, _proportional_turn_speed(heading_err_rad, config)),
            StarMotionPhase.TURN,
        )

    return ZERO_VELOCITY_CMD, StarMotionPhase.STOP


def _proportional_turn_speed(err_rad: float, config: MotionConfig) -> float:
    """Scales turn speed smoothly with error while keeping a TT-motor stall floor."""
    scaled = abs(err_rad) * config.turn_kp
    floor = min(config.min_turn_speed_radps, config.turn_speed_radps)
    return clamp(scaled, floor, config.turn_speed_radps)


def _effective_align_tolerance(
    dist_m: float,
    *,
    active_phase: StarMotionPhase,
    allow_strafe_align: bool,
    config: MotionConfig,
) -> float:
    """Computes bearing tolerance with close-range widening and exit hysteresis."""
    tol_rad = config.align_tolerance_rad
    if not allow_strafe_align and dist_m <= config.close_align_distance_m:
        tol_rad *= config.close_align_factor
    if active_phase in (StarMotionPhase.TURN, StarMotionPhase.STRAFE):
        tol_rad *= config.align_exit_fraction
    return tol_rad


def _linear_approach_speed(dist_m: float, config: MotionConfig) -> float:
    """Computes forward speed ramped above min_linear_mps so TT motors never stall."""
    effective_min = min(config.min_linear_mps, config.forward_speed_mps)
    span_m = max(config.min_slow_span_m, config.slow_down_distance_m - config.pos_tolerance_m)
    ratio = clamp((dist_m - config.pos_tolerance_m) / span_m, 0.0, 1.0)
    return effective_min + ratio * (config.forward_speed_mps - effective_min)


def _signed_cross_track_error(
    point_xy: Point2D,
    start_xy: Point2D,
    end_xy: Point2D,
) -> float:
    """Returns signed perpendicular distance (m) of point_xy left of start->end."""
    lx_m = end_xy[0] - start_xy[0]
    ly_m = end_xy[1] - start_xy[1]
    length_m = math.hypot(lx_m, ly_m)
    if length_m <= POINT_EPSILON_M:
        return 0.0

    px_m = point_xy[0] - start_xy[0]
    py_m = point_xy[1] - start_xy[1]
    return (lx_m * py_m - ly_m * px_m) / length_m
