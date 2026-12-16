"""Full-footprint border guard protecting forward, lateral, and pivot motion."""

import math

from fleet_v4_core.constants import (
    FOOTPRINT_BORDER_SLOW_M,
    FOOTPRINT_BORDER_STOP_M,
    FOOTPRINT_LOOKAHEAD_S,
    FOOTPRINT_SLOW_MIN_SCALE,
    FOOTPRINT_UNSTICK_SPEED_MPS,
    PIVOT_ARC_STEP_RAD,
    PIVOT_CLEARANCE_RADIUS_M,
    POINT_EPSILON_M,
    ROBOT_CHASSIS_LENGTH_M,
    ROBOT_CHASSIS_WIDTH_M,
    ROBOT_REAR_REACH_M,
    ROBOT_SCOOP_REACH_M,
)
from fleet_v4_core.math_utils import wrap_angle
from fleet_v4_core.types import (
    ZERO_VELOCITY_CMD,
    ArenaMapConfig,
    Point2D,
    Pose2D,
    VelocityCmd,
)
from fleet_v4_core.zone_rotation_guard import is_scoop_in_protected_zone


def robot_footprint_points(pose: Pose2D) -> tuple[Point2D, ...]:
    """Returns arena-frame (x_m, y_m) corners of the chassis and front scoop envelope.

    Args:
        pose: Robot center pose in the arena frame (meters, radians).

    Returns:
        Tuple of 7 boundary points covering rear corners, body corners, and scoop tips.
    """
    half_width_m = ROBOT_CHASSIS_WIDTH_M / 2.0
    front_body_x_m = ROBOT_CHASSIS_LENGTH_M - ROBOT_REAR_REACH_M
    body_points = (
        (-ROBOT_REAR_REACH_M, half_width_m),
        (-ROBOT_REAR_REACH_M, -half_width_m),
        (front_body_x_m, half_width_m),
        (front_body_x_m, -half_width_m),
        (ROBOT_SCOOP_REACH_M, half_width_m),
        (ROBOT_SCOOP_REACH_M, 0.0),
        (ROBOT_SCOOP_REACH_M, -half_width_m),
    )
    cos_t = math.cos(pose.theta_rad)
    sin_t = math.sin(pose.theta_rad)
    return tuple(
        (
            pose.x_m + bx * cos_t - by * sin_t,
            pose.y_m + bx * sin_t + by * cos_t,
        )
        for bx, by in body_points
    )


def min_border_gap_m(
    pose: Pose2D,
    *,
    config: ArenaMapConfig | None = None,
) -> float:
    """Returns the minimum signed distance (meters) from the robot footprint to the tape.

    Negative values indicate that at least one corner or scoop tip lies outside the
    inner tape boundary. The right border is omitted for footprint points inside the
    delivery notch opening when the robot center is aligned with the entry corridor.

    Args:
        pose: Robot center pose in the arena frame (meters, radians).
        config: Arena and delivery zone bounds in the arena frame (meters).

    Returns:
        Signed minimum clearance in meters across all footprint points.
    """
    cfg = config or ArenaMapConfig()
    is_center_in_entry_y = cfg.zone_entry_min_y_m <= pose.y_m <= cfg.zone_entry_max_y_m
    return min(
        _point_border_gap_m(
            px,
            py,
            is_center_in_entry_y=is_center_in_entry_y,
            config=cfg,
        )
        for px, py in robot_footprint_points(pose)
    )


def can_pivot_safely(
    pose: Pose2D,
    *,
    red_cubes_xy: tuple[Point2D, ...] = (),
    peer_pose: Pose2D | None = None,
    turn_delta_rad: float | None = None,
    config: ArenaMapConfig | None = None,
) -> bool:
    """Returns True when pivoting at pose stays inside bounds and clear of hazards.

    When ``turn_delta_rad`` is ``None``, checks a full 360-degree clearance circle.
    When ``turn_delta_rad`` is provided, samples the actual swept rotation arc so an
    adjacent obstacle behind the turn direction does not falsely block a safe pivot.

    Args:
        pose: Candidate robot center pose in the arena frame (meters, radians).
        red_cubes_xy: Red obstacle cube coordinates in the arena frame (meters).
        peer_pose: Peer robot pose in the arena frame, or ``None``.
        turn_delta_rad: Signed target yaw rotation in radians, or ``None`` for full 360.
        config: Arena bounds and obstacle clearance radii (meters).

    Returns:
        True if pivoting stays inside the border tape, outside Perry's protected
        zone, and clear of red cubes and the peer robot.
    """
    cfg = config or ArenaMapConfig()
    if is_scoop_in_protected_zone(pose, config=cfg):
        return False

    if peer_pose is not None:
        if math.hypot(pose.x_m - peer_pose.x_m, pose.y_m - peer_pose.y_m) < cfg.peer_clearance_m:
            return False

    if turn_delta_rad is not None:
        return _is_arc_pivot_clear(
            pose,
            turn_delta_rad=turn_delta_rad,
            red_cubes_xy=red_cubes_xy,
            config=cfg,
        )

    border_req_m = PIVOT_CLEARANCE_RADIUS_M + FOOTPRINT_BORDER_STOP_M
    is_border_ok = (
        pose.x_m >= border_req_m
        and pose.x_m <= cfg.width_m - border_req_m
        and pose.y_m >= border_req_m
        and pose.y_m <= cfg.height_m - border_req_m
    )
    if not is_border_ok:
        return False

    red_req_m = PIVOT_CLEARANCE_RADIUS_M + cfg.red_clearance_m
    return not any(
        math.hypot(pose.x_m - rx, pose.y_m - ry) < red_req_m
        for rx, ry in red_cubes_xy
    )


def _is_arc_pivot_clear(
    pose: Pose2D,
    *,
    turn_delta_rad: float,
    red_cubes_xy: tuple[Point2D, ...],
    config: ArenaMapConfig,
) -> bool:
    """Returns True when every sampled angle along ``turn_delta_rad`` is border and red clear."""
    steps = max(1, math.ceil(abs(turn_delta_rad) / PIVOT_ARC_STEP_RAD))
    for step_idx in range(1, steps + 1):
        frac = step_idx / steps
        sample_pose = Pose2D(
            pose.x_m,
            pose.y_m,
            wrap_angle(pose.theta_rad + turn_delta_rad * frac),
        )
        if is_scoop_in_protected_zone(sample_pose, config=config):
            return False
        if min_border_gap_m(sample_pose, config=config) < FOOTPRINT_BORDER_STOP_M:
            return False
        if _is_footprint_near_red(
            sample_pose,
            red_cubes_xy=red_cubes_xy,
            red_clearance_m=config.red_clearance_m,
        ):
            return False
    return True


def _is_footprint_near_red(
    pose: Pose2D,
    *,
    red_cubes_xy: tuple[Point2D, ...],
    red_clearance_m: float,
) -> bool:
    """Returns True if robot center or any footprint corner enters red cube clearance."""
    for rx, ry in red_cubes_xy:
        if math.hypot(pose.x_m - rx, pose.y_m - ry) < red_clearance_m:
            return True
        for px, py in robot_footprint_points(pose):
            if math.hypot(px - rx, py - ry) < red_clearance_m:
                return True
    return False


def guard_arena_footprint(
    cmd: VelocityCmd,
    own_pose: Pose2D | None,
    *,
    config: ArenaMapConfig | None = None,
) -> VelocityCmd:
    """Scales or blocks velocity axes whose predicted footprint exits the arena tape.

    Args:
        cmd: Body-frame velocity command (m/s, rad/s).
        own_pose: Robot center pose in the arena frame, or ``None`` if unavailable.
        config: Arena dimensions and notch bounds (meters).

    Returns:
        Safe body-frame VelocityCmd preserving components that stay clear or move inward.
    """
    if own_pose is None or cmd == ZERO_VELOCITY_CMD:
        return cmd

    cfg = config or ArenaMapConfig()
    curr_gap_m = min_border_gap_m(own_pose, config=cfg)
    next_gap_m = min_border_gap_m(
        _predict_pose(own_pose, cmd, FOOTPRINT_LOOKAHEAD_S),
        config=cfg,
    )
    if next_gap_m >= curr_gap_m or next_gap_m >= FOOTPRINT_BORDER_SLOW_M:
        return cmd

    if next_gap_m >= FOOTPRINT_BORDER_STOP_M:
        is_pure_turn = (
            abs(cmd.vx_mps) <= POINT_EPSILON_M
            and abs(cmd.vy_mps) <= POINT_EPSILON_M
        )
        if is_pure_turn:
            return cmd
        span_m = FOOTPRINT_BORDER_SLOW_M - FOOTPRINT_BORDER_STOP_M
        if span_m <= 0.0:
            return _filter_worsening_axes(cmd, own_pose, curr_gap_m=curr_gap_m, config=cfg)
        raw_scale = (next_gap_m - FOOTPRINT_BORDER_STOP_M) / span_m
        scale = FOOTPRINT_SLOW_MIN_SCALE + (1.0 - FOOTPRINT_SLOW_MIN_SCALE) * raw_scale
        return VelocityCmd(
            cmd.vx_mps * scale,
            cmd.vy_mps * scale,
            cmd.wz_radps * scale,
        )

    return _filter_worsening_axes(cmd, own_pose, curr_gap_m=curr_gap_m, config=cfg)


def _filter_worsening_axes(
    cmd: VelocityCmd,
    own_pose: Pose2D,
    *,
    curr_gap_m: float,
    config: ArenaMapConfig,
) -> VelocityCmd:
    min_safe_gap_m = min(curr_gap_m, FOOTPRINT_BORDER_STOP_M)
    vx_mps = (
        cmd.vx_mps
        if abs(cmd.vx_mps) > POINT_EPSILON_M
        and _axis_gap_m(own_pose, VelocityCmd(cmd.vx_mps, 0.0, 0.0), config=config)
        >= min_safe_gap_m
        else 0.0
    )
    vy_mps = (
        cmd.vy_mps
        if abs(cmd.vy_mps) > POINT_EPSILON_M
        and _axis_gap_m(own_pose, VelocityCmd(0.0, cmd.vy_mps, 0.0), config=config)
        >= min_safe_gap_m
        else 0.0
    )
    wz_radps = (
        cmd.wz_radps
        if abs(cmd.wz_radps) > POINT_EPSILON_M
        and _axis_gap_m(own_pose, VelocityCmd(0.0, 0.0, cmd.wz_radps), config=config)
        >= min_safe_gap_m
        else 0.0
    )
    filtered = VelocityCmd(vx_mps, vy_mps, wz_radps)
    if (
        filtered != ZERO_VELOCITY_CMD
        and _axis_gap_m(own_pose, filtered, config=config) >= min_safe_gap_m
    ):
        return filtered

    candidates = tuple(
        cand
        for cand in (
            VelocityCmd(vx_mps, 0.0, 0.0),
            VelocityCmd(0.0, vy_mps, 0.0),
            VelocityCmd(0.0, 0.0, wz_radps),
        )
        if cand != ZERO_VELOCITY_CMD
    )
    if candidates:
        best = max(
            candidates,
            key=lambda candidate: _axis_gap_m(own_pose, candidate, config=config),
        )
        if _axis_gap_m(own_pose, best, config=config) >= min_safe_gap_m:
            return best

    is_pure_turn = (
        abs(cmd.vx_mps) <= POINT_EPSILON_M
        and abs(cmd.vy_mps) <= POINT_EPSILON_M
        and abs(cmd.wz_radps) > POINT_EPSILON_M
    )
    if is_pure_turn:
        return _inward_unstick_cmd(own_pose, curr_gap_m=curr_gap_m, config=config)

    return ZERO_VELOCITY_CMD


def _inward_unstick_cmd(
    own_pose: Pose2D,
    *,
    curr_gap_m: float,
    config: ArenaMapConfig,
) -> VelocityCmd:
    step_candidates = (
        VelocityCmd(FOOTPRINT_UNSTICK_SPEED_MPS, 0.0, 0.0),
        VelocityCmd(-FOOTPRINT_UNSTICK_SPEED_MPS, 0.0, 0.0),
        VelocityCmd(0.0, FOOTPRINT_UNSTICK_SPEED_MPS, 0.0),
        VelocityCmd(0.0, -FOOTPRINT_UNSTICK_SPEED_MPS, 0.0),
    )
    best_cmd = max(
        step_candidates,
        key=lambda cand: _axis_gap_m(own_pose, cand, config=config),
    )
    if _axis_gap_m(own_pose, best_cmd, config=config) > curr_gap_m:
        return best_cmd
    return ZERO_VELOCITY_CMD


def _axis_gap_m(
    own_pose: Pose2D,
    cmd: VelocityCmd,
    *,
    config: ArenaMapConfig,
) -> float:
    return min_border_gap_m(
        _predict_pose(own_pose, cmd, FOOTPRINT_LOOKAHEAD_S),
        config=config,
    )


def _predict_pose(pose: Pose2D, cmd: VelocityCmd, dt_s: float) -> Pose2D:
    cos_t = math.cos(pose.theta_rad)
    sin_t = math.sin(pose.theta_rad)
    next_x_m = pose.x_m + (cmd.vx_mps * cos_t - cmd.vy_mps * sin_t) * dt_s
    next_y_m = pose.y_m + (cmd.vx_mps * sin_t + cmd.vy_mps * cos_t) * dt_s
    next_theta_rad = wrap_angle(pose.theta_rad + cmd.wz_radps * dt_s)
    return Pose2D(next_x_m, next_y_m, next_theta_rad)


def _point_border_gap_m(
    px: float,
    py: float,
    *,
    is_center_in_entry_y: bool,
    config: ArenaMapConfig,
) -> float:
    gaps = [
        px,
        py,
        config.height_m - py,
    ]
    if not is_center_in_entry_y:
        gaps.append(config.width_m - px)
    return min(gaps)
