"""Full-footprint border and red cube guards for forward, lateral, and pivot motion."""

import math

from fleet_v4_core.constants import (
    CUBE_SIZE_M,
    FOOTPRINT_BORDER_SLOW_M,
    FOOTPRINT_LOOKAHEAD_S,
    FOOTPRINT_SLOW_MIN_SCALE,
    FOOTPRINT_UNSTICK_SPEED_MPS,
    PIVOT_ARC_STEP_RAD,
    POINT_EPSILON_M,
    RED_FOOTPRINT_LOOKAHEAD_S,
    RED_FOOTPRINT_STOP_GAP_M,
)
from fleet_v4_core.math_utils import wrap_angle
from fleet_v4_core.robot_geometry import (
    MODEL_GEOMETRY,
    RobotGeometry,
)
from fleet_v4_core.types import (
    ZERO_VELOCITY_CMD,
    ArenaMapConfig,
    Point2D,
    Pose2D,
    VelocityCmd,
)
from fleet_v4_core.zone_rotation_guard import is_scoop_in_protected_zone


def robot_footprint_points(
    pose: Pose2D,
    *,
    geometry: RobotGeometry = MODEL_GEOMETRY,
) -> tuple[Point2D, ...]:
    """Returns arena-frame (x_m, y_m) corners of the chassis and front scoop envelope.

    Args:
        pose: Robot center pose in the arena frame (meters, radians).
        geometry: Body and scoop dimensions of the robot.

    Returns:
        Tuple of 7 boundary points covering rear corners, body corners, and scoop tips.
    """
    half_width_m = geometry.body_width_m / 2.0
    scoop_half_width_m = geometry.scoop_width_m / 2.0
    body_points = (
        (-geometry.rear_reach_m, half_width_m),
        (-geometry.rear_reach_m, -half_width_m),
        (geometry.body_front_x_m, half_width_m),
        (geometry.body_front_x_m, -half_width_m),
        (geometry.scoop_tip_x_m, scoop_half_width_m),
        (geometry.scoop_tip_x_m, 0.0),
        (geometry.scoop_tip_x_m, -scoop_half_width_m),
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
    allow_delivery_corridor: bool = False,
) -> float:
    """Returns the minimum signed distance (meters) from the robot footprint to the tape.

    Negative values indicate that at least one corner or scoop tip lies outside the
    inner tape boundary. The right border is omitted for footprint points inside the
    delivery notch opening when the robot center is aligned with the entry corridor, or
    for points inside the wider delivery corridor when ``allow_delivery_corridor`` is True.

    Args:
        pose: Robot center pose in the arena frame (meters, radians).
        config: Arena and delivery zone bounds in the arena frame (meters).
        allow_delivery_corridor: When True, opens the full delivery y-band on the right
            edge for active zone entry.

    Returns:
        Signed minimum clearance in meters across all footprint points.
    """
    cfg = config or ArenaMapConfig()
    is_center_in_entry_y = (
        (cfg.zone_min_y_m <= pose.y_m <= cfg.zone_max_y_m)
        if allow_delivery_corridor
        else (cfg.zone_entry_min_y_m <= pose.y_m <= cfg.zone_entry_max_y_m)
    )
    return min(
        _point_border_gap_m(
            px,
            py,
            is_center_in_entry_y=is_center_in_entry_y,
            allow_delivery_corridor=allow_delivery_corridor,
            config=cfg,
        )
        for px, py in robot_footprint_points(pose, geometry=cfg.geometry)
    )


def red_footprint_gap_m(
    pose: Pose2D,
    red_cubes_xy: tuple[Point2D, ...],
    *,
    geometry: RobotGeometry = MODEL_GEOMETRY,
) -> float:
    """Returns the smallest gap between the robot outline and a red cube face.

    The space between the scoop wings counts as part of the outline, because a red cube that
    enters it ends up being pushed.

    Args:
        pose: Robot pose in the arena frame (meters, radians).
        red_cubes_xy: Red cube centers in the arena frame (meters).
        geometry: Body and scoop dimensions of the robot.

    Returns:
        Gap in meters, negative on contact, or infinity without red cubes.
    """
    cos_t = math.cos(pose.theta_rad)
    sin_t = math.sin(pose.theta_rad)
    front_x_m = geometry.body_front_x_m
    gap_m = math.inf
    for red_x_m, red_y_m in red_cubes_xy:
        dx_m = red_x_m - pose.x_m
        dy_m = red_y_m - pose.y_m
        ahead_m = cos_t * dx_m + sin_t * dy_m
        lateral_m = abs(-sin_t * dx_m + cos_t * dy_m)
        # The body front is shared by both rectangles, so a cube inside one of them cannot leave
        # through it: driving on with a red cube in the scoop must not look like an exit.
        is_past_front = ahead_m > front_x_m
        body_gap_m = _rectangle_distance_m(
            ahead_m - front_x_m if is_past_front else -geometry.rear_reach_m - ahead_m,
            lateral_m - geometry.body_width_m / 2.0,
        )
        scoop_gap_m = _rectangle_distance_m(
            ahead_m - geometry.scoop_tip_x_m if is_past_front else front_x_m - ahead_m,
            lateral_m - geometry.scoop_width_m / 2.0,
        )
        gap_m = min(gap_m, body_gap_m, scoop_gap_m)
    return gap_m - CUBE_SIZE_M / 2.0


def _rectangle_distance_m(outside_x_m: float, outside_y_m: float) -> float:
    """Returns the signed distance to a rectangle from the signed excess along each axis."""
    if outside_x_m <= 0.0 and outside_y_m <= 0.0:
        return max(outside_x_m, outside_y_m)
    return math.hypot(
        max(outside_x_m, 0.0),
        max(outside_y_m, 0.0),
    )


def _is_inside_scoop(
    pose: Pose2D,
    cube_xy: Point2D,
    *,
    geometry: RobotGeometry,
) -> bool:
    """Returns True when a cube center lies between the scoop wings."""
    dx_m = cube_xy[0] - pose.x_m
    dy_m = cube_xy[1] - pose.y_m
    ahead_m = math.cos(pose.theta_rad) * dx_m + math.sin(pose.theta_rad) * dy_m
    left_m = -math.sin(pose.theta_rad) * dx_m + math.cos(pose.theta_rad) * dy_m
    is_between_wings = abs(left_m) < geometry.scoop_width_m / 2.0
    return is_between_wings and geometry.body_front_x_m < ahead_m < geometry.scoop_tip_x_m


def guard_red_footprint(
    cmd: VelocityCmd,
    own_pose: Pose2D | None,
    *,
    red_cubes_xy: tuple[Point2D, ...],
    geometry: RobotGeometry = MODEL_GEOMETRY,
) -> VelocityCmd:
    """Drops the velocity axes that would push the robot outline into a red cube.

    A red cube already inside the scoop only blocks driving forward: turning, strafing, or backing
    up sets it aside, which is all that rare case needs.

    Args:
        cmd: Body-frame velocity command (m/s, rad/s).
        own_pose: Robot pose in the arena frame, or ``None`` if unavailable.
        red_cubes_xy: Red cube centers in the arena frame (meters).
        geometry: Body and scoop dimensions of the robot.

    Returns:
        The command unchanged when it keeps the gap or widens it, the best single-axis part of
        it that does, or zero velocity when every axis closes in on the cube.
    """
    if own_pose is None or not red_cubes_xy or cmd == ZERO_VELOCITY_CMD:
        return cmd

    free_cubes_xy = tuple(
        red_xy
        for red_xy in red_cubes_xy
        if not _is_inside_scoop(own_pose, red_xy, geometry=geometry)
    )
    is_holding_red = len(free_cubes_xy) < len(red_cubes_xy)
    if is_holding_red and cmd.vx_mps > 0.0:
        cmd = VelocityCmd(0.0, cmd.vy_mps, cmd.wz_radps)
    if not free_cubes_xy or cmd == ZERO_VELOCITY_CMD:
        return cmd
    red_cubes_xy = free_cubes_xy

    min_gap_m = min(
        RED_FOOTPRINT_STOP_GAP_M,
        red_footprint_gap_m(own_pose, red_cubes_xy, geometry=geometry),
    )

    def predict_gap_m(candidate: VelocityCmd) -> float:
        return red_footprint_gap_m(
            predict_pose_after(own_pose, candidate, RED_FOOTPRINT_LOOKAHEAD_S),
            red_cubes_xy,
            geometry=geometry,
        )

    if predict_gap_m(cmd) >= min_gap_m:
        return cmd

    parts = (
        VelocityCmd(cmd.vx_mps, 0.0, 0.0),
        VelocityCmd(0.0, cmd.vy_mps, 0.0),
        VelocityCmd(0.0, 0.0, cmd.wz_radps),
    )
    moving_parts = tuple(part for part in parts if part != ZERO_VELOCITY_CMD)
    best = max(moving_parts, key=predict_gap_m)
    return best if predict_gap_m(best) >= min_gap_m else ZERO_VELOCITY_CMD


def red_retreat_cmd(
    own_pose: Pose2D,
    *,
    red_cubes_xy: tuple[Point2D, ...],
    speed_mps: float,
    config: ArenaMapConfig | None = None,
) -> VelocityCmd:
    """Returns the straight or sideways step that best widens the gap to the red cubes.

    Args:
        own_pose: Robot pose in the arena frame (meters, radians).
        red_cubes_xy: Red cube centers in the arena frame (meters).
        speed_mps: Retreat speed (m/s).
        config: Arena bounds and robot geometry.

    Returns:
        Body-frame command that stays inside the border tape, or zero velocity if none helps.
    """
    cfg = config or ArenaMapConfig()
    border_gap_m = min_border_gap_m(own_pose, config=cfg)
    best_cmd = ZERO_VELOCITY_CMD
    best_gap_m = red_footprint_gap_m(own_pose, red_cubes_xy, geometry=cfg.geometry)
    for cmd in (
        VelocityCmd(-speed_mps, 0.0, 0.0),
        VelocityCmd(speed_mps, 0.0, 0.0),
        VelocityCmd(0.0, speed_mps, 0.0),
        VelocityCmd(0.0, -speed_mps, 0.0),
    ):
        next_pose = predict_pose_after(own_pose, cmd, FOOTPRINT_LOOKAHEAD_S)
        next_border_gap_m = min_border_gap_m(next_pose, config=cfg)
        if next_border_gap_m < min(cfg.border_stop_m, border_gap_m):
            continue
        gap_m = red_footprint_gap_m(next_pose, red_cubes_xy, geometry=cfg.geometry)
        if gap_m > best_gap_m:
            best_gap_m = gap_m
            best_cmd = cmd
    return best_cmd


def pivot_red_radius_m(config: ArenaMapConfig) -> float:
    """Returns the pose-to-red-cube distance that clears a full turn of the scoop, in meters."""
    return config.geometry.scoop_sweep_radius_m + CUBE_SIZE_M / 2.0 + config.red_gap_m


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

    border_req_m = cfg.geometry.scoop_sweep_radius_m + cfg.border_stop_m
    is_border_ok = (
        pose.x_m >= border_req_m
        and pose.x_m <= cfg.width_m - border_req_m
        and pose.y_m >= border_req_m
        and pose.y_m <= cfg.height_m - border_req_m
    )
    if not is_border_ok:
        return False

    red_req_m = pivot_red_radius_m(cfg)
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
        if min_border_gap_m(sample_pose, config=config) < config.border_stop_m:
            return False
        red_gap_m = red_footprint_gap_m(
            sample_pose,
            red_cubes_xy,
            geometry=config.geometry,
        )
        if red_gap_m < RED_FOOTPRINT_STOP_GAP_M:
            return False
    return True


def guard_arena_footprint(
    cmd: VelocityCmd,
    own_pose: Pose2D | None,
    *,
    config: ArenaMapConfig | None = None,
    allow_delivery_corridor: bool = False,
) -> VelocityCmd:
    """Scales or blocks velocity axes whose predicted footprint exits the arena tape.

    Args:
        cmd: Body-frame velocity command (m/s, rad/s).
        own_pose: Robot center pose in the arena frame, or ``None`` if unavailable.
        config: Arena dimensions and notch bounds (meters).
        allow_delivery_corridor: When True, permits forward/aligned entry through the
            delivery zone opening without treating ``x = width_m`` as a wall.

    Returns:
        Safe body-frame VelocityCmd preserving components that stay clear or move inward.
    """
    if own_pose is None or cmd == ZERO_VELOCITY_CMD:
        return cmd

    cfg = config or ArenaMapConfig()
    curr_gap_m = min_border_gap_m(
        own_pose,
        config=cfg,
        allow_delivery_corridor=allow_delivery_corridor,
    )
    next_gap_m = min_border_gap_m(
        predict_pose_after(own_pose, cmd, FOOTPRINT_LOOKAHEAD_S),
        config=cfg,
        allow_delivery_corridor=allow_delivery_corridor,
    )
    if next_gap_m >= curr_gap_m or next_gap_m >= FOOTPRINT_BORDER_SLOW_M:
        return cmd

    if next_gap_m >= cfg.border_stop_m:
        is_pure_turn = (
            abs(cmd.vx_mps) <= POINT_EPSILON_M
            and abs(cmd.vy_mps) <= POINT_EPSILON_M
        )
        if is_pure_turn:
            return cmd
        span_m = FOOTPRINT_BORDER_SLOW_M - cfg.border_stop_m
        if span_m <= 0.0:
            return _filter_worsening_axes(
                cmd,
                own_pose,
                curr_gap_m=curr_gap_m,
                config=cfg,
                allow_delivery_corridor=allow_delivery_corridor,
            )
        raw_scale = (next_gap_m - cfg.border_stop_m) / span_m
        scale = FOOTPRINT_SLOW_MIN_SCALE + (1.0 - FOOTPRINT_SLOW_MIN_SCALE) * raw_scale
        return VelocityCmd(
            cmd.vx_mps * scale,
            cmd.vy_mps * scale,
            cmd.wz_radps * scale,
        )

    return _filter_worsening_axes(
        cmd,
        own_pose,
        curr_gap_m=curr_gap_m,
        config=cfg,
        allow_delivery_corridor=allow_delivery_corridor,
    )


def _filter_worsening_axes(
    cmd: VelocityCmd,
    own_pose: Pose2D,
    *,
    curr_gap_m: float,
    config: ArenaMapConfig,
    allow_delivery_corridor: bool = False,
) -> VelocityCmd:
    min_safe_gap_m = min(curr_gap_m, config.border_stop_m)
    vx_mps = (
        cmd.vx_mps
        if abs(cmd.vx_mps) > POINT_EPSILON_M
        and _axis_gap_m(
            own_pose,
            VelocityCmd(cmd.vx_mps, 0.0, 0.0),
            config=config,
            allow_delivery_corridor=allow_delivery_corridor,
        )
        >= min_safe_gap_m
        else 0.0
    )
    vy_mps = (
        cmd.vy_mps
        if abs(cmd.vy_mps) > POINT_EPSILON_M
        and _axis_gap_m(
            own_pose,
            VelocityCmd(0.0, cmd.vy_mps, 0.0),
            config=config,
            allow_delivery_corridor=allow_delivery_corridor,
        )
        >= min_safe_gap_m
        else 0.0
    )
    wz_radps = (
        cmd.wz_radps
        if abs(cmd.wz_radps) > POINT_EPSILON_M
        and _axis_gap_m(
            own_pose,
            VelocityCmd(0.0, 0.0, cmd.wz_radps),
            config=config,
            allow_delivery_corridor=allow_delivery_corridor,
        )
        >= min_safe_gap_m
        else 0.0
    )
    filtered = VelocityCmd(vx_mps, vy_mps, wz_radps)
    if (
        filtered != ZERO_VELOCITY_CMD
        and _axis_gap_m(
            own_pose,
            filtered,
            config=config,
            allow_delivery_corridor=allow_delivery_corridor,
        )
        >= min_safe_gap_m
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
            key=lambda candidate: _axis_gap_m(
                own_pose,
                candidate,
                config=config,
                allow_delivery_corridor=allow_delivery_corridor,
            ),
        )
        if (
            _axis_gap_m(
                own_pose,
                best,
                config=config,
                allow_delivery_corridor=allow_delivery_corridor,
            )
            >= min_safe_gap_m
        ):
            return best

    is_pure_turn = (
        abs(cmd.vx_mps) <= POINT_EPSILON_M
        and abs(cmd.vy_mps) <= POINT_EPSILON_M
        and abs(cmd.wz_radps) > POINT_EPSILON_M
    )
    if is_pure_turn:
        return _inward_unstick_cmd(
            own_pose,
            curr_gap_m=curr_gap_m,
            config=config,
            allow_delivery_corridor=allow_delivery_corridor,
        )

    return ZERO_VELOCITY_CMD


def _inward_unstick_cmd(
    own_pose: Pose2D,
    *,
    curr_gap_m: float,
    config: ArenaMapConfig,
    allow_delivery_corridor: bool = False,
) -> VelocityCmd:
    step_candidates = (
        VelocityCmd(FOOTPRINT_UNSTICK_SPEED_MPS, 0.0, 0.0),
        VelocityCmd(-FOOTPRINT_UNSTICK_SPEED_MPS, 0.0, 0.0),
        VelocityCmd(0.0, FOOTPRINT_UNSTICK_SPEED_MPS, 0.0),
        VelocityCmd(0.0, -FOOTPRINT_UNSTICK_SPEED_MPS, 0.0),
    )
    best_cmd = max(
        step_candidates,
        key=lambda cand: _axis_gap_m(
            own_pose,
            cand,
            config=config,
            allow_delivery_corridor=allow_delivery_corridor,
        ),
    )
    if (
        _axis_gap_m(
            own_pose,
            best_cmd,
            config=config,
            allow_delivery_corridor=allow_delivery_corridor,
        )
        > curr_gap_m
    ):
        return best_cmd
    return ZERO_VELOCITY_CMD


def _axis_gap_m(
    own_pose: Pose2D,
    cmd: VelocityCmd,
    *,
    config: ArenaMapConfig,
    allow_delivery_corridor: bool = False,
) -> float:
    return min_border_gap_m(
        predict_pose_after(own_pose, cmd, FOOTPRINT_LOOKAHEAD_S),
        config=config,
        allow_delivery_corridor=allow_delivery_corridor,
    )


def predict_pose_after(pose: Pose2D, cmd: VelocityCmd, dt_s: float) -> Pose2D:
    """Returns the pose reached by holding a body-frame command for ``dt_s`` seconds."""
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
    allow_delivery_corridor: bool = False,
    config: ArenaMapConfig,
) -> float:
    gaps = [
        px,
        py,
        config.height_m - py,
    ]
    is_point_in_corridor = (
        allow_delivery_corridor and config.zone_min_y_m <= py <= config.zone_max_y_m
    )
    if is_center_in_entry_y or is_point_in_corridor:
        if allow_delivery_corridor:
            gaps.append(config.zone_max_x_m - px)
    else:
        gaps.append(config.width_m - px)
    return min(gaps)
