"""Sideways detour around a red cube standing in the lane a carried cube is pushed along."""

import math

from fleet_v4_core.constants import (
    CUBE_SIZE_M,
    DEFAULT_STAR_MIN_TURN_RADPS,
    DEFAULT_STAR_STRAFE_MPS,
    DETOUR_TURN_TOL_RAD,
    POINT_EPSILON_M,
    RED_BYPASS_LOOKAHEAD_M,
    RED_FOOTPRINT_STOP_GAP_M,
)
from fleet_v4_core.footprint_guard import (
    guard_arena_footprint,
    guard_red_footprint,
    min_border_gap_m,
    red_footprint_gap_m,
    red_retreat_cmd,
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


def find_blocking_red_xy(
    own_pose: Pose2D,
    red_cubes_xy: tuple[Point2D, ...],
    *,
    travel_m: float,
    config: ArenaMapConfig,
) -> Point2D | None:
    """Returns the first red cube, in body axes, that a straight push would run into.

    Args:
        own_pose: Robot pose in the arena frame (meters, radians).
        red_cubes_xy: Red cube centers in the arena frame (meters).
        travel_m: Distance left to push straight ahead (meters).
        config: Clearances and robot geometry.

    Returns:
        The (ahead, left) position of the cube in meters, or ``None`` if the lane is free.
    """
    cos_t = math.cos(own_pose.theta_rad)
    sin_t = math.sin(own_pose.theta_rad)
    reach_m = config.geometry.scoop_tip_x_m + min(travel_m, RED_BYPASS_LOOKAHEAD_M)
    half_lane_m = _half_lane_m(config)
    blocking = []
    for red_x_m, red_y_m in red_cubes_xy:
        dx_m = red_x_m - own_pose.x_m
        dy_m = red_y_m - own_pose.y_m
        ahead_m = cos_t * dx_m + sin_t * dy_m
        left_m = -sin_t * dx_m + cos_t * dy_m
        is_ahead = config.geometry.body_front_x_m < ahead_m < reach_m
        if is_ahead and abs(left_m) < half_lane_m:
            blocking.append((ahead_m, left_m))
    return min(blocking, default=None)


def choose_bypass_shift_m(
    own_pose: Pose2D,
    red_cubes_xy: tuple[Point2D, ...],
    *,
    blocking_xy: Point2D,
    config: ArenaMapConfig,
) -> float | None:
    """Returns the shortest free sideways shift that clears the blocking red cube.

    Args:
        own_pose: Robot pose in the arena frame (meters, radians).
        red_cubes_xy: Red cube centers in the arena frame (meters).
        blocking_xy: Blocking cube as (ahead, left) of the robot (meters).
        config: Arena bounds, clearances, and robot geometry.

    Returns:
        Signed shift in meters, positive to the left, or ``None`` if neither side has room.
    """
    half_lane_m = _half_lane_m(config)
    shifts_m = (
        blocking_xy[1] + half_lane_m,
        blocking_xy[1] - half_lane_m,
    )
    for shift_m in sorted(shifts_m, key=abs):
        end_pose = Pose2D(
            own_pose.x_m - shift_m * math.sin(own_pose.theta_rad),
            own_pose.y_m + shift_m * math.cos(own_pose.theta_rad),
            own_pose.theta_rad,
        )
        red_gap_m = red_footprint_gap_m(
            end_pose,
            red_cubes_xy,
            geometry=config.geometry,
        )
        is_free = (
            min_border_gap_m(end_pose, config=config) >= config.border_stop_m
            and red_gap_m >= RED_FOOTPRINT_STOP_GAP_M
            and not is_scoop_in_protected_zone(end_pose, config=config)
        )
        if is_free:
            return shift_m
    return None


def choose_detour_cmd(
    cmd: VelocityCmd,
    own_pose: Pose2D,
    *,
    red_cubes_xy: tuple[Point2D, ...],
    target_theta_rad: float,
    config: ArenaMapConfig,
) -> VelocityCmd:
    """Replaces a command fully blocked by a red cube with one that works around it.

    Without a detour the robot would stand beside the cube, because the planned path only keeps
    the robot center clear and knows nothing about its heading.

    Args:
        cmd: Body-frame command requested by the path follower (m/s, rad/s).
        own_pose: Robot pose in the arena frame (meters, radians).
        red_cubes_xy: Red cube centers in the arena frame (meters).
        target_theta_rad: Heading wanted at the end of the path (radians).
        config: Arena bounds and robot geometry.

    Returns:
        The same command if it is not blocked. A blocked turn becomes a step away from the cube;
        a blocked step becomes a turn toward the final heading, a step along the cube, or a step
        away from it, in that order of preference.
    """
    geometry = config.geometry

    def is_free(candidate: VelocityCmd) -> bool:
        is_clear_of_red = candidate == guard_red_footprint(
            candidate,
            own_pose,
            red_cubes_xy=red_cubes_xy,
            geometry=geometry,
        )
        return is_clear_of_red and candidate == guard_arena_footprint(
            candidate,
            own_pose,
            config=config,
        )

    guarded = guard_red_footprint(
        cmd,
        own_pose,
        red_cubes_xy=red_cubes_xy,
        geometry=geometry,
    )
    if cmd == ZERO_VELOCITY_CMD or guarded != ZERO_VELOCITY_CMD:
        return cmd

    retreat = red_retreat_cmd(
        own_pose,
        red_cubes_xy=red_cubes_xy,
        speed_mps=DEFAULT_STAR_STRAFE_MPS,
        config=config,
    )
    is_pure_turn = math.hypot(cmd.vx_mps, cmd.vy_mps) <= POINT_EPSILON_M
    if is_pure_turn:
        # Turning the other way would only be undone by the path follower on the next tick.
        return retreat

    turn_err_rad = wrap_angle(target_theta_rad - own_pose.theta_rad)
    turn = VelocityCmd(0.0, 0.0, math.copysign(DEFAULT_STAR_MIN_TURN_RADPS, turn_err_rad))
    if abs(turn_err_rad) > DETOUR_TURN_TOL_RAD and is_free(turn):
        return turn

    along = _step_along_red(cmd, own_pose, red_cubes_xy=red_cubes_xy, config=config)
    return along if is_free(along) else retreat


def _step_along_red(
    cmd: VelocityCmd,
    own_pose: Pose2D,
    *,
    red_cubes_xy: tuple[Point2D, ...],
    config: ArenaMapConfig,
) -> VelocityCmd:
    """Returns the step perpendicular to cmd that leaves the nearest red cube behind sooner."""
    geometry = config.geometry
    red_x_m, red_y_m = min(
        red_cubes_xy,
        key=lambda xy: red_footprint_gap_m(own_pose, (xy,), geometry=geometry),
    )
    dx_m = red_x_m - own_pose.x_m
    dy_m = red_y_m - own_pose.y_m
    cos_t = math.cos(own_pose.theta_rad)
    sin_t = math.sin(own_pose.theta_rad)
    if abs(cmd.vy_mps) >= abs(cmd.vx_mps):
        mid_x_m = (geometry.scoop_tip_x_m - geometry.rear_reach_m) / 2.0
        ahead_m = cos_t * dx_m + sin_t * dy_m - mid_x_m
        return VelocityCmd(-math.copysign(DEFAULT_STAR_STRAFE_MPS, ahead_m), 0.0, 0.0)
    left_m = -sin_t * dx_m + cos_t * dy_m
    return VelocityCmd(0.0, -math.copysign(DEFAULT_STAR_STRAFE_MPS, left_m), 0.0)


def _half_lane_m(config: ArenaMapConfig) -> float:
    """Returns the half width a red cube center must stay out of, in meters."""
    widest_m = max(config.geometry.body_width_m, config.geometry.scoop_width_m)
    return (widest_m + CUBE_SIZE_M) / 2.0 + config.red_gap_m + POINT_EPSILON_M
