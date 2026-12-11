"""Checks explicit nominal body/scoop and possible cargo envelopes against all cubes.

Scoop tracking limits are not measured scoop dimensions. Callers must explicitly
supply an envelope, align planning to it, and validate its physical dimensions.
Possible cargo is checked under both stationary and rigidly-carried hypotheses;
this does not assert that the real scoop retains a cube.
"""

import math
from dataclasses import dataclass

from fleet_core.constants import (
    ARENA_HEIGHT_M,
    ARENA_WIDTH_M,
    CUBE_SIZE_M,
    ROBOT_CHASSIS_LENGTH_M,
    ROBOT_CHASSIS_WIDTH_M,
    ZONE_MAX_X_M,
    ZONE_MAX_Y_M,
    ZONE_MIN_Y_M,
    CubeColor,
)
from fleet_core.navigation import distance_point_to_segment
from fleet_core.types import ZERO_VELOCITY_CMD, CubeObservation, Pose2D, VelocityCmd

CUBE_RADIUS_M = math.sqrt(2.0) * CUBE_SIZE_M / 2.0


@dataclass(frozen=True)
class CubeEnvelopeConfig:
    """Specifies explicit nominal extents and local pose uncertainty in meters/radians.

    Extents are measured from the robot center, including attachments, not cube
    tracking thresholds unless the caller explicitly chooses that hypothesis.
    """

    front_extent_m: float
    half_width_m: float
    position_uncertainty_m: float = 0.0
    heading_uncertainty_rad: float = 0.0


def is_cube_pose_clear(
    pose: Pose2D,
    *,
    cubes: tuple[CubeObservation, ...],
    config: CubeEnvelopeConfig,
) -> bool:
    """Checks static body/scoop occupancy without any target-contact exception.

    Unlike the motion guard's harmless-zero-command rule, an occupied pose is
    rejected. Zero heading uncertainty uses the oriented rectangle against cube
    circumcircles; uncertain heading retains the conservative body circumbound.
    """
    if not _valid_inputs(pose, ZERO_VELOCITY_CMD, 1.0, cubes=cubes, config=config):
        return False
    return not any(
        _sweep_hits_cube(pose, ZERO_VELOCITY_CMD, 1.0, cube=cube, config=config) for cube in cubes
    )


def is_cube_motion_safe(
    pose: Pose2D,
    cmd: VelocityCmd,
    horizon_s: float,
    *,
    cubes: tuple[CubeObservation, ...],
    config: CubeEnvelopeConfig,
    target_cube_id: int | None = None,
    allow_target_contact: bool = False,
    possible_carried_cube: CubeObservation | None = None,
) -> bool:
    """Rejects incidental cube contact across the entire nominal command sweep.

    Only an explicitly authorized blue/yellow target in the swept front
    envelope may be contacted without rotation. All other IDs remain obstacles.
    Zero motion cannot newly displace a cube in this kinematic guard.
    """
    if not _valid_inputs(pose, cmd, horizon_s, cubes=cubes, config=config):
        return False
    if cmd == ZERO_VELOCITY_CMD:
        return True
    if sum(cube.cube_id == target_cube_id for cube in cubes) != 1:
        allow_target_contact = False
    obstacles = tuple(
        cube
        for cube in cubes
        if not is_target_front_contact_allowed(
            cube,
            pose,
            config,
            cmd=cmd,
            horizon_s=horizon_s,
            target_cube_id=target_cube_id,
            allow_target_contact=allow_target_contact,
        )
    )
    if any(_sweep_hits_cube(pose, cmd, horizon_s, cube=cube, config=config) for cube in obstacles):
        return False
    if possible_carried_cube is None:
        return True
    cargo = possible_carried_cube
    if cargo not in cubes or not is_target_front_contact_allowed(
        cargo,
        pose,
        config,
        cmd=cmd,
        horizon_s=horizon_s,
        target_cube_id=target_cube_id,
        allow_target_contact=allow_target_contact,
    ):
        return False
    return _cargo_sweep_safe(pose, cmd, horizon_s, cargo=cargo, obstacles=obstacles, config=config)


def _valid_inputs(
    pose: Pose2D,
    cmd: VelocityCmd,
    horizon_s: float,
    *,
    cubes: tuple[CubeObservation, ...],
    config: CubeEnvelopeConfig,
) -> bool:
    values = (
        pose.x_m,
        pose.y_m,
        pose.theta_rad,
        cmd.vx_mps,
        cmd.vy_mps,
        cmd.wz_radps,
        horizon_s,
        config.front_extent_m,
        config.half_width_m,
        config.position_uncertainty_m,
        config.heading_uncertainty_rad,
        *(v for cube in cubes for v in (cube.x_m, cube.y_m, cube.confidence)),
    )
    return (
        all(math.isfinite(value) for value in values)
        and horizon_s > 0.0
        and config.front_extent_m >= ROBOT_CHASSIS_LENGTH_M / 2.0
        and config.half_width_m >= ROBOT_CHASSIS_WIDTH_M / 2.0
        and config.position_uncertainty_m >= 0.0
        and config.heading_uncertainty_rad >= 0.0
    )


def _body_xy(pose: Pose2D, x_m: float, y_m: float) -> tuple[float, float]:
    dx, dy = x_m - pose.x_m, y_m - pose.y_m
    c, s = math.cos(pose.theta_rad), math.sin(pose.theta_rad)
    return c * dx + s * dy, -s * dx + c * dy


def is_target_front_contact_allowed(
    cube: CubeObservation,
    pose: Pose2D,
    config: CubeEnvelopeConfig,
    *,
    cmd: VelocityCmd,
    horizon_s: float,
    target_cube_id: int | None,
    allow_target_contact: bool,
) -> bool:
    """Checks straight authorized front contact across the next command sweep.

    Callers must first validate finite inputs and unique target identity. This
    geometric predicate does not establish robot color ownership or retention.
    """
    x, y = _body_xy(pose, cube.x_m, cube.y_m)
    dx, dy = cmd.vx_mps * horizon_s, cmd.vy_mps * horizon_s
    margin = CUBE_RADIUS_M + config.position_uncertainty_m
    heading_error = math.hypot(x, y) * min(2.0, config.heading_uncertainty_rad)
    return (
        allow_target_contact
        and cmd.wz_radps == 0.0
        and _target_is_clear_of_uncertain_chassis(x, y, config=config)
        and cube.cube_id == target_cube_id
        and cube.color in (CubeColor.BLUE, CubeColor.YELLOW)
        and min(x, x - dx) - heading_error - config.position_uncertainty_m >= 0.0
        and x <= config.front_extent_m + margin + max(0.0, dx)
        and max(abs(y), abs(y - dy)) + heading_error <= config.half_width_m + margin
    )


def _target_is_clear_of_uncertain_chassis(
    x: float, y: float, *, config: CubeEnvelopeConfig
) -> bool:
    """Requires separation from every possible solid chassis before contact permission.

    An intended scoop contact is not permission for an uncertain chassis to
    already penetrate the target. Scoop front extent is deliberately excluded:
    the documented solid chassis, cube circumcircle and error bounds define this
    test, independent of any unmeasured scoop retention model.
    """
    half_length = ROBOT_CHASSIS_LENGTH_M / 2.0
    half_width = ROBOT_CHASSIS_WIDTH_M / 2.0
    distance = math.hypot(max(abs(x) - half_length, 0.0), max(abs(y) - half_width, 0.0))
    heading_displacement = math.hypot(half_length, half_width) * min(
        2.0, config.heading_uncertainty_rad
    )
    return distance >= CUBE_RADIUS_M + config.position_uncertainty_m + heading_displacement


def _sweep_hits_cube(
    pose: Pose2D,
    cmd: VelocityCmd,
    horizon_s: float,
    *,
    cube: CubeObservation,
    config: CubeEnvelopeConfig,
) -> bool:
    x, y = _body_xy(pose, cube.x_m, cube.y_m)
    margin = CUBE_RADIUS_M + config.position_uncertainty_m
    if _has_retreating_separating_axis(x, y, cmd=cmd, horizon_s=horizon_s, config=config):
        return False
    if cmd.wz_radps != 0.0 or config.heading_uncertainty_rad > 0.0:
        radius = math.hypot(config.front_extent_m, config.half_width_m)
        radius += math.hypot(cmd.vx_mps, cmd.vy_mps) * horizon_s + margin
        return math.hypot(x, y) <= radius
    dx, dy = cmd.vx_mps * horizon_s, cmd.vy_mps * horizon_s
    min_x = -ROBOT_CHASSIS_LENGTH_M / 2.0 + min(0.0, dx)
    max_x = config.front_extent_m + max(0.0, dx)
    min_y = -config.half_width_m + min(0.0, dy)
    max_y = config.half_width_m + max(0.0, dy)
    return math.hypot(max(min_x - x, 0.0, x - max_x), max(min_y - y, 0.0, y - max_y)) <= margin


def _has_retreating_separating_axis(
    x: float,
    y: float,
    *,
    cmd: VelocityCmd,
    horizon_s: float,
    config: CubeEnvelopeConfig,
) -> bool:
    """Proves a persistent separating body axis, including pose uncertainty.

    Cube orientation is unknown, so its circumcircle is retained. This does
    not allow recovery from actual possible overlap, only from coarse bounds.
    """
    if cmd.wz_radps != 0.0:
        return False
    orientation_factor = min(2.0, config.heading_uncertainty_rad)
    radius = math.hypot(config.front_extent_m, config.half_width_m)
    speed = math.hypot(cmd.vx_mps, cmd.vy_mps)
    margin = CUBE_RADIUS_M + config.position_uncertainty_m
    margin += (radius + speed * horizon_s) * orientation_factor
    return (
        (x > config.front_extent_m + margin and cmd.vx_mps < 0.0)
        or (x < -ROBOT_CHASSIS_LENGTH_M / 2.0 - margin and cmd.vx_mps > 0.0)
        or (y > config.half_width_m + margin and cmd.vy_mps < 0.0)
        or (y < -config.half_width_m - margin and cmd.vy_mps > 0.0)
    )


def _cargo_sweep_safe(
    pose: Pose2D,
    cmd: VelocityCmd,
    horizon_s: float,
    *,
    cargo: CubeObservation,
    obstacles: tuple[CubeObservation, ...],
    config: CubeEnvelopeConfig,
) -> bool:
    margin = CUBE_RADIUS_M + config.position_uncertainty_m
    if cmd.wz_radps != 0.0 or config.heading_uncertainty_rad > 0.0:
        reach = math.hypot(cargo.x_m - pose.x_m, cargo.y_m - pose.y_m)
        reach += math.hypot(cmd.vx_mps, cmd.vy_mps) * horizon_s + margin
        bounds = (pose.x_m - reach, pose.x_m + reach, pose.y_m - reach, pose.y_m + reach)
        is_clear = all(
            math.hypot(c.x_m - pose.x_m, c.y_m - pose.y_m) > reach + CUBE_RADIUS_M
            for c in obstacles
        )
    else:
        c, s = math.cos(pose.theta_rad), math.sin(pose.theta_rad)
        end = (
            cargo.x_m + (c * cmd.vx_mps - s * cmd.vy_mps) * horizon_s,
            cargo.y_m + (s * cmd.vx_mps + c * cmd.vy_mps) * horizon_s,
        )
        bounds = (
            min(cargo.x_m, end[0]) - margin,
            max(cargo.x_m, end[0]) + margin,
            min(cargo.y_m, end[1]) - margin,
            max(cargo.y_m, end[1]) + margin,
        )
        is_clear = all(
            distance_point_to_segment((c.x_m, c.y_m), (cargo.x_m, cargo.y_m), end)
            > margin + CUBE_RADIUS_M
            for c in obstacles
        )
    return is_clear and _bounds_inside_floor(bounds)


def _bounds_inside_floor(bounds: tuple[float, float, float, float]) -> bool:
    min_x, max_x, min_y, max_y = bounds
    if min_x < 0.0 or min_y < 0.0 or max_y > ARENA_HEIGHT_M:
        return False
    if max_x <= ARENA_WIDTH_M:
        return True
    return max_x <= ZONE_MAX_X_M and min_y >= ZONE_MIN_Y_M and max_y <= ZONE_MAX_Y_M
