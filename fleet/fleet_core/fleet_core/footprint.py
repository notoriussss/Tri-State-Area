"""Conservative swept chassis bounds for the ideal holonomic motion model.

Chassis guards exclude cargo; the separate cargo-peer guard bounds explicitly
observed possible cargo under stationary and rigidly-carried hypotheses.
Chassis containment alone is not cargo safety proof or a measured scoop model.
"""

import math
from dataclasses import dataclass

from fleet_core.constants import (
    ARENA_HEIGHT_M,
    ARENA_WIDTH_M,
    CUBE_SIZE_M,
    NOMINAL_RED_CHASSIS_CLEARANCE_M,
    ROBOT_CHASSIS_LENGTH_M,
    ROBOT_CHASSIS_WIDTH_M,
    ZONE_MAX_X_M,
    ZONE_MAX_Y_M,
    ZONE_MIN_Y_M,
)
from fleet_core.navigation import distance_point_to_segment
from fleet_core.types import Pose2D, VelocityCmd


@dataclass(frozen=True)
class CargoPeerUncertainty:
    """Bounds relative cargo/peer position error and own heading error in SI units."""

    position_m: float = 0.0
    heading_rad: float = 0.0


def is_cargo_peer_motion_safe(
    pose: Pose2D,
    cmd: VelocityCmd,
    horizon_s: float,
    *,
    cargo_xy: tuple[float, float],
    peer_pose: Pose2D,
    peer_age_s: float,
    peer_max_speed_mps: float,
    uncertainty: CargoPeerUncertainty = CargoPeerUncertainty(),
) -> bool:
    """Bounds possible stationary or rigidly carried cargo against a moving peer.

    Cargo is the observed cube center, not an assumed scoop offset. Its retained
    path is enclosed by a chord capsule using acceleration * time squared / 8;
    the stationary hypothesis is included at the chord origin. Cube and peer
    circumcircles cover every orientation. Position uncertainty must include
    relative cargo/peer observation errors and unseen cargo motion since receipt.
    This is conditional on bounded peer speed, not proof of real scoop retention,
    braking, or safety against an unbounded peer driving into a stopped robot.
    """
    values = (
        pose.x_m,
        pose.y_m,
        pose.theta_rad,
        cmd.vx_mps,
        cmd.vy_mps,
        cmd.wz_radps,
        horizon_s,
        *cargo_xy,
        peer_pose.x_m,
        peer_pose.y_m,
        peer_pose.theta_rad,
        peer_age_s,
        peer_max_speed_mps,
        uncertainty.position_m,
        uncertainty.heading_rad,
    )
    bounds = (peer_age_s, peer_max_speed_mps, uncertainty.position_m, uncertainty.heading_rad)
    if not all(math.isfinite(value) for value in values) or horizon_s <= 0.0:
        return False
    if any(value < 0.0 for value in bounds):
        return False
    capsule = _cargo_chord_capsule(pose, cmd, horizon_s, cargo_xy=cargo_xy)
    if capsule is None:
        return False
    end, curve_bound, reach = capsule
    position_bound = uncertainty.position_m + peer_max_speed_mps * (peer_age_s + horizon_s)
    position_bound += reach * min(2.0, uncertainty.heading_rad)
    radius = math.hypot(ROBOT_CHASSIS_LENGTH_M, ROBOT_CHASSIS_WIDTH_M) / 2.0
    radius += math.sqrt(2.0) * CUBE_SIZE_M / 2.0 + position_bound + curve_bound
    if not math.isfinite(radius):
        return False
    # Include the full chord length even when navigation's short-segment epsilon
    # treats it as a point; this cannot discard a tiny movement near contact.
    chord_length = math.dist(cargo_xy, end)
    endpoint_clearance = min(
        math.dist((peer_pose.x_m, peer_pose.y_m), point) for point in (cargo_xy, end)
    )
    if chord_length == 0.0:
        return endpoint_clearance > radius
    ux = (end[0] - cargo_xy[0]) / chord_length
    uy = (end[1] - cargo_xy[1]) / chord_length
    projection = (peer_pose.x_m - cargo_xy[0]) * ux + (peer_pose.y_m - cargo_xy[1]) * uy
    along = max(0.0, min(chord_length, projection))
    closest = (cargo_xy[0] + along * ux, cargo_xy[1] + along * uy)
    return math.dist((peer_pose.x_m, peer_pose.y_m), closest) > radius


def _cargo_chord_capsule(
    pose: Pose2D, cmd: VelocityCmd, horizon_s: float, *, cargo_xy: tuple[float, float]
) -> tuple[tuple[float, float], float, float] | None:
    offset_x, offset_y = cargo_xy[0] - pose.x_m, cargo_xy[1] - pose.y_m
    offset = math.hypot(offset_x, offset_y)
    speed = math.hypot(cmd.vx_mps, cmd.vy_mps)
    angle = cmd.wz_radps * horizon_s
    reach = offset + speed * horizon_s
    acceleration = speed * abs(cmd.wz_radps) + offset * cmd.wz_radps * cmd.wz_radps
    curve_bound = acceleration * horizon_s * horizon_s / 8.0
    if not all(math.isfinite(value) for value in (angle, reach, curve_bound)):
        return None
    half_angle = angle / 2.0
    sinc = math.sin(half_angle) / half_angle if half_angle != 0.0 else 1.0
    heading = pose.theta_rad + half_angle
    if not math.isfinite(heading):
        return None
    c, s = math.cos(heading), math.sin(heading)
    dx = (c * cmd.vx_mps - s * cmd.vy_mps) * horizon_s * sinc
    dy = (s * cmd.vx_mps + c * cmd.vy_mps) * horizon_s * sinc
    ca, sa = math.cos(angle), math.sin(angle)
    end = (
        pose.x_m + dx + ca * offset_x - sa * offset_y,
        pose.y_m + dy + sa * offset_x + ca * offset_y,
    )
    return (end, curve_bound, reach) if all(math.isfinite(value) for value in end) else None


def is_peer_motion_safe(
    pose: Pose2D,
    cmd: VelocityCmd,
    horizon_s: float,
    *,
    peer_pose: Pose2D,
    peer_age_s: float,
    peer_max_speed_mps: float,
    position_uncertainty_m: float = 0.0,
) -> bool:
    """Bounds both chassis sweeps with a peer reachable disk on the local clock.

    The peer can translate in any direction up to its configured speed bound.
    This does not guarantee avoidance if an external peer exceeds that bound
    or drives into a stopped robot. A never-observed peer is not inferred here.
    All positions are arena meters; command velocities use body-frame SI units.
    """
    values = (
        pose.x_m,
        pose.y_m,
        pose.theta_rad,
        cmd.vx_mps,
        cmd.vy_mps,
        cmd.wz_radps,
        horizon_s,
        peer_pose.x_m,
        peer_pose.y_m,
        peer_age_s,
        peer_max_speed_mps,
        position_uncertainty_m,
    )
    bounds = (peer_age_s, peer_max_speed_mps, position_uncertainty_m)
    if not all(math.isfinite(value) for value in values) or horizon_s <= 0.0:
        return False
    if any(value < 0.0 for value in bounds):
        return False
    cosine, sine = math.cos(pose.theta_rad), math.sin(pose.theta_rad)
    dx = (cosine * cmd.vx_mps - sine * cmd.vy_mps) * horizon_s
    dy = (sine * cmd.vx_mps + cosine * cmd.vy_mps) * horizon_s
    chassis_diameter = math.hypot(ROBOT_CHASSIS_LENGTH_M, ROBOT_CHASSIS_WIDTH_M)
    uncertainty = position_uncertainty_m + peer_max_speed_mps * (peer_age_s + horizon_s)
    curve_bound = math.hypot(cmd.vx_mps, cmd.vy_mps) * abs(cmd.wz_radps) * horizon_s**2 / 2.0
    minimum = distance_point_to_segment(
        (peer_pose.x_m, peer_pose.y_m),
        (pose.x_m, pose.y_m),
        (pose.x_m + dx, pose.y_m + dy),
    )
    if minimum >= chassis_diameter + uncertainty + curve_bound:
        return True
    can_prove_straight_separation = (
        peer_max_speed_mps == 0.0 and position_uncertainty_m == 0.0 and cmd.wz_radps == 0.0
    )
    return can_prove_straight_separation and _has_retreating_separating_axis(
        pose,
        cmd,
        (peer_pose.x_m, peer_pose.y_m),
        obstacle_radius_m=chassis_diameter / 2.0,
    )


def is_red_motion_safe(
    pose: Pose2D,
    cmd: VelocityCmd,
    horizon_s: float,
    *,
    red_positions: tuple[tuple[float, float], ...],
    position_uncertainty_m: float = 0.0,
) -> bool:
    """Bounds ideal chassis motion by swept circumcircles around red cube squares.

    Inputs use arena meters, body-frame m/s and radians. Curved-center motion
    is enclosed by a linear chord plus its angular acceleration displacement
    bound. Already-close bodies may only translate straight strictly away.
    This intentionally overestimates rectangular footprint near corners.
    """
    values = (
        pose.x_m,
        pose.y_m,
        pose.theta_rad,
        cmd.vx_mps,
        cmd.vy_mps,
        cmd.wz_radps,
        horizon_s,
        position_uncertainty_m,
        *(v for point in red_positions for v in point),
    )
    if (
        not all(math.isfinite(value) for value in values)
        or horizon_s <= 0.0
        or position_uncertainty_m < 0.0
    ):
        return False
    cosine, sine = math.cos(pose.theta_rad), math.sin(pose.theta_rad)
    dx = (cosine * cmd.vx_mps - sine * cmd.vy_mps) * horizon_s
    dy = (sine * cmd.vx_mps + cosine * cmd.vy_mps) * horizon_s
    radius = NOMINAL_RED_CHASSIS_CLEARANCE_M + position_uncertainty_m
    curve_bound = math.hypot(cmd.vx_mps, cmd.vy_mps) * abs(cmd.wz_radps) * horizon_s**2 / 2.0
    for red_x, red_y in red_positions:
        separation = math.hypot(pose.x_m - red_x, pose.y_m - red_y)
        if separation < radius:
            is_separating = _has_retreating_separating_axis(
                pose,
                cmd,
                (red_x, red_y),
                obstacle_radius_m=math.sqrt(2.0) * CUBE_SIZE_M / 2.0,
            )
            if position_uncertainty_m > 0.0 or cmd.wz_radps != 0.0 or not is_separating:
                return False
        elif (
            distance_point_to_segment(
                (red_x, red_y),
                (pose.x_m, pose.y_m),
                (pose.x_m + dx, pose.y_m + dy),
            )
            < radius + curve_bound
        ):
            return False
    return True


def _has_retreating_separating_axis(
    pose: Pose2D,
    cmd: VelocityCmd,
    obstacle_xy: tuple[float, float],
    *,
    obstacle_radius_m: float,
) -> bool:
    """Proves a fixed chassis-axis gap remains positive throughout straight translation."""
    cosine, sine = math.cos(pose.theta_rad), math.sin(pose.theta_rad)
    dx, dy = obstacle_xy[0] - pose.x_m, obstacle_xy[1] - pose.y_m
    offsets = (cosine * dx + sine * dy, -sine * dx + cosine * dy)
    half_extents = (ROBOT_CHASSIS_LENGTH_M / 2.0, ROBOT_CHASSIS_WIDTH_M / 2.0)
    velocities = (cmd.vx_mps, cmd.vy_mps)
    return any(
        abs(offset) > extent + obstacle_radius_m and offset * velocity < 0.0
        for offset, extent, velocity in zip(offsets, half_extents, velocities, strict=True)
    )


def is_swept_footprint_inside(pose: Pose2D, cmd: VelocityCmd, horizon_s: float) -> bool:
    """Checks a conservative swept bounding rectangle against floor/notch bounds.

    Uses meters/radians and body-frame velocity. Exact angular support extrema
    and integrated axis-velocity ranges enclose the finite commanded yaw interval.
    It bounds ideal commanded motion, not inertia or wheel slip.
    """
    values = (pose.x_m, pose.y_m, pose.theta_rad, cmd.vx_mps, cmd.vy_mps, cmd.wz_radps, horizon_s)
    if not all(math.isfinite(value) for value in values) or horizon_s < 0.0:
        return False
    return _is_uncertain_envelope_inside(
        pose, cmd, horizon_s, uncertainty_m=0.0, heading_uncertainty_rad=0.0,
    )


def is_border_motion_safe(
    pose: Pose2D,
    cmd: VelocityCmd,
    horizon_s: float,
    *,
    position_uncertainty_m: float = 0.0,
    heading_uncertainty_rad: float = 0.0,
) -> bool:
    """Allows contained sweeps or strictly inward straight recovery from an outer wall.

    Recovery may not rotate, worsen any main-arena wall penetration, or enter
    the notch. Zero commands are safe even when the observed chassis is outside.
    """
    values = (pose.x_m, pose.y_m, pose.theta_rad, cmd.vx_mps, cmd.vy_mps, cmd.wz_radps, horizon_s)
    if not all(math.isfinite(value) for value in values) or horizon_s <= 0.0:
        return False
    if cmd == VelocityCmd(0.0, 0.0, 0.0):
        return True
    uncertainties = (position_uncertainty_m, heading_uncertainty_rad)
    if not all(math.isfinite(value) and value >= 0.0 for value in uncertainties):
        return False
    if position_uncertainty_m > 0.0 or heading_uncertainty_rad > 0.0:
        return _is_uncertain_envelope_inside(
            pose,
            cmd,
            horizon_s,
            uncertainty_m=position_uncertainty_m,
            heading_uncertainty_rad=heading_uncertainty_rad,
        )
    if is_swept_footprint_inside(pose, cmd, horizon_s):
        return True
    return _is_straight_recovery_safe(pose, cmd, horizon_s)


def _is_straight_recovery_safe(pose: Pose2D, cmd: VelocityCmd, horizon_s: float) -> bool:
    """Checks only provably inward, nonrotating main-wall recovery."""
    if cmd.wz_radps != 0.0:
        return False
    # Main-box recovery cannot represent the delivery notch's side walls.
    if pose.x_m + math.hypot(ROBOT_CHASSIS_LENGTH_M, ROBOT_CHASSIS_WIDTH_M) / 2.0 > ARENA_WIDTH_M:
        return False
    cosine, sine = math.cos(pose.theta_rad), math.sin(pose.theta_rad)
    end = Pose2D(
        pose.x_m + (cosine * cmd.vx_mps - sine * cmd.vy_mps) * horizon_s,
        pose.y_m + (sine * cmd.vx_mps + cosine * cmd.vy_mps) * horizon_s,
        pose.theta_rad,
    )
    before, after = _wall_penetrations(pose), _wall_penetrations(end)
    return (
        any(value > 0.0 for value in before)
        and all(last <= first for first, last in zip(before, after, strict=True))
        and sum(after) < sum(before)
    )


def _is_uncertain_envelope_inside(
    pose: Pose2D,
    cmd: VelocityCmd,
    horizon_s: float,
    *,
    uncertainty_m: float,
    heading_uncertainty_rad: float,
) -> bool:
    """Bounds all oriented supports and translations over the known heading interval.

    Position uncertainty remains an arbitrary-direction offset. Translation is
    integrated conservatively from each axis velocity range over the full yaw
    interval; no correlation between translation and corner support is assumed.
    """
    sweep = cmd.wz_radps * horizon_s
    width = 2.0 * heading_uncertainty_rad + abs(sweep)
    if not all(math.isfinite(value) for value in (sweep, width)):
        return False
    theta = math.remainder(pose.theta_rad, 2.0 * math.pi)
    lower = theta - heading_uncertainty_rad + min(0.0, sweep)
    upper = theta + heading_uncertainty_rad + max(0.0, sweep)
    half_length, half_width = ROBOT_CHASSIS_LENGTH_M / 2.0, ROBOT_CHASSIS_WIDTH_M / 2.0
    extent_x = _rectangle_support(half_length, half_width, lower=lower, upper=upper)
    extent_y = _rectangle_support(half_width, half_length, lower=lower, upper=upper)
    vx_min, vx_max = _sinusoid_bounds(cmd.vx_mps, -cmd.vy_mps, lower=lower, upper=upper)
    vy_min, vy_max = _sinusoid_bounds(cmd.vy_mps, cmd.vx_mps, lower=lower, upper=upper)
    min_x = pose.x_m + min(0.0, vx_min) * horizon_s - extent_x - uncertainty_m
    max_x = pose.x_m + max(0.0, vx_max) * horizon_s + extent_x + uncertainty_m
    min_y = pose.y_m + min(0.0, vy_min) * horizon_s - extent_y - uncertainty_m
    max_y = pose.y_m + max(0.0, vy_max) * horizon_s + extent_y + uncertainty_m
    if not all(math.isfinite(value) for value in (min_x, max_x, min_y, max_y)):
        return False
    if min_x < 0.0 or min_y < 0.0 or max_y > ARENA_HEIGHT_M:
        return False
    if max_x <= ARENA_WIDTH_M:
        return True
    return max_x <= ZONE_MAX_X_M and min_y >= ZONE_MIN_Y_M and max_y <= ZONE_MAX_Y_M


def _rectangle_support(a: float, b: float, *, lower: float, upper: float) -> float:
    """Maximizes a*abs(cos(yaw)) + b*abs(sin(yaw)) over a closed interval."""
    radius = math.hypot(a, b)
    if upper - lower >= math.pi:
        return radius
    alpha = math.atan2(b, a)
    for phase in (alpha, -alpha):
        critical = phase + math.ceil((lower - phase) / math.pi) * math.pi
        if critical <= upper:
            return radius
    return max(a * abs(math.cos(angle)) + b * abs(math.sin(angle)) for angle in (lower, upper))


def _sinusoid_bounds(a: float, b: float, *, lower: float, upper: float) -> tuple[float, float]:
    """Finds exact endpoint/interior extrema for a*cos(yaw) + b*sin(yaw)."""
    radius = math.hypot(a, b)
    if upper - lower >= 2.0 * math.pi:
        return -radius, radius
    values = [a * math.cos(angle) + b * math.sin(angle) for angle in (lower, upper)]
    phase = math.atan2(b, a)
    for critical_phase, value in ((phase, radius), (phase + math.pi, -radius)):
        critical = critical_phase + math.ceil((lower - critical_phase) / (2.0 * math.pi)) * (
            2.0 * math.pi
        )
        if critical <= upper:
            values.append(value)
    return min(values), max(values)


def _wall_penetrations(pose: Pose2D) -> tuple[float, ...]:
    """Returns axis-aligned chassis penetration into each main-arena wall."""
    cosine, sine = abs(math.cos(pose.theta_rad)), abs(math.sin(pose.theta_rad))
    extent_x = (cosine * ROBOT_CHASSIS_LENGTH_M + sine * ROBOT_CHASSIS_WIDTH_M) / 2.0
    extent_y = (sine * ROBOT_CHASSIS_LENGTH_M + cosine * ROBOT_CHASSIS_WIDTH_M) / 2.0
    return (
        max(0.0, extent_x - pose.x_m),
        max(0.0, pose.x_m + extent_x - ARENA_WIDTH_M),
        max(0.0, extent_y - pose.y_m),
        max(0.0, pose.y_m + extent_y - ARENA_HEIGHT_M),
    )
