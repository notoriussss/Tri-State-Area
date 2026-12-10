"""Per-robot scoop geometry, enclosing safety ellipses, and derived fleet clearances."""

import math
from dataclasses import dataclass

from fleet_core.constants import (
    CUBE_SIZE_M,
    DEFAULT_PEER_SCOOP_TIP_X_M,
    DEFAULT_REAR_OVERHANG_M,
    DEFAULT_SCOOP_MIN_AHEAD_M,
    ELLIPSE_CLEARANCE_REFINE_ITERS,
    ELLIPSE_CLEARANCE_SAMPLE_COUNT,
    ELLIPSE_ENCLOSING_SCALE,
    ELLIPSE_POSE_MARGIN_M,
    PEER_COLLISION_ALERT_M,
    ROBOT_CHASSIS_LENGTH_M,
    ROBOT_CHASSIS_WIDTH_M,
    SCOOP_APPROACH_CLEARANCE_M,
    SCOOP_BORDER_APPROACH_CLEARANCE_M,
    SCOOP_CAPTURE_EXTRA_AHEAD_M,
    SCOOP_CORRIDOR_MARGIN_M,
    SCOOP_DELIVER_EXTRA_AHEAD_M,
    SCOOP_DELIVER_EXTRA_LATERAL_M,
    SCOOP_ENGAGE_MARGIN_M,
    SCOOP_RED_STOP_MARGIN_M,
    TRAFFIC_SCOOP_MARGIN_M,
)
from fleet_core.types import (
    Pose2D,
    ScoopGeometry,
)

_ELLIPSE_GOLDEN_RATIO: float = (math.sqrt(5.0) - 1.0) / 2.0


@dataclass(frozen=True)
class SafetyEllipse:
    """Oriented 2D enclosing safety ellipse in the arena frame (meters, radians)."""

    center_x_m: float
    center_y_m: float
    theta_rad: float
    semi_major_m: float
    semi_minor_m: float
    local_center_x_m: float = 0.0


def build_robot_safety_ellipse(
    pose: Pose2D,
    scoop: ScoopGeometry,
    *,
    rear_overhang_m: float = DEFAULT_REAR_OVERHANG_M,
    pose_margin_m: float = ELLIPSE_POSE_MARGIN_M,
) -> SafetyEllipse:
    """Builds the oriented ellipse enclosing rear overhang, chassis, and front scoop.

    Args:
        pose: Robot pose in the arena frame (meters, radians).
        scoop: Robot's front scoop dimensions in meters.
        rear_overhang_m: Distance from robot center to rear roof/chassis edge, meters.
        pose_margin_m: Safety margin added around the enclosing ellipse, meters.

    Returns:
        Oriented SafetyEllipse in the arena frame.
    """
    rear_m = max(
        ROBOT_CHASSIS_LENGTH_M / 2.0,
        rear_overhang_m,
    )
    front_m = max(
        ROBOT_CHASSIS_LENGTH_M / 2.0,
        scoop.tip_x_m,
    )
    half_len_m = (front_m + rear_m) / 2.0
    half_width_m = max(
        ROBOT_CHASSIS_WIDTH_M / 2.0,
        scoop.max_half_width_m,
    )
    local_xc_m = (front_m - rear_m) / 2.0
    semi_major_m = ELLIPSE_ENCLOSING_SCALE * half_len_m + max(0.0, pose_margin_m)
    semi_minor_m = ELLIPSE_ENCLOSING_SCALE * half_width_m + max(0.0, pose_margin_m)

    cos_t = math.cos(pose.theta_rad)
    sin_t = math.sin(pose.theta_rad)
    return SafetyEllipse(
        center_x_m=pose.x_m + local_xc_m * cos_t,
        center_y_m=pose.y_m + local_xc_m * sin_t,
        theta_rad=pose.theta_rad,
        semi_major_m=semi_major_m,
        semi_minor_m=semi_minor_m,
        local_center_x_m=local_xc_m,
    )


def _support_projection_gap(
    ellipse_a: SafetyEllipse,
    ellipse_b: SafetyEllipse,
    axis_angle_rad: float,
) -> float:
    """Computes signed separating gap between two ellipses projected onto unit axis."""
    nx = math.cos(axis_angle_rad)
    ny = math.sin(axis_angle_rad)

    cos_a = math.cos(ellipse_a.theta_rad)
    sin_a = math.sin(ellipse_a.theta_rad)
    sup_a = math.hypot(
        ellipse_a.semi_major_m * (nx * cos_a + ny * sin_a),
        ellipse_a.semi_minor_m * (-nx * sin_a + ny * cos_a),
    )

    cos_b = math.cos(ellipse_b.theta_rad)
    sin_b = math.sin(ellipse_b.theta_rad)
    sup_b = math.hypot(
        ellipse_b.semi_major_m * (nx * cos_b + ny * sin_b),
        ellipse_b.semi_minor_m * (-nx * sin_b + ny * cos_b),
    )

    center_proj = abs(
        (ellipse_b.center_x_m - ellipse_a.center_x_m) * nx
        + (ellipse_b.center_y_m - ellipse_a.center_y_m) * ny
    )
    return center_proj - (sup_a + sup_b)


def ellipses_clearance_m(
    ellipse_a: SafetyEllipse,
    ellipse_b: SafetyEllipse,
) -> float:
    """Computes Euclidean clearance between two oriented convex ellipses in meters.

    Returns 0.0 when the ellipses touch or overlap.

    Args:
        ellipse_a: First SafetyEllipse in arena frame.
        ellipse_b: Second SafetyEllipse in arena frame.

    Returns:
        Non-negative boundary-to-boundary clearance in meters.
    """
    best_angle = 0.0
    best_gap = -math.inf
    step_rad = math.pi / ELLIPSE_CLEARANCE_SAMPLE_COUNT

    for idx in range(ELLIPSE_CLEARANCE_SAMPLE_COUNT):
        angle_rad = idx * step_rad
        gap_m = _support_projection_gap(
            ellipse_a,
            ellipse_b,
            angle_rad,
        )
        if gap_m > best_gap:
            best_gap = gap_m
            best_angle = angle_rad

    low = best_angle - step_rad
    high = best_angle + step_rad
    for _ in range(ELLIPSE_CLEARANCE_REFINE_ITERS):
        span = high - low
        left = high - _ELLIPSE_GOLDEN_RATIO * span
        right = low + _ELLIPSE_GOLDEN_RATIO * span
        if _support_projection_gap(ellipse_a, ellipse_b, left) < _support_projection_gap(
            ellipse_a, ellipse_b, right
        ):
            low = left
        else:
            high = right

    refined_gap = _support_projection_gap(
        ellipse_a,
        ellipse_b,
        (low + high) / 2.0,
    )
    return max(
        0.0,
        best_gap,
        refined_gap,
    )


@dataclass(frozen=True)
class DerivedScoopParameters:
    """Navigation, capture, delivery, and red-safety parameters derived from a robot scoop."""

    corridor_half_width_m: float
    approach_offset_m: float
    border_approach_offset_m: float
    scoop_engage_offset_m: float
    scoop_min_ahead_m: float
    scoop_max_ahead_m: float
    deliver_scoop_max_ahead_m: float
    scoop_max_lateral_m: float
    deliver_scoop_max_lateral_m: float
    deliver_scoop_reach_m: float
    deliver_final_push_margin_m: float
    red_forward_stop_radius_m: float
    scoop_forward_hazard_half_width_m: float


def derive_scoop_parameters(scoop: ScoopGeometry) -> DerivedScoopParameters:
    """Computes consistent navigation and push clearances from a robot's ScoopGeometry.

    Args:
        scoop: Measured per-robot front scoop dimensions in the robot local frame, meters.

    Returns:
        DerivedScoopParameters ready to populate NavigationConfig and StateMachineConfig.
    """
    half_chassis_w_m = ROBOT_CHASSIS_WIDTH_M / 2.0
    effective_half_width_m = max(
        half_chassis_w_m,
        scoop.max_half_width_m,
    )
    corridor_half_width_m = effective_half_width_m + CUBE_SIZE_M / 2.0 + SCOOP_CORRIDOR_MARGIN_M
    approach_offset_m = scoop.tip_x_m + SCOOP_APPROACH_CLEARANCE_M
    border_approach_offset_m = max(
        scoop.base_x_m + SCOOP_BORDER_APPROACH_CLEARANCE_M,
        scoop.tip_x_m - scoop.pocket_depth_m / 2.0,
    )
    scoop_engage_offset_m = scoop.base_x_m + CUBE_SIZE_M / 2.0 + SCOOP_ENGAGE_MARGIN_M
    scoop_min_ahead_m = DEFAULT_SCOOP_MIN_AHEAD_M
    scoop_max_ahead_m = scoop.tip_x_m + SCOOP_CAPTURE_EXTRA_AHEAD_M
    deliver_scoop_max_ahead_m = scoop.tip_x_m + SCOOP_DELIVER_EXTRA_AHEAD_M
    scoop_max_lateral_m = scoop.max_half_width_m
    deliver_scoop_max_lateral_m = scoop.max_half_width_m + SCOOP_DELIVER_EXTRA_LATERAL_M
    # Extra reach beyond chassis front determines how early robot center stops during delivery.
    deliver_scoop_reach_m = max(
        0.0,
        scoop.tip_x_m - ROBOT_CHASSIS_LENGTH_M / 2.0,
    )
    deliver_final_push_margin_m = max(
        ROBOT_CHASSIS_LENGTH_M / 2.0,
        scoop.base_x_m,
    )
    red_forward_stop_radius_m = scoop.tip_x_m + SCOOP_RED_STOP_MARGIN_M
    scoop_forward_hazard_half_width_m = scoop.max_half_width_m + CUBE_SIZE_M

    return DerivedScoopParameters(
        corridor_half_width_m=corridor_half_width_m,
        approach_offset_m=approach_offset_m,
        border_approach_offset_m=border_approach_offset_m,
        scoop_engage_offset_m=scoop_engage_offset_m,
        scoop_min_ahead_m=scoop_min_ahead_m,
        scoop_max_ahead_m=scoop_max_ahead_m,
        deliver_scoop_max_ahead_m=deliver_scoop_max_ahead_m,
        scoop_max_lateral_m=scoop_max_lateral_m,
        deliver_scoop_max_lateral_m=deliver_scoop_max_lateral_m,
        deliver_scoop_reach_m=deliver_scoop_reach_m,
        deliver_final_push_margin_m=deliver_final_push_margin_m,
        red_forward_stop_radius_m=red_forward_stop_radius_m,
        scoop_forward_hazard_half_width_m=scoop_forward_hazard_half_width_m,
    )


def compute_traffic_alert_distance_m(
    own_scoop: ScoopGeometry,
    peer_scoop_tip_x_m: float = DEFAULT_PEER_SCOOP_TIP_X_M,
) -> float:
    """Computes P2P traffic alert distance from both robots' front scoop reaches.

    Ensures the alert radius is at least the contract baseline PEER_COLLISION_ALERT_M
    while expanding automatically when either robot mounts a longer scoop.

    Args:
        own_scoop: Own robot ScoopGeometry in meters.
        peer_scoop_tip_x_m: Forward reach of the peer robot's scoop tips in meters.

    Returns:
        Alert distance in meters between robot centers.
    """
    combined_m = own_scoop.tip_x_m + max(0.0, peer_scoop_tip_x_m) + TRAFFIC_SCOOP_MARGIN_M
    return max(
        PEER_COLLISION_ALERT_M,
        combined_m,
    )
