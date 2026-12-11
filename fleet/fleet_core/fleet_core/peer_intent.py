"""Interprets fresh empty hold intentions without claiming physical immobility."""

import math

from fleet_core.constants import (
    DEFAULT_ANGLE_DEADBAND_RAD,
    DEFAULT_POS_DEADBAND_M,
    PEER_PLAN_TIMEOUT_S,
    ROBOT_CHASSIS_LENGTH_M,
    ROBOT_CHASSIS_WIDTH_M,
    PlannerState,
    RobotName,
)
from fleet_core.math_utils import wrap_angle
from fleet_core.types import PlanSnapshot, Pose2D

HOLD_PEER_CLEARANCE_M = (
    math.hypot(ROBOT_CHASSIS_LENGTH_M, ROBOT_CHASSIS_WIDTH_M) + DEFAULT_POS_DEADBAND_M
)


def advertises_empty_hold(
    peer_pose: Pose2D,
    peer_plan: PlanSnapshot | None,
    now_s: float,
    *,
    own_name: str,
) -> bool:
    """Recognizes an empty, stationary intention close to the observed peer pose.

    This only refines soft traffic planning. Actual commands must still pass the
    independent peer swept-motion guard with its maximum peer speed assumption.
    A hold plan is not proof that the peer cannot move before its next message.
    """
    if peer_plan is None or not peer_plan.path:
        return False
    expected_peer = (
        RobotName.FERB.value if own_name == RobotName.PHINEAS.value else RobotName.PHINEAS.value
    )
    if (
        own_name not in (RobotName.PHINEAS.value, RobotName.FERB.value)
        or peer_plan.name != expected_peer
        or peer_plan.target_cube_id != 0
        or peer_plan.state not in (PlannerState.PARKED, PlannerState.WAIT)
    ):
        return False
    age_s = now_s - peer_plan.received_at_s
    pose_values = (peer_pose.x_m, peer_pose.y_m, peer_pose.theta_rad)
    target = peer_plan.target_pose
    target_values = (target.x_m, target.y_m, target.theta_rad)
    if not all(math.isfinite(value) for value in (*pose_values, *target_values, age_s)):
        return False
    if not 0.0 <= age_s <= PEER_PLAN_TIMEOUT_S:
        return False
    if abs(wrap_angle(target.theta_rad - peer_pose.theta_rad)) > DEFAULT_ANGLE_DEADBAND_RAD:
        return False
    return all(
        math.dist((peer_pose.x_m, peer_pose.y_m), point) <= DEFAULT_POS_DEADBAND_M
        for point in (*peer_plan.path, (target.x_m, target.y_m))
    )
