"""Scoop-aware rotation guard preventing in-zone sweeping of delivered cubes."""

import math

from fleet_v4_core.types import ArenaMapConfig
from fleet_v4_core.constants import (
    POINT_EPSILON_M,
    ZONE_NO_ROTATE_MARGIN_M,
    ZONE_NO_ROTATE_NOTCH_MARGIN_M,
    ZONE_NO_ROTATE_Y_PAD_M,
    ZONE_RETREAT_SPEED_MPS,
)
from fleet_v4_core.types import (
    Pose2D,
    VelocityCmd,
)


def is_scoop_in_protected_zone(
    own_pose: Pose2D,
    *,
    config: ArenaMapConfig | None = None,
) -> bool:
    """Returns True when the scoop tip or robot center is inside the delivery guard area.

    Args:
        own_pose: Robot center pose in the arena frame (meters, radians).
        config: Arena and delivery zone bounds in the arena frame (meters).

    Returns:
        True when rotating at ``own_pose`` could sweep cubes inside Perry's zone.
    """
    cfg = config or ArenaMapConfig()
    scoop_tip_x_m = cfg.geometry.scoop_tip_x_m
    scoop_x_m = own_pose.x_m + scoop_tip_x_m * math.cos(own_pose.theta_rad)
    scoop_y_m = own_pose.y_m + scoop_tip_x_m * math.sin(own_pose.theta_rad)
    min_y_m = cfg.zone_min_y_m - ZONE_NO_ROTATE_Y_PAD_M
    max_y_m = cfg.zone_max_y_m + ZONE_NO_ROTATE_Y_PAD_M
    is_scoop_in_zone = (
        scoop_x_m >= cfg.zone_green_line_x_m - ZONE_NO_ROTATE_MARGIN_M
        and min_y_m <= scoop_y_m <= max_y_m
    )
    is_center_in_notch = (
        own_pose.x_m >= cfg.width_m - ZONE_NO_ROTATE_NOTCH_MARGIN_M
        and min_y_m <= own_pose.y_m <= max_y_m
    )
    return is_scoop_in_zone or is_center_in_notch


def guard_zone_rotation(
    cmd: VelocityCmd,
    own_pose: Pose2D | None,
    *,
    config: ArenaMapConfig | None = None,
) -> VelocityCmd:
    """Blocks rotation inside the manipulator area and retreats straight on pure turns.

    Args:
        cmd: Body-frame velocity command (``vx_mps``, ``vy_mps`` in m/s, ``wz_radps``
            in rad/s, +x forward along heading).
        own_pose: Robot center pose in the arena frame (meters, radians), or ``None``
            when camera pose is unavailable.
        config: Arena and delivery zone bounds in the arena frame (meters).

    Returns:
        Unchanged ``cmd`` when outside the protected zone or ``wz_radps == 0``, a slow
        straight reverse command when an in-place turn is requested inside the zone, or
        ``cmd`` with ``wz_radps`` zeroed when linear translation is also present.
    """
    if own_pose is None or abs(cmd.wz_radps) <= POINT_EPSILON_M:
        return cmd

    if not is_scoop_in_protected_zone(own_pose, config=config):
        return cmd

    is_in_place_turn = (
        abs(cmd.vx_mps) <= POINT_EPSILON_M
        and abs(cmd.vy_mps) <= POINT_EPSILON_M
    )
    if is_in_place_turn:
        return VelocityCmd(
            -ZONE_RETREAT_SPEED_MPS,
            0.0,
            0.0,
        )

    return VelocityCmd(
        cmd.vx_mps,
        cmd.vy_mps,
        0.0,
    )
