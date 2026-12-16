"""Rear-aware velocity limiter preventing backward exits over the black border tape."""

import math

from fleet_v4_core.arena_map import ArenaMapConfig
from fleet_v4_core.constants import (
    REVERSE_BORDER_SLOW_M,
    REVERSE_BORDER_STOP_M,
)
from fleet_v4_core.types import (
    Pose2D,
    VelocityCmd,
)


def limit_reverse_near_border(
    cmd: VelocityCmd,
    own_pose: Pose2D | None,
    *,
    config: ArenaMapConfig | None = None,
) -> VelocityCmd:
    """Slows and stops backward velocity as the robot rear nears the arena tape.

    Forward commands pass through untouched so pushes into Perry's delivery notch are
    never blocked. The right border at ``x = width_m`` is ignored inside the zone entry
    y-range because the delivery opening has no black tape.

    Args:
        cmd: Body-frame velocity command (``vx_mps``, ``vy_mps`` in m/s, ``wz_radps``
            in rad/s, +x forward along heading).
        own_pose: Robot center pose in the arena frame (meters, radians), or ``None``
            when camera pose is unavailable.
        config: Arena dimensions and zone entry bounds in the arena frame (meters).

    Returns:
        Body-frame VelocityCmd with ``vx_mps`` scaled or zeroed near the border while
        preserving ``vy_mps`` and ``wz_radps``.
    """
    if own_pose is None or cmd.vx_mps >= 0.0:
        return cmd

    cfg = config or ArenaMapConfig()
    rear_reach_m = cfg.geometry.rear_reach_m
    rear_x_m = own_pose.x_m - rear_reach_m * math.cos(own_pose.theta_rad)
    rear_y_m = own_pose.y_m - rear_reach_m * math.sin(own_pose.theta_rad)
    gap_m = _rear_border_gap_m(
        rear_x_m,
        rear_y_m,
        config=cfg,
    )
    if gap_m <= REVERSE_BORDER_STOP_M:
        return VelocityCmd(
            0.0,
            cmd.vy_mps,
            cmd.wz_radps,
        )

    if gap_m >= REVERSE_BORDER_SLOW_M:
        return cmd

    span_m = REVERSE_BORDER_SLOW_M - REVERSE_BORDER_STOP_M
    if span_m <= 0.0:
        return VelocityCmd(
            0.0,
            cmd.vy_mps,
            cmd.wz_radps,
        )

    scale = (gap_m - REVERSE_BORDER_STOP_M) / span_m
    return VelocityCmd(
        cmd.vx_mps * scale,
        cmd.vy_mps,
        cmd.wz_radps,
    )


def _rear_border_gap_m(
    rear_x_m: float,
    rear_y_m: float,
    *,
    config: ArenaMapConfig,
) -> float:
    is_inside_arena = (
        0.0 <= rear_x_m <= config.width_m
        and 0.0 <= rear_y_m <= config.height_m
    )
    if not is_inside_arena:
        return 0.0

    gaps = [
        rear_x_m,
        rear_y_m,
        config.height_m - rear_y_m,
    ]
    is_in_zone_entry_y = config.zone_entry_min_y_m <= rear_y_m <= config.zone_entry_max_y_m
    if not is_in_zone_entry_y:
        gaps.append(config.width_m - rear_x_m)
    return min(gaps)
