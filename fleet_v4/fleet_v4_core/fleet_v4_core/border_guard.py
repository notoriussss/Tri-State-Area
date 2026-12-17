"""Rear-aware velocity limiter preventing backward exits over the black border tape."""

import math

from fleet_v4_core.arena_map import ArenaMapConfig
from fleet_v4_core.constants import (
    REVERSE_BORDER_SLOW_M,
    REVERSE_BORDER_STOP_M,
    ZONE_NOTCH_BACKSTOP_X_M,
)
from fleet_v4_core.types import (
    Pose2D,
    VelocityCmd,
)


def limit_reverse_near_border(
    cmd: VelocityCmd,
    own_pose: Pose2D | None,
    *,
    allow_zone_notch: bool = True,
    config: ArenaMapConfig | None = None,
) -> VelocityCmd:
    """Slows and stops backward velocity as any rear corner nears the arena tape.

    Forward commands pass through untouched so pushes into Perry's delivery notch are
    never blocked. The right border at ``x = width_m`` is replaced by the notch back cap
    only for rear points inside ``[zone_min_y_m, zone_max_y_m]`` when ``allow_zone_notch``
    is enabled.

    Args:
        cmd: Body-frame velocity command (``vx_mps``, ``vy_mps`` in m/s, ``wz_radps``
            in rad/s, +x forward along heading).
        own_pose: Robot center pose in the arena frame (meters, radians), or ``None``
            when camera pose is unavailable.
        allow_zone_notch: Whether rear corners inside the notch opening may pass ``width_m``.
        config: Arena dimensions and zone bounds in the arena frame (meters).

    Returns:
        Body-frame VelocityCmd with ``vx_mps`` scaled or zeroed near the border while
        preserving ``vy_mps`` and ``wz_radps``.
    """
    if own_pose is None or cmd.vx_mps >= 0.0:
        return cmd

    cfg = config or ArenaMapConfig()
    rear_reach_m = cfg.geometry.rear_reach_m
    half_width_m = cfg.geometry.body_width_m / 2.0
    cos_t = math.cos(own_pose.theta_rad)
    sin_t = math.sin(own_pose.theta_rad)
    rear_offsets = (
        (-rear_reach_m, 0.0),
        (-rear_reach_m, half_width_m),
        (-rear_reach_m, -half_width_m),
    )
    gap_m = min(
        _rear_border_gap_m(
            own_pose.x_m + bx * cos_t - by * sin_t,
            own_pose.y_m + bx * sin_t + by * cos_t,
            allow_zone_notch=allow_zone_notch,
            config=cfg,
        )
        for bx, by in rear_offsets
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
    allow_zone_notch: bool,
    config: ArenaMapConfig,
) -> float:
    is_in_notch_y = config.zone_min_y_m <= rear_y_m <= config.zone_max_y_m
    max_x_m = ZONE_NOTCH_BACKSTOP_X_M if allow_zone_notch and is_in_notch_y else config.width_m
    is_inside_arena = 0.0 <= rear_x_m <= max_x_m and 0.0 <= rear_y_m <= config.height_m
    if not is_inside_arena:
        return 0.0

    gaps = [
        rear_x_m,
        rear_y_m,
        config.height_m - rear_y_m,
        max_x_m - rear_x_m,
    ]
    return min(gaps)
