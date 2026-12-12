"""Bearing-aware obstacle velocity filter with a 2-second freeze-breaker retreat.

Prevents indefinite robot freezes near red cubes (FLEET_HANDOFF_delivery_3 §2.2):
commands that rotate in place or increase distance to the nearest hazard pass
through freely, and commands blocked at STOP for >= 2.0 s trigger a slow,
border-safe retreat opposite to the hazard bearing.
"""

import logging
import math
from dataclasses import dataclass

from fleet_v3_core.constants import (
    ARENA_HEIGHT_M,
    ARENA_WIDTH_M,
    DEFAULT_OBSTACLE_RETREAT_SPEED_MPS,
    DEFAULT_OBSTACLE_SLOW_SCALE,
    DEFAULT_OBSTACLE_STOP_TIMEOUT_S,
    DEFAULT_STAR_TURN_RADPS,
    HARDWARE_BORDER_MARGIN_M,
    OBSTACLE_HAZARD_CONE_RAD,
    POINT_EPSILON_M,
    RED_SLOW_RADIUS_M,
    RED_STOP_RADIUS_M,
    ObstacleKind,
    ObstacleLevel,
)
from fleet_v3_core.math_utils import wrap_angle
from fleet_v3_core.types import (
    ZERO_VELOCITY_CMD,
    Point2D,
    Pose2D,
    RobotObstacles,
    VelocityCmd,
)

LOGGER = logging.getLogger(__name__)
RETREAT_LOOKAHEAD_S: float = 1.0


@dataclass(frozen=True)
class ObstacleGuardConfig:
    """Thresholds, scaling, and freeze-escape settings for ObstacleGuard."""

    slow_radius_m: float = RED_SLOW_RADIUS_M
    stop_radius_m: float = RED_STOP_RADIUS_M
    slow_scale: float = DEFAULT_OBSTACLE_SLOW_SCALE
    hazard_cone_rad: float = OBSTACLE_HAZARD_CONE_RAD
    stop_timeout_s: float = DEFAULT_OBSTACLE_STOP_TIMEOUT_S
    retreat_speed_mps: float = DEFAULT_OBSTACLE_RETREAT_SPEED_MPS
    fallback_turn_radps: float = DEFAULT_STAR_TURN_RADPS
    border_margin_m: float = HARDWARE_BORDER_MARGIN_M
    arena_width_m: float = ARENA_WIDTH_M
    arena_height_m: float = ARENA_HEIGHT_M


@dataclass(frozen=True)
class HazardSummary:
    """Nearest active hazard resolved in the robot's body frame."""

    level: ObstacleLevel
    kind: str
    dist_m: float
    bearing_rad: float


@dataclass(frozen=True)
class GuardDecision:
    """Filtered velocity command and diagnostic metadata for telemetry/logs."""

    cmd: VelocityCmd
    level: ObstacleLevel
    nearest_kind: str
    nearest_dist_m: float
    nearest_bearing_rad: float
    is_retreating: bool


CLEAR_HAZARD = HazardSummary(ObstacleLevel.CLEAR, "", -1.0, 0.0)


class ObstacleGuard:
    """Filters velocity commands against red cubes and overhead obstacle radar."""

    def __init__(self, config: ObstacleGuardConfig | None = None) -> None:
        """Initializes with no active stop timer."""
        self._config = config or ObstacleGuardConfig()
        self._stopped_since_s: float | None = None
        self._last_logged_action: tuple[ObstacleLevel, str, bool] | None = None

    def reset(self) -> None:
        """Clears the stop-freeze timer and log deduplication state."""
        self._stopped_since_s = None
        self._last_logged_action = None

    def filter(
        self,
        cmd: VelocityCmd,
        *,
        now_s: float,
        own_pose: Pose2D | None = None,
        radar: RobotObstacles | None = None,
        red_cubes_xy: tuple[Point2D, ...] = (),
    ) -> GuardDecision:
        """Filters cmd so motion toward a close hazard slows, stops, or retreats."""
        hazard = resolve_nearest_hazard(
            own_pose,
            radar=radar,
            red_cubes_xy=red_cubes_xy,
            config=self._config,
        )
        if hazard.level == ObstacleLevel.CLEAR:
            self.reset()
            return _decision_from(cmd, hazard, is_retreating=False)

        if math.hypot(cmd.vx_mps, cmd.vy_mps) <= POINT_EPSILON_M:
            self._stopped_since_s = None
            return _decision_from(cmd, hazard, is_retreating=False)

        if _is_moving_away_from_hazard(cmd, hazard.bearing_rad, self._config):
            self._stopped_since_s = None
            return _decision_from(cmd, hazard, is_retreating=False)

        if hazard.level == ObstacleLevel.SLOW:
            self._stopped_since_s = None
            scaled = VelocityCmd(
                cmd.vx_mps * self._config.slow_scale,
                cmd.vy_mps * self._config.slow_scale,
                cmd.wz_radps,
            )
            self._log_action(hazard, is_retreating=False)
            return _decision_from(scaled, hazard, is_retreating=False)

        return self._handle_stop_level(cmd, hazard, now_s=now_s, own_pose=own_pose)

    def _handle_stop_level(
        self,
        cmd: VelocityCmd,
        hazard: HazardSummary,
        *,
        now_s: float,
        own_pose: Pose2D | None,
    ) -> GuardDecision:
        """Blocks forward motion into STOP hazard and retreats after stop_timeout_s."""
        if self._stopped_since_s is None:
            self._stopped_since_s = now_s

        if max(0.0, now_s - self._stopped_since_s) >= self._config.stop_timeout_s:
            retreat_cmd = _compute_safe_retreat(hazard.bearing_rad, own_pose, self._config)
            self._log_action(hazard, is_retreating=True)
            return _decision_from(retreat_cmd, hazard, is_retreating=True)

        held = (
            ZERO_VELOCITY_CMD
            if abs(cmd.wz_radps) <= POINT_EPSILON_M
            else VelocityCmd(0.0, 0.0, cmd.wz_radps)
        )
        self._log_action(hazard, is_retreating=False)
        return _decision_from(held, hazard, is_retreating=False)

    def _log_action(self, hazard: HazardSummary, *, is_retreating: bool) -> None:
        """Logs obstacle guard interventions whenever level, kind, or retreat changes."""
        key = (hazard.level, hazard.kind, is_retreating)
        if key == self._last_logged_action:
            return

        self._last_logged_action = key
        LOGGER.info(
            "ObstacleGuard level=%s kind=%s dist=%.3fm bearing=%.2frad retreat=%s",
            hazard.level.value,
            hazard.kind or "unknown",
            hazard.dist_m,
            hazard.bearing_rad,
            is_retreating,
        )


def resolve_nearest_hazard(
    own_pose: Pose2D | None,
    *,
    radar: RobotObstacles | None,
    red_cubes_xy: tuple[Point2D, ...],
    config: ObstacleGuardConfig,
) -> HazardSummary:
    """Combines overhead radar and visible red cubes into the most severe hazard."""
    radar_hazard = _hazard_from_radar(radar)
    red_hazard = _hazard_from_red_cubes(own_pose, red_cubes_xy, config)
    return _more_severe_hazard(radar_hazard, red_hazard)


def _hazard_from_radar(radar: RobotObstacles | None) -> HazardSummary:
    """Converts RobotObstacles into a HazardSummary."""
    if radar is None or radar.level == ObstacleLevel.CLEAR or radar.nearest_dist_m < 0.0:
        return CLEAR_HAZARD

    return HazardSummary(
        level=radar.level,
        kind=radar.nearest_kind or ObstacleKind.RED_CUBE.value,
        dist_m=radar.nearest_dist_m,
        bearing_rad=wrap_angle(radar.nearest_bearing_rad),
    )


def _hazard_from_red_cubes(
    own_pose: Pose2D | None,
    red_cubes_xy: tuple[Point2D, ...],
    config: ObstacleGuardConfig,
) -> HazardSummary:
    """Finds the closest red cube within slow_radius_m or stop_radius_m."""
    if own_pose is None or not red_cubes_xy:
        return CLEAR_HAZARD

    best_xy = min(
        red_cubes_xy,
        key=lambda xy: math.hypot(xy[0] - own_pose.x_m, xy[1] - own_pose.y_m),
    )
    best_dist_m = math.hypot(best_xy[0] - own_pose.x_m, best_xy[1] - own_pose.y_m)
    if best_dist_m >= config.slow_radius_m:
        return CLEAR_HAZARD

    level = ObstacleLevel.STOP if best_dist_m < config.stop_radius_m else ObstacleLevel.SLOW
    world_angle_rad = math.atan2(best_xy[1] - own_pose.y_m, best_xy[0] - own_pose.x_m)
    return HazardSummary(
        level=level,
        kind=ObstacleKind.RED_CUBE.value,
        dist_m=best_dist_m,
        bearing_rad=wrap_angle(world_angle_rad - own_pose.theta_rad),
    )


def _more_severe_hazard(first: HazardSummary, second: HazardSummary) -> HazardSummary:
    """Selects the hazard with higher ObstacleLevel severity, breaking ties by distance."""
    rank = {ObstacleLevel.CLEAR: 0, ObstacleLevel.SLOW: 1, ObstacleLevel.STOP: 2}
    if rank[first.level] != rank[second.level]:
        return first if rank[first.level] > rank[second.level] else second
    if rank[first.level] == 0:
        return CLEAR_HAZARD

    return first if first.dist_m <= second.dist_m else second


def _is_moving_away_from_hazard(
    cmd: VelocityCmd,
    bearing_rad: float,
    config: ObstacleGuardConfig,
) -> bool:
    """Returns True when cmd's linear vector points outside the hazard cone."""
    toward_mps = cmd.vx_mps * math.cos(bearing_rad) + cmd.vy_mps * math.sin(bearing_rad)
    if toward_mps <= 0.0:
        return True

    cmd_angle_rad = math.atan2(cmd.vy_mps, cmd.vx_mps)
    return abs(wrap_angle(cmd_angle_rad - bearing_rad)) > config.hazard_cone_rad


def _compute_safe_retreat(
    bearing_rad: float,
    own_pose: Pose2D | None,
    config: ObstacleGuardConfig,
) -> VelocityCmd:
    """Computes a slow retreat opposite to bearing_rad, staying inside border margins."""
    rx_body = -config.retreat_speed_mps * math.cos(bearing_rad)
    ry_body = -config.retreat_speed_mps * math.sin(bearing_rad)
    if own_pose is None:
        return VelocityCmd(rx_body, ry_body, 0.0)

    cos_t = math.cos(own_pose.theta_rad)
    sin_t = math.sin(own_pose.theta_rad)
    vx_w = rx_body * cos_t - ry_body * sin_t
    vy_w = rx_body * sin_t + ry_body * cos_t
    vx_w = _clamp_retreat_axis(
        own_pose.x_m,
        vx_w,
        max_m=config.arena_width_m,
        margin_m=config.border_margin_m,
    )
    vy_w = _clamp_retreat_axis(
        own_pose.y_m,
        vy_w,
        max_m=config.arena_height_m,
        margin_m=config.border_margin_m,
    )

    if math.hypot(vx_w, vy_w) <= POINT_EPSILON_M:
        turn_dir = -1.0 if bearing_rad >= 0.0 else 1.0
        return VelocityCmd(0.0, 0.0, turn_dir * config.fallback_turn_radps)

    return VelocityCmd(cos_t * vx_w + sin_t * vy_w, -sin_t * vx_w + cos_t * vy_w, 0.0)


def _clamp_retreat_axis(
    pos_m: float,
    vel_mps: float,
    *,
    max_m: float,
    margin_m: float,
) -> float:
    next_m = pos_m + vel_mps * RETREAT_LOOKAHEAD_S
    hits_low = next_m < margin_m and vel_mps < 0.0
    hits_high = next_m > max_m - margin_m and vel_mps > 0.0
    return 0.0 if (hits_low or hits_high) else vel_mps


def _decision_from(
    cmd: VelocityCmd,
    hazard: HazardSummary,
    *,
    is_retreating: bool,
) -> GuardDecision:
    """Packages a VelocityCmd and HazardSummary into a GuardDecision."""
    return GuardDecision(
        cmd=cmd,
        level=hazard.level,
        nearest_kind=hazard.kind,
        nearest_dist_m=hazard.dist_m,
        nearest_bearing_rad=hazard.bearing_rad,
        is_retreating=is_retreating,
    )
