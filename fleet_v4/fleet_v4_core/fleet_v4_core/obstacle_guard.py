"""Bearing-aware obstacle velocity filter with a 2-second freeze-breaker retreat.

Prevents indefinite robot freezes near red cubes (FLEET_HANDOFF_delivery_3 §2.2):
commands that rotate in place or increase distance to the nearest hazard pass
through freely, and commands blocked at STOP for >= 2.0 s trigger a slow,
border-safe retreat opposite to the hazard bearing.
"""

import logging
import math
from dataclasses import dataclass, field

from fleet_v4_core.constants import (
    ARENA_HEIGHT_M,
    ARENA_WIDTH_M,
    DEFAULT_OBSTACLE_RETREAT_SPEED_MPS,
    DEFAULT_OBSTACLE_SLOW_SCALE,
    DEFAULT_OBSTACLE_STOP_TIMEOUT_S,
    DEFAULT_STAR_TURN_RADPS,
    HARDWARE_BORDER_MARGIN_M,
    OBSTACLE_HAZARD_CONE_RAD,
    OBSTACLE_SWEEP_CONE_RAD,
    PEER_GUARD_STOP_RADIUS_M,
    POINT_EPSILON_M,
    ObstacleKind,
    ObstacleLevel,
)
from fleet_v4_core.footprint_guard import (
    guard_red_footprint,
    red_footprint_gap_m,
    red_retreat_cmd,
)
from fleet_v4_core.math_utils import wrap_angle
from fleet_v4_core.robot_geometry import RobotGeometry
from fleet_v4_core.types import (
    ZERO_VELOCITY_CMD,
    ArenaMapConfig,
    Point2D,
    Pose2D,
    RobotObstacles,
    VelocityCmd,
)

LOGGER = logging.getLogger(__name__)
RETREAT_LOOKAHEAD_S: float = 1.0
# Blue and yellow cubes are pushed on purpose (the carried cube sits in the scoop), and the
# overhead radar reports them as CUBE; visible red cubes are checked against the robot outline.
DEFAULT_IGNORED_RADAR_KINDS: frozenset[str] = frozenset({ObstacleKind.CUBE.value})


@dataclass(frozen=True)
class ObstacleGuardConfig:
    """Thresholds, scaling, and freeze-escape settings for ObstacleGuard."""

    slow_scale: float = DEFAULT_OBSTACLE_SLOW_SCALE
    hazard_cone_rad: float = OBSTACLE_HAZARD_CONE_RAD
    stop_timeout_s: float = DEFAULT_OBSTACLE_STOP_TIMEOUT_S
    retreat_speed_mps: float = DEFAULT_OBSTACLE_RETREAT_SPEED_MPS
    fallback_turn_radps: float = DEFAULT_STAR_TURN_RADPS
    border_margin_m: float = HARDWARE_BORDER_MARGIN_M
    arena_width_m: float = ARENA_WIDTH_M
    arena_height_m: float = ARENA_HEIGHT_M
    ignored_radar_kinds: frozenset[str] = DEFAULT_IGNORED_RADAR_KINDS
    arena: ArenaMapConfig = field(default_factory=ArenaMapConfig)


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
        self._red_blocked_since_s: float | None = None
        self._last_logged_action: tuple[ObstacleLevel, str, bool] | None = None

    def reset(self) -> None:
        """Clears the stop-freeze timers and log deduplication state."""
        self._red_blocked_since_s = None
        self._clear_hazard_stop()

    def _clear_hazard_stop(self) -> None:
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
        ignore_zone: bool = False,
        ignore_robot: bool = False,
    ) -> GuardDecision:
        """Filters cmd so motion toward a close hazard slows, stops, or retreats.

        ``ignore_robot`` drops the radar reading of the peer robot while its pose is known,
        because ``PeerFootprintGuard`` then checks the real outlines of both robots.
        """
        decision = self._filter_hazards(
            cmd,
            now_s=now_s,
            own_pose=own_pose,
            radar=radar,
            ignored_radar_kinds=self._ignored_radar_kinds(
                ignore_zone=ignore_zone,
                ignore_robot=ignore_robot,
                # The radar rates any red cube inside its cone, even beside the driven corridor.
                # With the cubes in view the outline check is exact and takes over.
                ignore_red_cubes=own_pose is not None and bool(red_cubes_xy),
            ),
        )
        if own_pose is None or not red_cubes_xy:
            self._red_blocked_since_s = None
            return decision
        return self._filter_red_cubes(
            decision,
            now_s=now_s,
            own_pose=own_pose,
            red_cubes_xy=red_cubes_xy,
        )

    def _ignored_radar_kinds(
        self,
        *,
        ignore_zone: bool,
        ignore_robot: bool,
        ignore_red_cubes: bool,
    ) -> frozenset[str]:
        ignored_kinds = self._config.ignored_radar_kinds
        if ignore_zone:
            ignored_kinds = ignored_kinds | {
                ObstacleKind.ZONE.value,
                ObstacleKind.WALL.value,
            }
        if ignore_robot:
            ignored_kinds = ignored_kinds | {ObstacleKind.ROBOT.value}
        if ignore_red_cubes:
            ignored_kinds = ignored_kinds | {ObstacleKind.RED_CUBE.value}
        return ignored_kinds

    def _filter_red_cubes(
        self,
        decision: GuardDecision,
        *,
        now_s: float,
        own_pose: Pose2D,
        red_cubes_xy: tuple[Point2D, ...],
    ) -> GuardDecision:
        """Keeps the robot outline off red cubes and backs away when that blocks every axis."""
        geometry = self._config.arena.geometry
        safe_cmd = guard_red_footprint(
            decision.cmd,
            own_pose,
            red_cubes_xy=red_cubes_xy,
            geometry=geometry,
        )
        if safe_cmd == decision.cmd:
            self._red_blocked_since_s = None
            return decision

        hazard = _nearest_red_hazard(own_pose, red_cubes_xy, geometry=geometry)
        if safe_cmd != ZERO_VELOCITY_CMD:
            self._red_blocked_since_s = None
            return _decision_from(safe_cmd, hazard, is_retreating=False)

        if self._red_blocked_since_s is None:
            self._red_blocked_since_s = now_s
        is_retreating = now_s - self._red_blocked_since_s >= self._config.stop_timeout_s
        if is_retreating:
            safe_cmd = red_retreat_cmd(
                own_pose,
                red_cubes_xy=red_cubes_xy,
                speed_mps=self._config.retreat_speed_mps,
                config=self._config.arena,
            )
        self._log_action(hazard, is_retreating=is_retreating)
        return _decision_from(safe_cmd, hazard, is_retreating=is_retreating)

    def _filter_hazards(
        self,
        cmd: VelocityCmd,
        *,
        now_s: float,
        own_pose: Pose2D | None,
        radar: RobotObstacles | None,
        ignored_radar_kinds: frozenset[str],
    ) -> GuardDecision:
        """Slows, stops, or retreats from the overhead radar hazards."""
        hazard = _hazard_from_radar(radar, ignored_radar_kinds)
        if hazard.level == ObstacleLevel.CLEAR:
            self._clear_hazard_stop()
            return _decision_from(cmd, hazard, is_retreating=False)

        safe_cmd = self._strip_unsafe_rotation(cmd, hazard)
        has_linear = math.hypot(safe_cmd.vx_mps, safe_cmd.vy_mps) > POINT_EPSILON_M
        if not has_linear and safe_cmd == ZERO_VELOCITY_CMD:
            return self._handle_stop_level(
                safe_cmd,
                hazard,
                now_s=now_s,
                own_pose=own_pose,
            )

        is_safe_motion = not has_linear or _is_moving_away_from_hazard(
            safe_cmd,
            hazard.bearing_rad,
            self._config,
        )
        if is_safe_motion:
            self._stopped_since_s = None
            return _decision_from(safe_cmd, hazard, is_retreating=False)

        if hazard.level == ObstacleLevel.SLOW:
            scaled = VelocityCmd(
                safe_cmd.vx_mps * self._config.slow_scale,
                safe_cmd.vy_mps * self._config.slow_scale,
                safe_cmd.wz_radps,
            )
            self._stopped_since_s = None
            self._log_action(hazard, is_retreating=False)
            return _decision_from(scaled, hazard, is_retreating=False)

        return self._handle_stop_level(safe_cmd, hazard, now_s=now_s, own_pose=own_pose)

    def _strip_unsafe_rotation(
        self,
        cmd: VelocityCmd,
        hazard: HazardSummary,
    ) -> VelocityCmd:
        if abs(cmd.wz_radps) <= POINT_EPSILON_M:
            return cmd

        if hazard.level != ObstacleLevel.STOP:
            return cmd

        sweep_radius_m = self._config.arena.geometry.scoop_sweep_radius_m
        stop_radius_m = (
            PEER_GUARD_STOP_RADIUS_M
            if hazard.kind == ObstacleKind.ROBOT.value
            else sweep_radius_m
        )
        is_within_scoop_sweep = hazard.dist_m <= sweep_radius_m + stop_radius_m
        if is_within_scoop_sweep and _does_rotation_sweep_hazard(
            cmd.wz_radps,
            hazard.bearing_rad,
        ):
            return VelocityCmd(cmd.vx_mps, cmd.vy_mps, 0.0)
        return cmd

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


def _hazard_from_radar(
    radar: RobotObstacles | None,
    ignored_kinds: frozenset[str],
) -> HazardSummary:
    """Converts RobotObstacles into a HazardSummary, skipping pushable cube kinds."""
    if radar is None or radar.level == ObstacleLevel.CLEAR or radar.nearest_dist_m < 0.0:
        return CLEAR_HAZARD

    if radar.nearest_kind in ignored_kinds:
        return CLEAR_HAZARD

    return HazardSummary(
        level=radar.level,
        kind=radar.nearest_kind or ObstacleKind.RED_CUBE.value,
        dist_m=radar.nearest_dist_m,
        bearing_rad=wrap_angle(radar.nearest_bearing_rad),
    )


def _nearest_red_hazard(
    own_pose: Pose2D,
    red_cubes_xy: tuple[Point2D, ...],
    *,
    geometry: RobotGeometry,
) -> HazardSummary:
    """Describes the red cube with the smallest gap to the robot outline."""
    nearest_xy = min(
        red_cubes_xy,
        key=lambda xy: red_footprint_gap_m(own_pose, (xy,), geometry=geometry),
    )
    dx_m = nearest_xy[0] - own_pose.x_m
    dy_m = nearest_xy[1] - own_pose.y_m
    return HazardSummary(
        level=ObstacleLevel.STOP,
        kind=ObstacleKind.RED_CUBE.value,
        dist_m=math.hypot(dx_m, dy_m),
        bearing_rad=wrap_angle(math.atan2(dy_m, dx_m) - own_pose.theta_rad),
    )


def _does_rotation_sweep_hazard(wz_radps: float, bearing_rad: float) -> bool:
    """Returns True when rotating by wz_radps swings the front scoop toward bearing_rad."""
    if abs(bearing_rad) <= POINT_EPSILON_M or abs(bearing_rad) > OBSTACLE_SWEEP_CONE_RAD:
        return False
    return wz_radps * bearing_rad > 0.0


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
