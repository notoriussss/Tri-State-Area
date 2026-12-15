"""Decentralized P2P traffic coordination, navigation-light rules, and zone exclusion.

Implements the right-of-way rules from docs/architecture.md:
1. Restricted maneuverability: DELIVER/LEAVE > PUSH/REQUEST_ZONE > empty transit.
2. Same priority: see red (peer on starboard/right) -> yield; see green (peer on
   port/left) -> hold course; head-on -> validated starboard sidestep (-vy body);
   overtaking -> rear robot yields.
3. Zone exclusion (0.55 m): stay clear of Perry's notch while the peer holds it.
4. Deadlock breaker: after 2.5 s waiting, perform a validated safe straight reverse.
"""

import math
from dataclasses import dataclass, field

from fleet_v3_core.arena_map import (
    ArenaMapConfig,
    is_point_in_safe_arena,
)
from fleet_v3_core.constants import (
    DEFAULT_DEADLOCK_REVERSE_DISTANCE_M,
    DEFAULT_DEADLOCK_REVERSE_SPEED_MPS,
    DEFAULT_DEADLOCK_TIMEOUT_S,
    DEFAULT_DELIVER_SLOT_Y_M,
    DEFAULT_SIDESTEP_DISTANCE_M,
    DEFAULT_SIDESTEP_SPEED_MPS,
    PEER_COLLISION_ALERT_M,
    PEER_PLAN_TIMEOUT_S,
    TRAFFIC_CROSSING_MAX_BEARING_RAD,
    TRAFFIC_HEAD_ON_CONE_RAD,
    TRAFFIC_HEAD_ON_HEADING_TOL_RAD,
    TRAFFIC_OVERTAKING_CONE_RAD,
    TRAFFIC_OVERTAKING_HEADING_TOL_RAD,
    ZONE_CLEAR_STEP_M,
    ZONE_EXCLUSION_RADIUS_M,
    ZONE_GREEN_LINE_X_M,
    ZONE_NOTCH_CLEAR_X_M,
    PlannerState,
    RobotName,
    TrafficAction,
    TrafficSituation,
)
from fleet_v3_core.math_utils import wrap_angle
from fleet_v3_core.motion import pure_strafe, pure_straight
from fleet_v3_core.types import (
    PlanSnapshot,
    Point2D,
    Pose2D,
    VelocityCmd,
)

STATE_PRIORITY: dict[PlannerState, int] = {
    PlannerState.LEAVE: 3,
    PlannerState.DELIVER: 3,
    PlannerState.PUSH: 2,
    PlannerState.REQUEST_ZONE: 2,
}
URGENT_DISTANCE_RATIO: float = 0.80
HARD_PEER_STOP_M: float = 0.24
ZONE_COMMITTED_STATES: tuple[PlannerState, ...] = (
    PlannerState.REQUEST_ZONE,
    PlannerState.DELIVER,
    PlannerState.LEAVE,
)


@dataclass(frozen=True)
class CoordinationConfig:
    """Distances, cones, speeds, and deadlock timeouts for P2P coordination."""

    robot_name: str
    alert_distance_m: float = PEER_COLLISION_ALERT_M
    zone_exclusion_m: float = ZONE_EXCLUSION_RADIUS_M
    head_on_cone_rad: float = TRAFFIC_HEAD_ON_CONE_RAD
    head_on_heading_tol_rad: float = TRAFFIC_HEAD_ON_HEADING_TOL_RAD
    overtaking_cone_rad: float = TRAFFIC_OVERTAKING_CONE_RAD
    overtaking_heading_tol_rad: float = TRAFFIC_OVERTAKING_HEADING_TOL_RAD
    crossing_max_bearing_rad: float = TRAFFIC_CROSSING_MAX_BEARING_RAD
    sidestep_distance_m: float = DEFAULT_SIDESTEP_DISTANCE_M
    sidestep_speed_mps: float = DEFAULT_SIDESTEP_SPEED_MPS
    deadlock_timeout_s: float = DEFAULT_DEADLOCK_TIMEOUT_S
    deadlock_reverse_distance_m: float = DEFAULT_DEADLOCK_REVERSE_DISTANCE_M
    deadlock_reverse_speed_mps: float = DEFAULT_DEADLOCK_REVERSE_SPEED_MPS
    peer_plan_timeout_s: float = PEER_PLAN_TIMEOUT_S
    arena: ArenaMapConfig = field(default_factory=ArenaMapConfig)


@dataclass(frozen=True)
class CoordinationDecision:
    """Traffic right-of-way output consumed by CollectorStateMachine."""

    situation: TrafficSituation
    action: TrafficAction
    must_wait: bool
    evasion_cmd: VelocityCmd | None
    peer_distance_m: float


class PeerCoordinator:
    """Evaluates decentralized P2P right-of-way, zone exclusion, and deadlocks."""

    def __init__(self, config: CoordinationConfig) -> None:
        """Initializes with no active deadlock timer."""
        self._cfg = config
        self._blocked_since_s: float | None = None

    def reset(self) -> None:
        """Clears any active deadlock wait timer."""
        self._blocked_since_s = None

    def evaluate(
        self,
        own_pose: Pose2D,
        peer_pose: Pose2D | None,
        *,
        own_state: PlannerState,
        now_s: float,
        red_cubes_xy: tuple[Point2D, ...] = (),
        peer_plan: PlanSnapshot | None = None,
        zone_occupant: str = "",
        overhead_alert: bool = False,
        is_peer_offline: bool = False,
    ) -> CoordinationDecision:
        """Evaluates zone exclusion and peer proximity right-of-way for one tick."""
        peer_state = _fresh_peer_state(peer_plan, now_s, self._cfg.peer_plan_timeout_s)
        if self._should_exclude_zone(
            own_pose,
            own_state=own_state,
            peer_state=peer_state,
            zone_occupant=zone_occupant,
        ):
            self._blocked_since_s = None
            return self._resolve_zone_exclusion(
                own_pose,
                peer_pose,
                own_state=own_state,
                red_cubes_xy=red_cubes_xy,
            )

        if peer_pose is None:
            self.reset()
            return _clear_decision(-1.0)

        dist_m = math.hypot(peer_pose.x_m - own_pose.x_m, peer_pose.y_m - own_pose.y_m)
        is_peer_stopped = peer_state == PlannerState.STOPPED
        if is_peer_offline or is_peer_stopped:
            self.reset()
            return _clear_decision(dist_m)

        if dist_m >= self._cfg.alert_distance_m and not overhead_alert:
            self.reset()
            return _clear_decision(dist_m)

        own_prio = STATE_PRIORITY.get(own_state, 1)
        peer_prio = STATE_PRIORITY.get(peer_state, 1)

        if own_prio > peer_prio:
            self.reset()
            return CoordinationDecision(
                situation=TrafficSituation.HOLD_PRIORITY,
                action=TrafficAction.HOLD_COURSE,
                must_wait=False,
                evasion_cmd=None,
                peer_distance_m=dist_m,
            )

        if own_prio < peer_prio:
            return self._yield_or_evade(
                own_pose,
                TrafficSituation.SEE_RED,
                dist_m,
                peer_pose=peer_pose,
                now_s=now_s,
                red_cubes_xy=red_cubes_xy,
                prefer_sidestep=True,
            )

        return self._evaluate_equal_priority(
            own_pose,
            peer_pose,
            dist_m=dist_m,
            now_s=now_s,
            red_cubes_xy=red_cubes_xy,
        )

    def _should_exclude_zone(
        self,
        own_pose: Pose2D,
        *,
        own_state: PlannerState,
        peer_state: PlannerState,
        zone_occupant: str,
    ) -> bool:
        is_zone_committed = own_state in (PlannerState.DELIVER, PlannerState.LEAVE)
        is_idle_retreating = (
            own_state == PlannerState.IDLE and own_pose.x_m <= ZONE_NOTCH_CLEAR_X_M
        )
        is_peer_in_zone = (
            (bool(zone_occupant) and zone_occupant != self._cfg.robot_name)
            or peer_state in ZONE_COMMITTED_STATES
        )
        is_tie_yield = (
            own_state == PlannerState.REQUEST_ZONE
            and peer_state == PlannerState.REQUEST_ZONE
            and self._cfg.robot_name != RobotName.FERB.value
        )
        notch_dist_m = math.hypot(
            ZONE_GREEN_LINE_X_M - own_pose.x_m,
            DEFAULT_DELIVER_SLOT_Y_M - own_pose.y_m,
        )
        return (
            is_peer_in_zone
            and not is_zone_committed
            and not is_idle_retreating
            and not is_tie_yield
            and notch_dist_m <= self._cfg.zone_exclusion_m
        )

    def _resolve_zone_exclusion(
        self,
        own_pose: Pose2D,
        peer_pose: Pose2D | None,
        *,
        own_state: PlannerState,
        red_cubes_xy: tuple[Point2D, ...],
    ) -> CoordinationDecision:
        dist_m = _peer_dist(own_pose, peer_pose)
        is_carrying = own_state in (PlannerState.PUSH, PlannerState.REQUEST_ZONE)
        is_peer_close = peer_pose is not None and dist_m < self._cfg.alert_distance_m
        is_blocking_notch = own_pose.x_m > ZONE_NOTCH_CLEAR_X_M
        should_clear = not is_carrying and (is_peer_close or is_blocking_notch)
        clear_step = (
            _pick_zone_clear_step(
                own_pose,
                peer_pose,
                red_cubes_xy=red_cubes_xy,
                cfg=self._cfg,
            )
            if should_clear
            else None
        )
        if clear_step is not None:
            return CoordinationDecision(
                situation=TrafficSituation.ZONE_EXCLUSION,
                action=TrafficAction.CLEAR_ZONE,
                must_wait=False,
                evasion_cmd=clear_step,
                peer_distance_m=dist_m,
            )

        return CoordinationDecision(
            situation=TrafficSituation.ZONE_EXCLUSION,
            action=TrafficAction.WAIT,
            must_wait=True,
            evasion_cmd=None,
            peer_distance_m=dist_m,
        )

    def _evaluate_equal_priority(
        self,
        own_pose: Pose2D,
        peer_pose: Pose2D,
        *,
        dist_m: float,
        now_s: float,
        red_cubes_xy: tuple[Point2D, ...],
    ) -> CoordinationDecision:
        bearing_rad = wrap_angle(
            math.atan2(peer_pose.y_m - own_pose.y_m, peer_pose.x_m - own_pose.x_m)
            - own_pose.theta_rad
        )
        if abs(bearing_rad) > self._cfg.crossing_max_bearing_rad:
            self.reset()
            return _clear_decision(dist_m)

        heading_diff_rad = abs(wrap_angle(peer_pose.theta_rad - own_pose.theta_rad))
        is_head_on = (
            abs(bearing_rad) <= self._cfg.head_on_cone_rad
            and abs(math.pi - heading_diff_rad) <= self._cfg.head_on_heading_tol_rad
        )
        if is_head_on:
            return self._resolve_head_on(
                own_pose,
                dist_m,
                peer_pose=peer_pose,
                now_s=now_s,
                red_cubes_xy=red_cubes_xy,
            )

        is_overtaking = (
            dist_m < self._cfg.alert_distance_m * URGENT_DISTANCE_RATIO
            and abs(bearing_rad) <= self._cfg.overtaking_cone_rad
            and heading_diff_rad <= self._cfg.overtaking_heading_tol_rad
        )
        if is_overtaking:
            return self._yield_or_evade(
                own_pose,
                TrafficSituation.OVERTAKING,
                dist_m,
                peer_pose=peer_pose,
                now_s=now_s,
                red_cubes_xy=red_cubes_xy,
                prefer_sidestep=True,
            )

        if bearing_rad < 0.0:
            # Peer on starboard (right): we see its red navigation light -> yield.
            return self._yield_or_evade(
                own_pose,
                TrafficSituation.SEE_RED,
                dist_m,
                peer_pose=peer_pose,
                now_s=now_s,
                red_cubes_xy=red_cubes_xy,
                prefer_sidestep=False,
            )

        # Hard close-range bubble: never drive forward into a peer closer than 0.24 m.
        if dist_m < HARD_PEER_STOP_M and abs(bearing_rad) < math.pi / 2.0:
            return self._wait_or_deadlock(
                own_pose,
                TrafficSituation.SEE_RED,
                dist_m,
                peer_pose=peer_pose,
                now_s=now_s,
                red_cubes_xy=red_cubes_xy,
            )

        # Peer on port (left): we see its green navigation light -> hold course.
        self.reset()
        return CoordinationDecision(
            situation=TrafficSituation.SEE_GREEN,
            action=TrafficAction.HOLD_COURSE,
            must_wait=False,
            evasion_cmd=None,
            peer_distance_m=dist_m,
        )

    def _resolve_head_on(
        self,
        own_pose: Pose2D,
        dist_m: float,
        *,
        peer_pose: Pose2D | None,
        now_s: float,
        red_cubes_xy: tuple[Point2D, ...],
    ) -> CoordinationDecision:
        if _is_body_step_safe(
            own_pose,
            (0.0, -self._cfg.sidestep_distance_m),
            red_cubes_xy=red_cubes_xy,
            arena=self._cfg.arena,
            peer_pose=peer_pose,
        ):
            self.reset()
            return CoordinationDecision(
                situation=TrafficSituation.HEAD_ON,
                action=TrafficAction.SIDESTEP_STARBOARD,
                must_wait=False,
                evasion_cmd=pure_strafe(-1.0, self._cfg.sidestep_speed_mps),
                peer_distance_m=dist_m,
            )

        # Starboard blocked: Ferb yields by tie-break; Phineas holds unless urgently close.
        is_urgent = dist_m < self._cfg.alert_distance_m * URGENT_DISTANCE_RATIO
        if self._cfg.robot_name != RobotName.FERB.value and not is_urgent:
            self.reset()
            return CoordinationDecision(
                situation=TrafficSituation.HEAD_ON,
                action=TrafficAction.HOLD_COURSE,
                must_wait=False,
                evasion_cmd=None,
                peer_distance_m=dist_m,
            )

        return self._wait_or_deadlock(
            own_pose,
            TrafficSituation.HEAD_ON,
            dist_m,
            peer_pose=peer_pose,
            now_s=now_s,
            red_cubes_xy=red_cubes_xy,
        )

    def _yield_or_evade(
        self,
        own_pose: Pose2D,
        situation: TrafficSituation,
        dist_m: float,
        *,
        peer_pose: Pose2D | None,
        now_s: float,
        red_cubes_xy: tuple[Point2D, ...],
        prefer_sidestep: bool,
    ) -> CoordinationDecision:
        if prefer_sidestep and _is_body_step_safe(
            own_pose,
            (0.0, -self._cfg.sidestep_distance_m),
            red_cubes_xy=red_cubes_xy,
            arena=self._cfg.arena,
            peer_pose=peer_pose,
        ):
            self.reset()
            return CoordinationDecision(
                situation=situation,
                action=TrafficAction.SIDESTEP_STARBOARD,
                must_wait=False,
                evasion_cmd=pure_strafe(-1.0, self._cfg.sidestep_speed_mps),
                peer_distance_m=dist_m,
            )

        return self._wait_or_deadlock(
            own_pose,
            situation,
            dist_m,
            peer_pose=peer_pose,
            now_s=now_s,
            red_cubes_xy=red_cubes_xy,
        )

    def _wait_or_deadlock(
        self,
        own_pose: Pose2D,
        situation: TrafficSituation,
        dist_m: float,
        *,
        peer_pose: Pose2D | None,
        now_s: float,
        red_cubes_xy: tuple[Point2D, ...],
    ) -> CoordinationDecision:
        if self._blocked_since_s is None:
            self._blocked_since_s = now_s

        if max(0.0, now_s - self._blocked_since_s) >= self._cfg.deadlock_timeout_s:
            escape_cmd = _pick_deadlock_escape(
                own_pose,
                peer_pose,
                red_cubes_xy=red_cubes_xy,
                cfg=self._cfg,
            )
            if escape_cmd is not None:
                return CoordinationDecision(
                    situation=situation,
                    action=TrafficAction.DEADLOCK_REVERSE,
                    must_wait=False,
                    evasion_cmd=escape_cmd,
                    peer_distance_m=dist_m,
                )

        return CoordinationDecision(
            situation=situation,
            action=TrafficAction.WAIT,
            must_wait=True,
            evasion_cmd=None,
            peer_distance_m=dist_m,
        )


def _pick_deadlock_escape(
    own_pose: Pose2D,
    peer_pose: Pose2D | None,
    *,
    red_cubes_xy: tuple[Point2D, ...],
    cfg: CoordinationConfig,
) -> VelocityCmd | None:
    """Picks straight reverse if clear, else the safest cardinal step away from peer."""
    if _is_body_step_safe(
        own_pose,
        (-cfg.deadlock_reverse_distance_m, 0.0),
        red_cubes_xy=red_cubes_xy,
        arena=cfg.arena,
        peer_pose=peer_pose,
    ):
        return pure_straight(-cfg.deadlock_reverse_speed_mps)

    step = ZONE_CLEAR_STEP_M
    speed = cfg.deadlock_reverse_speed_mps
    candidates = (
        ((-step, 0.0), pure_straight(-speed)),
        ((0.0, -step), pure_strafe(-1.0, speed)),
        ((0.0, step), pure_strafe(1.0, speed)),
        ((step, 0.0), pure_straight(speed)),
    )
    best_cmd: VelocityCmd | None = None
    best_dist = -1.0
    for delta_xy, cmd in candidates:
        if not _is_body_step_safe(
            own_pose,
            delta_xy,
            red_cubes_xy=red_cubes_xy,
            arena=cfg.arena,
            peer_pose=peer_pose,
        ):
            continue
        end_x, end_y = _project_body_step(own_pose, delta_xy)
        peer_d = (
            math.hypot(peer_pose.x_m - end_x, peer_pose.y_m - end_y)
            if peer_pose is not None
            else 0.0
        )
        if peer_d > best_dist:
            best_dist = peer_d
            best_cmd = cmd
    return best_cmd


def _notch_dist(xy: Point2D) -> float:
    return math.hypot(ZONE_GREEN_LINE_X_M - xy[0], DEFAULT_DELIVER_SLOT_Y_M - xy[1])


def _pick_zone_clear_step(
    own_pose: Pose2D,
    peer_pose: Pose2D | None,
    *,
    red_cubes_xy: tuple[Point2D, ...],
    cfg: CoordinationConfig,
) -> VelocityCmd | None:
    """Picks the safe single-axis step that best clears the notch and the peer.

    Only sidestep and reverse used to be tried, so an empty robot boxed in by a red cube
    and the peer waited in the delivering robot's path. Any of the four body steps may be
    used now, as long as it does not bring the robot closer to the notch.
    """
    step = ZONE_CLEAR_STEP_M
    speed = cfg.sidestep_speed_mps
    candidates = (
        ((-step, 0.0), pure_straight(-speed)),
        ((0.0, -step), pure_strafe(-1.0, speed)),
        ((0.0, step), pure_strafe(1.0, speed)),
        ((step, 0.0), pure_straight(speed)),
    )
    start_notch_m = _notch_dist((own_pose.x_m, own_pose.y_m))
    best_cmd: VelocityCmd | None = None
    best_score = -math.inf
    for delta_xy, cmd in candidates:
        end_xy = _project_body_step(own_pose, delta_xy)
        is_moving_away = _notch_dist(end_xy) >= start_notch_m
        is_safe = is_moving_away and _is_body_step_safe(
            own_pose,
            delta_xy,
            red_cubes_xy=red_cubes_xy,
            arena=cfg.arena,
            peer_pose=peer_pose,
        )
        if not is_safe:
            continue
        peer_m = 0.0 if peer_pose is None else math.hypot(
            peer_pose.x_m - end_xy[0],
            peer_pose.y_m - end_xy[1],
        )
        score = _notch_dist(end_xy) + peer_m
        if score > best_score:
            best_score = score
            best_cmd = cmd
    return best_cmd


def _project_body_step(own_pose: Pose2D, body_delta_xy: Point2D) -> Point2D:
    cos_t = math.cos(own_pose.theta_rad)
    sin_t = math.sin(own_pose.theta_rad)
    return (
        own_pose.x_m + body_delta_xy[0] * cos_t - body_delta_xy[1] * sin_t,
        own_pose.y_m + body_delta_xy[0] * sin_t + body_delta_xy[1] * cos_t,
    )


def _is_body_step_safe(
    own_pose: Pose2D,
    body_delta_xy: Point2D,
    *,
    red_cubes_xy: tuple[Point2D, ...],
    arena: ArenaMapConfig,
    peer_pose: Pose2D | None = None,
) -> bool:
    """Validates a projected body-frame step against borders, red cubes, and peer."""
    cos_t = math.cos(own_pose.theta_rad)
    sin_t = math.sin(own_pose.theta_rad)
    end_x = own_pose.x_m + body_delta_xy[0] * cos_t - body_delta_xy[1] * sin_t
    end_y = own_pose.y_m + body_delta_xy[0] * sin_t + body_delta_xy[1] * cos_t
    if not is_point_in_safe_arena((end_x, end_y), config=arena):
        return False

    if peer_pose is not None:
        cur_peer_m = math.hypot(peer_pose.x_m - own_pose.x_m, peer_pose.y_m - own_pose.y_m)
        end_peer_m = math.hypot(peer_pose.x_m - end_x, peer_pose.y_m - end_y)
        if end_peer_m < HARD_PEER_STOP_M and end_peer_m < cur_peer_m:
            return False

    return all(
        math.hypot(end_x - rx, end_y - ry) >= arena.red_clearance_m
        for rx, ry in red_cubes_xy
    )


def _fresh_peer_state(
    peer_plan: PlanSnapshot | None,
    now_s: float,
    timeout_s: float,
) -> PlannerState:
    if peer_plan is None or (now_s - peer_plan.received_at_s) > timeout_s:
        return PlannerState.IDLE
    return peer_plan.state


def _peer_dist(own_pose: Pose2D, peer_pose: Pose2D | None) -> float:
    if peer_pose is None:
        return -1.0
    return math.hypot(peer_pose.x_m - own_pose.x_m, peer_pose.y_m - own_pose.y_m)


def _clear_decision(dist_m: float) -> CoordinationDecision:
    return CoordinationDecision(
        situation=TrafficSituation.CLEAR,
        action=TrafficAction.HOLD_COURSE,
        must_wait=False,
        evasion_cmd=None,
        peer_distance_m=dist_m,
    )
