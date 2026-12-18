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

from fleet_v4_core.arena_map import (
    ArenaMapConfig,
    is_point_in_safe_arena,
)
from fleet_v4_core.border_guard import limit_reverse_near_border
from fleet_v4_core.constants import (
    CLEAR_ESCAPE_SPEED_MPS,
    CLEAR_ESCAPE_STEP_M,
    CLEAR_WEIGHT_BORDER_GAP,
    CLEAR_WEIGHT_GOAL_ALIGN,
    CLEAR_WEIGHT_PEER_GAP,
    CLEAR_WEIGHT_UNLOCK_DIRS,
    DEFAULT_DEADLOCK_REVERSE_DISTANCE_M,
    DEFAULT_DEADLOCK_REVERSE_SPEED_MPS,
    DEFAULT_DEADLOCK_TIMEOUT_S,
    DEFAULT_DELIVER_SLOT_Y_M,
    DEFAULT_SIDESTEP_DISTANCE_M,
    DEFAULT_SIDESTEP_SPEED_MPS,
    DEFAULT_STAR_TURN_RADPS,
    FOOTPRINT_BORDER_SLOW_M,
    FOOTPRINT_UNSTICK_SPEED_MPS,
    MOBILITY_BORDER_NORM_M,
    MOBILITY_MIN_CLEARANCE_M,
    MOBILITY_ROLE_LOCK_S,
    MOBILITY_SCORE_HYSTERESIS,
    PEER_COLLISION_ALERT_M,
    PEER_GUARD_STOP_RADIUS_M,
    PEER_MIN_USEFUL_SPEED_MPS,
    PEER_PLAN_TIMEOUT_S,
    POINT_EPSILON_M,
    RED_FOOTPRINT_STOP_GAP_M,
    SEGMENT_SAMPLE_STEP_M,
    TRAFFIC_CROSSING_MAX_BEARING_RAD,
    TRAFFIC_HEAD_ON_CONE_RAD,
    TRAFFIC_HEAD_ON_HEADING_TOL_RAD,
    TRAFFIC_OVERTAKING_CONE_RAD,
    TRAFFIC_OVERTAKING_HEADING_TOL_RAD,
    ZONE_CLEAR_STEP_M,
    ZONE_EXCLUSION_RADIUS_M,
    ZONE_GREEN_LINE_X_M,
    ZONE_NO_ROTATE_Y_PAD_M,
    ZONE_NOTCH_CLEAR_X_M,
    MobilityTier,
    PlannerState,
    RobotName,
    TrafficAction,
    TrafficSituation,
)
from fleet_v4_core.footprint_guard import (
    guard_arena_footprint,
    is_scoop_in_protected_zone,
    min_border_gap_m,
    red_footprint_gap_m,
)
from fleet_v4_core.math_utils import wrap_angle
from fleet_v4_core.mobility import (
    assess_robot_mobility,
    count_free_escape_dirs,
    escape_directions,
)
from fleet_v4_core.motion import pure_strafe, pure_straight, pure_turn
from fleet_v4_core.peer_footprint_guard import peer_footprint_gap_m
from fleet_v4_core.robot_geometry import (
    MODEL_GEOMETRY,
    RobotGeometry,
)
from fleet_v4_core.types import (
    ZERO_VELOCITY_CMD,
    PlanSnapshot,
    Point2D,
    Pose2D,
    VelocityCmd,
)

STATE_PRIORITY: dict[PlannerState, int] = {
    PlannerState.LEAVE: 3,
    PlannerState.DELIVER: 3,
    PlannerState.PUSH: 2,
    PlannerState.STRAFE_ALIGN: 2,
    PlannerState.PIVOT_ALIGN: 2,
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
    peer_geometry: RobotGeometry = MODEL_GEOMETRY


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
        """Initializes with no active deadlock timer or locked clearer role."""
        self._cfg = config
        self._blocked_since_s: float | None = None
        self._locked_clearer: str = ""
        self._locked_until_s: float = 0.0

    def reset(self) -> None:
        """Clears any active deadlock wait timer and asymmetric role lock."""
        self._blocked_since_s = None
        self._locked_clearer = ""
        self._locked_until_s = 0.0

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
        own_goal_xy: Point2D | None = None,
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

        is_peer_parked = (
            own_state != PlannerState.IDLE
            and peer_plan is not None
            and (now_s - peer_plan.received_at_s) <= self._cfg.peer_plan_timeout_s
            and peer_plan.state == PlannerState.IDLE
            and not peer_plan.path
            and dist_m >= HARD_PEER_STOP_M
        )
        decision = self._evaluate_equal_priority(
            own_pose,
            peer_pose,
            dist_m=dist_m,
            now_s=now_s,
            red_cubes_xy=red_cubes_xy,
            is_peer_parked=is_peer_parked,
        )
        is_delivery_committed = own_state in (PlannerState.DELIVER, PlannerState.LEAVE) or (
            peer_state in (PlannerState.DELIVER, PlannerState.LEAVE)
        )
        if not is_delivery_committed and decision.action in (
            TrafficAction.WAIT,
            TrafficAction.SIDESTEP_STARBOARD,
        ):
            asymmetric_decision = self._evaluate_asymmetric_mobility(
                own_pose,
                peer_pose,
                dist_m=dist_m,
                now_s=now_s,
                red_cubes_xy=red_cubes_xy,
                own_goal_xy=own_goal_xy,
            )
            if asymmetric_decision is not None:
                return asymmetric_decision

        return decision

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
        is_carrying = own_state in (
            PlannerState.PUSH,
            PlannerState.STRAFE_ALIGN,
            PlannerState.PIVOT_ALIGN,
            PlannerState.REQUEST_ZONE,
        )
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
        is_peer_parked: bool = False,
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
            peer_bearing_rad = wrap_angle(
                math.atan2(own_pose.y_m - peer_pose.y_m, own_pose.x_m - peer_pose.x_m)
                - peer_pose.theta_rad
            )
            is_symmetric_red = (
                peer_bearing_rad < 0.0
                and abs(peer_bearing_rad) <= self._cfg.crossing_max_bearing_rad
                and dist_m >= HARD_PEER_STOP_M
            )
            should_tie_hold = is_peer_parked or (
                is_symmetric_red and self._cfg.robot_name == RobotName.PHINEAS.value
            )
            if not should_tie_hold:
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

    def _evaluate_asymmetric_mobility(
        self,
        own_pose: Pose2D,
        peer_pose: Pose2D,
        *,
        dist_m: float,
        now_s: float,
        red_cubes_xy: tuple[Point2D, ...],
        own_goal_xy: Point2D | None,
    ) -> CoordinationDecision | None:
        own_mob = assess_robot_mobility(
            own_pose,
            peer_pose=peer_pose,
            red_cubes_xy=red_cubes_xy,
            geometry=self._cfg.arena.geometry,
            peer_geometry=self._cfg.peer_geometry,
            arena=self._cfg.arena,
        )
        peer_mob = assess_robot_mobility(
            peer_pose,
            peer_pose=own_pose,
            red_cubes_xy=red_cubes_xy,
            geometry=self._cfg.peer_geometry,
            peer_geometry=self._cfg.arena.geometry,
            arena=self._cfg.arena,
        )
        is_one_trapped = (
            own_mob.tier == MobilityTier.TRAPPED or peer_mob.tier == MobilityTier.TRAPPED
        )
        is_one_restricted = (
            own_mob.tier != MobilityTier.FREE or peer_mob.tier != MobilityTier.FREE
        )
        score_diff = own_mob.score - peer_mob.score
        clearer_is_free = (
            own_mob.tier == MobilityTier.FREE
            if score_diff > 0.0
            else peer_mob.tier == MobilityTier.FREE
        )
        if (not clearer_is_free or dist_m < HARD_PEER_STOP_M) and not self._locked_clearer:
            return None

        clearer = self._select_clearer_role(
            is_one_trapped=is_one_trapped,
            is_one_restricted=is_one_restricted,
            score_diff=score_diff,
            now_s=now_s,
        )
        if not clearer:
            return None

        if clearer == self._cfg.robot_name:
            self._blocked_since_s = None
            clear_cmd = self._pick_asymmetric_clear_cmd(
                own_pose,
                peer_pose,
                own_goal_xy=own_goal_xy,
                red_cubes_xy=red_cubes_xy,
            )
            if clear_cmd is None:
                return None

            return CoordinationDecision(
                situation=TrafficSituation.SEE_RED,
                action=TrafficAction.CLEAR_FOR_PEER,
                must_wait=True,
                evasion_cmd=clear_cmd,
                peer_distance_m=dist_m,
            )

        is_pinned = own_mob.tier == MobilityTier.TRAPPED or dist_m < HARD_PEER_STOP_M
        if is_pinned:
            return CoordinationDecision(
                situation=TrafficSituation.SEE_RED,
                action=TrafficAction.WAIT,
                must_wait=True,
                evasion_cmd=None,
                peer_distance_m=dist_m,
            )

        self._blocked_since_s = None
        return CoordinationDecision(
            situation=TrafficSituation.HOLD_PRIORITY,
            action=TrafficAction.HOLD_COURSE,
            must_wait=False,
            evasion_cmd=None,
            peer_distance_m=dist_m,
        )

    def _select_clearer_role(
        self,
        *,
        is_one_trapped: bool,
        is_one_restricted: bool,
        score_diff: float,
        now_s: float,
    ) -> str:
        is_lock_active = bool(self._locked_clearer) and now_s < self._locked_until_s
        if is_lock_active and is_one_restricted:
            return self._locked_clearer

        if is_one_trapped and abs(score_diff) >= MOBILITY_SCORE_HYSTERESIS:
            clearer = (
                self._cfg.robot_name
                if score_diff > 0.0
                else _peer_name(self._cfg.robot_name)
            )
            self._locked_clearer = clearer
            self._locked_until_s = now_s + MOBILITY_ROLE_LOCK_S
            return clearer

        self._locked_clearer = ""
        self._locked_until_s = 0.0
        return ""

    def _pick_asymmetric_clear_cmd(
        self,
        own_pose: Pose2D,
        peer_pose: Pose2D,
        *,
        own_goal_xy: Point2D | None,
        red_cubes_xy: tuple[Point2D, ...],
    ) -> VelocityCmd | None:
        best_cmd: VelocityCmd | None = None
        best_score = -math.inf
        for angle_rad in escape_directions():
            cand_pose = Pose2D(
                x_m=own_pose.x_m + math.cos(angle_rad) * CLEAR_ESCAPE_STEP_M,
                y_m=own_pose.y_m + math.sin(angle_rad) * CLEAR_ESCAPE_STEP_M,
                theta_rad=own_pose.theta_rad,
            )
            raw_cmd = _world_dir_to_body_cmd(
                angle_rad,
                own_theta_rad=own_pose.theta_rad,
                speed_mps=CLEAR_ESCAPE_SPEED_MPS,
            )
            safe_cmd = _guard_clear_cmd(raw_cmd, own_pose, arena=self._cfg.arena)
            if safe_cmd is None or not _is_useful_step(safe_cmd):
                continue

            border_gap_m = _safe_clear_border_gap(
                cand_pose,
                peer_pose=peer_pose,
                red_cubes_xy=red_cubes_xy,
                cfg=self._cfg,
            )
            if border_gap_m is None:
                continue

            score = _score_clear_direction(
                cand_pose,
                angle_rad=angle_rad,
                peer_pose=peer_pose,
                own_goal_xy=own_goal_xy,
                border_gap_m=border_gap_m,
                red_cubes_xy=red_cubes_xy,
                cfg=self._cfg,
            )
            if score > best_score:
                best_score = score
                best_cmd = safe_cmd

        if best_cmd is not None:
            return best_cmd

        return _pick_deadlock_escape(
            own_pose,
            peer_pose,
            red_cubes_xy=red_cubes_xy,
            cfg=self._cfg,
        )


def _peer_name(robot_name: str) -> str:
    """Returns the other collector robot's canonical name."""
    if robot_name == RobotName.PHINEAS.value:
        return RobotName.FERB.value
    return RobotName.PHINEAS.value


def _world_dir_to_body_cmd(
    angle_rad: float,
    *,
    own_theta_rad: float,
    speed_mps: float,
) -> VelocityCmd:
    """Converts a world-frame travel angle into a body-frame holonomic VelocityCmd."""
    world_vx = math.cos(angle_rad) * speed_mps
    world_vy = math.sin(angle_rad) * speed_mps
    cos_t = math.cos(own_theta_rad)
    sin_t = math.sin(own_theta_rad)

    return VelocityCmd(
        vx_mps=world_vx * cos_t + world_vy * sin_t,
        vy_mps=-world_vx * sin_t + world_vy * cos_t,
        wz_radps=0.0,
    )


def _safe_clear_border_gap(
    cand_pose: Pose2D,
    *,
    peer_pose: Pose2D,
    red_cubes_xy: tuple[Point2D, ...],
    cfg: CoordinationConfig,
) -> float | None:
    """Returns border gap if cand_pose clears arena, red cubes, and peer, else None."""
    border_gap_m = min_border_gap_m(
        cand_pose,
        allow_zone_notch=True,
        config=cfg.arena,
    )
    if border_gap_m < MOBILITY_MIN_CLEARANCE_M:
        return None

    red_gap_m = red_footprint_gap_m(
        cand_pose,
        red_cubes_xy,
        geometry=cfg.arena.geometry,
    )
    if red_gap_m < RED_FOOTPRINT_STOP_GAP_M:
        return None

    peer_gap_m = peer_footprint_gap_m(
        cand_pose,
        peer_pose,
        own_geometry=cfg.arena.geometry,
        peer_geometry=cfg.peer_geometry,
    )
    if peer_gap_m < MOBILITY_MIN_CLEARANCE_M:
        return None

    return border_gap_m


def _score_clear_direction(
    cand_pose: Pose2D,
    *,
    angle_rad: float,
    peer_pose: Pose2D,
    own_goal_xy: Point2D | None,
    border_gap_m: float,
    red_cubes_xy: tuple[Point2D, ...],
    cfg: CoordinationConfig,
) -> float:
    """Scores a safe clear direction by peer separation, unlocked dirs, goal, and border."""
    peer_sep_m = math.hypot(
        cand_pose.x_m - peer_pose.x_m,
        cand_pose.y_m - peer_pose.y_m,
    )
    peer_free_dirs = count_free_escape_dirs(
        peer_pose,
        peer_pose=cand_pose,
        red_cubes_xy=red_cubes_xy,
        geometry=cfg.peer_geometry,
        peer_geometry=cfg.arena.geometry,
        arena=cfg.arena,
    )
    goal_align = 0.0
    if own_goal_xy is not None:
        goal_dx = own_goal_xy[0] - cand_pose.x_m
        goal_dy = own_goal_xy[1] - cand_pose.y_m
        goal_dist_m = math.hypot(goal_dx, goal_dy)
        if goal_dist_m > POINT_EPSILON_M:
            goal_align = (
                math.cos(angle_rad) * (goal_dx / goal_dist_m)
                + math.sin(angle_rad) * (goal_dy / goal_dist_m)
            )

    capped_border_gap_m = min(border_gap_m, MOBILITY_BORDER_NORM_M)

    return (
        CLEAR_WEIGHT_PEER_GAP * peer_sep_m
        + CLEAR_WEIGHT_UNLOCK_DIRS * float(peer_free_dirs)
        + CLEAR_WEIGHT_GOAL_ALIGN * goal_align
        + CLEAR_WEIGHT_BORDER_GAP * capped_border_gap_m
    )


def _pick_deadlock_escape(
    own_pose: Pose2D,
    peer_pose: Pose2D | None,
    *,
    red_cubes_xy: tuple[Point2D, ...],
    cfg: CoordinationConfig,
) -> VelocityCmd | None:
    """Picks straight reverse if clear, else the safest cardinal step away from peer."""
    reverse_cmd = pure_straight(-cfg.deadlock_reverse_speed_mps)
    if _is_body_step_safe(
        own_pose,
        (-cfg.deadlock_reverse_distance_m, 0.0),
        red_cubes_xy=red_cubes_xy,
        arena=cfg.arena,
        peer_pose=peer_pose,
    ):
        safe_reverse = _guard_clear_cmd(reverse_cmd, own_pose, arena=cfg.arena)
        if safe_reverse is not None and _is_useful_step(safe_reverse):
            return safe_reverse

    best_cmd: VelocityCmd | None = None
    best_dist = -1.0
    for delta_xy, cmd in _escape_step_candidates(
        own_pose,
        step_m=ZONE_CLEAR_STEP_M,
        speed_mps=cfg.deadlock_reverse_speed_mps,
    ):
        safe_cmd = _guard_clear_cmd(cmd, own_pose, arena=cfg.arena)
        if safe_cmd is None or not _is_useful_step(safe_cmd):
            continue
        is_safe = _is_body_step_safe(
            own_pose,
            delta_xy,
            red_cubes_xy=red_cubes_xy,
            arena=cfg.arena,
            peer_pose=peer_pose,
        )
        if not is_safe:
            continue
        end_x, end_y = _project_body_step(own_pose, delta_xy)
        peer_d = (
            math.hypot(peer_pose.x_m - end_x, peer_pose.y_m - end_y)
            if peer_pose is not None
            else 0.0
        )
        if peer_d > best_dist:
            best_dist = peer_d
            best_cmd = safe_cmd
    return best_cmd


def _is_useful_step(cmd: VelocityCmd) -> bool:
    """Returns False when the border guards left a yielding robot almost standing still."""
    return math.hypot(cmd.vx_mps, cmd.vy_mps) >= PEER_MIN_USEFUL_SPEED_MPS


def _escape_step_candidates(
    own_pose: Pose2D,
    *,
    step_m: float,
    speed_mps: float,
) -> tuple[tuple[Point2D, VelocityCmd], ...]:
    """Returns body-frame then world-frame cardinal escape steps and matching commands."""
    body_candidates: list[tuple[Point2D, VelocityCmd]] = [
        ((-step_m, 0.0), pure_straight(-speed_mps)),
        ((0.0, -step_m), pure_strafe(-1.0, speed_mps)),
        ((0.0, step_m), pure_strafe(1.0, speed_mps)),
        ((step_m, 0.0), pure_straight(speed_mps)),
    ]
    cos_t = math.cos(own_pose.theta_rad)
    sin_t = math.sin(own_pose.theta_rad)
    for wx_m, wy_m in (
        (step_m, 0.0),
        (-step_m, 0.0),
        (0.0, step_m),
        (0.0, -step_m),
    ):
        bx_m = wx_m * cos_t + wy_m * sin_t
        by_m = -wx_m * sin_t + wy_m * cos_t
        vx_mps = (bx_m / step_m) * speed_mps
        vy_mps = (by_m / step_m) * speed_mps
        body_candidates.append(((bx_m, by_m), VelocityCmd(vx_mps, vy_mps, 0.0)))
    return tuple(body_candidates)


def _notch_dist(xy: Point2D) -> float:
    return math.hypot(ZONE_GREEN_LINE_X_M - xy[0], DEFAULT_DELIVER_SLOT_Y_M - xy[1])


def _pick_corner_unpin_turn(
    own_pose: Pose2D,
    peer_pose: Pose2D | None,
    *,
    arena: ArenaMapConfig,
) -> VelocityCmd | None:
    """Turns away from a peer when outside the zone corridor and pinned by a border."""
    if is_scoop_in_protected_zone(own_pose, config=arena):
        return None
    curr_gap_m = min_border_gap_m(own_pose, config=arena)
    if curr_gap_m >= FOOTPRINT_BORDER_SLOW_M:
        return None
    prefer_dir = 1.0
    if peer_pose is not None:
        bearing_rad = wrap_angle(
            math.atan2(peer_pose.y_m - own_pose.y_m, peer_pose.x_m - own_pose.x_m)
            - own_pose.theta_rad
        )
        if bearing_rad > 0.0:
            prefer_dir = -1.0
    for sign in (prefer_dir, -prefer_dir):
        turn_cmd = pure_turn(sign, DEFAULT_STAR_TURN_RADPS)
        guarded_turn = guard_arena_footprint(turn_cmd, own_pose, config=arena)
        if abs(guarded_turn.wz_radps) > POINT_EPSILON_M:
            return guarded_turn
    return None


def _guard_clear_cmd(
    cmd: VelocityCmd,
    own_pose: Pose2D,
    *,
    arena: ArenaMapConfig,
) -> VelocityCmd | None:
    """Returns a border- and footprint-safe command, stepping down to unstick creep."""
    limited = limit_reverse_near_border(cmd, own_pose, config=arena)
    guarded = guard_arena_footprint(limited, own_pose, config=arena)
    if guarded != ZERO_VELOCITY_CMD:
        return guarded

    speed_mps = math.hypot(cmd.vx_mps, cmd.vy_mps)
    if speed_mps <= POINT_EPSILON_M:
        return None

    unit_vx = cmd.vx_mps / speed_mps
    unit_vy = cmd.vy_mps / speed_mps
    for creep_speed_mps in (
        FOOTPRINT_UNSTICK_SPEED_MPS,
        FOOTPRINT_UNSTICK_SPEED_MPS / 2.0,
    ):
        if creep_speed_mps >= speed_mps:
            continue
        creep_cmd = VelocityCmd(
            unit_vx * creep_speed_mps,
            unit_vy * creep_speed_mps,
            0.0,
        )
        limited_creep = limit_reverse_near_border(creep_cmd, own_pose, config=arena)
        guarded_creep = guard_arena_footprint(limited_creep, own_pose, config=arena)
        if guarded_creep != ZERO_VELOCITY_CMD:
            return guarded_creep
    return None


def _is_zone_clear_candidate_valid(
    own_pose: Pose2D,
    peer_pose: Pose2D | None,
    *,
    delta_xy: Point2D,
    is_own_outside_corridor: bool,
    start_peer_m: float,
    red_cubes_xy: tuple[Point2D, ...],
    arena: ArenaMapConfig,
) -> tuple[Point2D, float] | None:
    """Validates a candidate step against borders, hazards, and peer worsening."""
    is_safe = _is_body_step_safe(
        own_pose,
        delta_xy,
        red_cubes_xy=red_cubes_xy,
        arena=arena,
        peer_pose=peer_pose,
    )
    if not is_safe:
        return None

    end_xy = _project_body_step(own_pose, delta_xy)
    peer_m = 0.0 if peer_pose is None else math.hypot(
        peer_pose.x_m - end_xy[0],
        peer_pose.y_m - end_xy[1],
    )
    is_worsening_peer_stop = (
        is_own_outside_corridor
        and peer_pose is not None
        and peer_m < PEER_GUARD_STOP_RADIUS_M
        and start_peer_m - peer_m > ZONE_CLEAR_STEP_M / 2.0
    )
    if is_worsening_peer_stop:
        return None
    return end_xy, peer_m


def _score_zone_clear_candidates(
    own_pose: Pose2D,
    peer_pose: Pose2D | None,
    *,
    is_own_outside_corridor: bool,
    min_entry_y_m: float,
    max_entry_y_m: float,
    red_cubes_xy: tuple[Point2D, ...],
    cfg: CoordinationConfig,
) -> tuple[VelocityCmd | None, VelocityCmd | None]:
    """Evaluates cardinal steps, separating notch-clearing moves from peer-only fallbacks."""
    start_notch_m = _notch_dist((own_pose.x_m, own_pose.y_m))
    start_peer_m = 0.0 if peer_pose is None else math.hypot(
        peer_pose.x_m - own_pose.x_m,
        peer_pose.y_m - own_pose.y_m,
    )
    best_cmd: VelocityCmd | None = None
    best_score = -math.inf
    fallback_cmd: VelocityCmd | None = None
    fallback_score = -math.inf

    for delta_xy, cmd in _escape_step_candidates(
        own_pose,
        step_m=ZONE_CLEAR_STEP_M,
        speed_mps=cfg.sidestep_speed_mps,
    ):
        safe_cmd = _guard_clear_cmd(cmd, own_pose, arena=cfg.arena)
        if safe_cmd is None:
            continue
        validated = _is_zone_clear_candidate_valid(
            own_pose,
            peer_pose,
            delta_xy=delta_xy,
            is_own_outside_corridor=is_own_outside_corridor,
            start_peer_m=start_peer_m,
            red_cubes_xy=red_cubes_xy,
            arena=cfg.arena,
        )
        if validated is None:
            continue
        end_xy, peer_m = validated
        score = _notch_dist(end_xy) + peer_m
        if _notch_dist(end_xy) >= start_notch_m:
            if score > best_score:
                best_score = score
                best_cmd = safe_cmd
            continue
        is_outside_corridor = end_xy[1] < min_entry_y_m or end_xy[1] > max_entry_y_m
        if is_outside_corridor and peer_m > start_peer_m and peer_m > fallback_score:
            fallback_score = peer_m
            fallback_cmd = safe_cmd

    return best_cmd, fallback_cmd


def _pick_zone_clear_step(
    own_pose: Pose2D,
    peer_pose: Pose2D | None,
    *,
    red_cubes_xy: tuple[Point2D, ...],
    cfg: CoordinationConfig,
) -> VelocityCmd | None:
    """Picks the safe body or world step that best clears the notch and the peer."""
    min_entry_y_m = cfg.arena.zone_entry_min_y_m - ZONE_NO_ROTATE_Y_PAD_M
    max_entry_y_m = cfg.arena.zone_entry_max_y_m + ZONE_NO_ROTATE_Y_PAD_M
    is_own_outside_corridor = own_pose.y_m < min_entry_y_m or own_pose.y_m > max_entry_y_m
    best_cmd, fallback_cmd = _score_zone_clear_candidates(
        own_pose,
        peer_pose,
        is_own_outside_corridor=is_own_outside_corridor,
        min_entry_y_m=min_entry_y_m,
        max_entry_y_m=max_entry_y_m,
        red_cubes_xy=red_cubes_xy,
        cfg=cfg,
    )
    if best_cmd is not None:
        return best_cmd
    if fallback_cmd is not None:
        return fallback_cmd
    if is_own_outside_corridor:
        return _pick_corner_unpin_turn(own_pose, peer_pose, arena=cfg.arena)
    return None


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
    """Validates a projected body-frame segment against borders, red cubes, and peer."""
    cos_t = math.cos(own_pose.theta_rad)
    sin_t = math.sin(own_pose.theta_rad)
    end_x = own_pose.x_m + body_delta_xy[0] * cos_t - body_delta_xy[1] * sin_t
    end_y = own_pose.y_m + body_delta_xy[0] * sin_t + body_delta_xy[1] * cos_t
    if not is_point_in_safe_arena((end_x, end_y), config=arena):
        return False

    min_entry_y_m = arena.zone_entry_min_y_m - ZONE_NO_ROTATE_Y_PAD_M
    max_entry_y_m = arena.zone_entry_max_y_m + ZONE_NO_ROTATE_Y_PAD_M
    is_entering_corridor = (
        end_x >= ZONE_NOTCH_CLEAR_X_M
        and end_x > own_pose.x_m
        and min_entry_y_m <= end_y <= max_entry_y_m
    )
    if is_entering_corridor:
        return False

    if peer_pose is not None:
        cur_peer_m = math.hypot(peer_pose.x_m - own_pose.x_m, peer_pose.y_m - own_pose.y_m)
        end_peer_m = math.hypot(peer_pose.x_m - end_x, peer_pose.y_m - end_y)
        if end_peer_m < HARD_PEER_STOP_M and end_peer_m < cur_peer_m:
            return False

    step_len_m = math.hypot(end_x - own_pose.x_m, end_y - own_pose.y_m)
    samples = max(1, math.ceil(step_len_m / SEGMENT_SAMPLE_STEP_M))
    # A robot already beside a red cube may still step away from it.
    min_red_gap_m = min(
        RED_FOOTPRINT_STOP_GAP_M,
        red_footprint_gap_m(own_pose, red_cubes_xy, geometry=arena.geometry),
    )
    for sample_idx in range(1, samples + 1):
        frac = sample_idx / samples
        sx_m = own_pose.x_m + (end_x - own_pose.x_m) * frac
        sy_m = own_pose.y_m + (end_y - own_pose.y_m) * frac
        sample_gap_m = red_footprint_gap_m(
            Pose2D(sx_m, sy_m, own_pose.theta_rad),
            red_cubes_xy,
            geometry=arena.geometry,
        )
        if sample_gap_m < min_red_gap_m:
            return False
    return True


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
