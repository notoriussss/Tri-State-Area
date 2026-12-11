"""Unified autonomous state machine running onboard Phineas and Ferb at ~20 Hz."""

import logging
import math
from dataclasses import dataclass, field, replace

from fleet_core.camera_view import is_rear_inside_camera_view
from fleet_core.centered_delivery import CenteredDelivery, Stage
from fleet_core.constants import (
    ARENA_CENTER_X_M,
    ARENA_CENTER_Y_M,
    ARENA_HEIGHT_M,
    CAMERA_TIMEOUT_S,
    CUBE_SIZE_M,
    DEFAULT_CUBE_REID_RADIUS_M,
    DEFAULT_DELIVER_MAX_ANGULAR_RADPS,
    DEFAULT_DELIVER_PUSH_SPEED_MPS,
    DEFAULT_DELIVER_REALIGN_RAD,
    DEFAULT_DELIVER_SCOOP_MAX_LATERAL_M,
    DEFAULT_DELIVER_SLOT_X_M,
    DEFAULT_DELIVER_SLOT_Y_M,
    DEFAULT_DELIVER_STRAIGHT_TOL_RAD,
    DEFAULT_LEAVE_CLEAR_X_M,
    DEFAULT_LEAVE_SPEED_MPS,
    DEFAULT_LINE_ESCAPE_SPEED_MPS,
    DEFAULT_MAX_RECOVER_RETRIES,
    DEFAULT_MAX_WHEEL_SPEED_MPS,
    DEFAULT_PRE_ZONE_TOLERANCE_M,
    DEFAULT_RECOVER_BACKUP_M,
    DEFAULT_SCOOP_LOST_TIMEOUT_S,
    DEFAULT_SCOOP_MAX_AHEAD_M,
    DEFAULT_SCOOP_MAX_LATERAL_M,
    DEFAULT_SCOOP_MIN_AHEAD_M,
    DEFAULT_STAGE_ARRIVAL_M,
    EXCLUDED_CUBE_SHIFT_RECHECK_M,
    NOMINAL_RED_CHASSIS_CLEARANCE_M,
    PEER_COLLISION_ALERT_M,
    PEER_PLAN_TIMEOUT_S,
    POINT_EPSILON_M,
    PRE_ZONE_X_M,
    REVERSE_LOOKAHEAD_M,
    ROBOT_CHASSIS_LENGTH_M,
    ROBOT_CHASSIS_WIDTH_M,
    TRAFFIC_WAIT_CAP_S,
    TRAFFIC_WAIT_COOLDOWN_S,
    ZONE_GREEN_LINE_X_M,
    ZONE_MAX_X_M,
    CubeColor,
    DeliverPhase,
    PlannerState,
    PushMode,
    RobotName,
)
from fleet_core.controller import (
    ControllerConfig,
    PoseController,
    compute_go_to_pose,
    is_at_pose,
    ramp_velocity,
)
from fleet_core.cooperative_holding import cooperative_hold_candidates, select_cooperative_hold
from fleet_core.cube_guard import (
    CubeEnvelopeConfig,
    is_cube_motion_safe,
    is_target_front_contact_allowed,
)
from fleet_core.execution_rearm import RearmResult, RearmStatus
from fleet_core.footprint import (
    CargoPeerUncertainty,
    is_border_motion_safe,
    is_cargo_peer_motion_safe,
    is_peer_motion_safe,
    is_red_motion_safe,
    is_swept_footprint_inside,
)
from fleet_core.math_utils import (
    clamp,
    wrap_angle,
)
from fleet_core.mission import (
    MissionConfig,
    MissionDecision,
    PushPlanCache,
    default_mission_config,
    is_cube_in_delivery_zone,
    select_target_cube,
)
from fleet_core.navigation import (
    NavigationConfig,
    Point2D,
    PushPlan,
    compute_approach_pose,
    distance_point_to_segment,
    is_inside_virtual_margin,
    is_stage_reapproach_clear,
    plan_push,
    plan_transit_waypoints,
)
from fleet_core.observed_push_corridor import is_observed_push_corridor_safe
from fleet_core.oriented_transit import is_fixed_yaw_ingress_edge_clear, plan_fixed_yaw_ingress
from fleet_core.peer_intent import HOLD_PEER_CLEARANCE_M, advertises_empty_hold
from fleet_core.perception_envelope import PerceptionEnvelopeConfig
from fleet_core.planner_broker import (
    CooperativeHoldQuery,
    CurrentPlanningObservation,
    MissionQuery,
    OrientedIngressQuery,
    PlanningContext,
    PlanningKind,
    PlanningQuery,
    PlanningScene,
    PlanningStatus,
    PushQuery,
    ReapproachQuery,
    TransitQuery,
)
from fleet_core.planner_gateway import GatewayPoll, PlanningGateway
from fleet_core.planning_semantics import planning_semantically_equal
from fleet_core.reapproach_execution import ReapproachCursor
from fleet_core.reapproach_transition import (
    MIN_NON_TARGET_RESERVE_M,
    PEER_RADIUS_FLOOR_M,
    ReapproachKind,
    ReapproachPlan,
    plan_reapproach_transition,
)
from fleet_core.types import (
    ZERO_VELOCITY_CMD,
    CubeObservation,
    PlanSnapshot,
    Pose2D,
    VelocityCmd,
)
from fleet_core.world_model import WorldModel

_LOGGER = logging.getLogger(__name__)
MAX_EXACT_PLANNING_RESULTS = 8


class _PlanningDeferredError(Exception):
    """Unwinds a planning-only pending branch into a zero-command phase-preserving hold."""

    def __init__(self, *, want_zone: bool = False, target_pose: Pose2D | None = None) -> None:
        self.want_zone = want_zone
        self.target_pose = target_pose
        super().__init__()


@dataclass(frozen=True)
class StateMachineConfig:
    """Configuration for the unified autonomous collector state machine."""

    mission: MissionConfig
    controller: ControllerConfig = field(default_factory=ControllerConfig)
    navigation: NavigationConfig = field(default_factory=NavigationConfig)
    perception: PerceptionEnvelopeConfig = field(default_factory=PerceptionEnvelopeConfig)
    scoop_max_lateral_m: float = DEFAULT_SCOOP_MAX_LATERAL_M
    deliver_scoop_max_lateral_m: float = DEFAULT_DELIVER_SCOOP_MAX_LATERAL_M
    scoop_max_ahead_m: float = DEFAULT_SCOOP_MAX_AHEAD_M
    scoop_min_ahead_m: float = DEFAULT_SCOOP_MIN_AHEAD_M
    scoop_lost_timeout_s: float = DEFAULT_SCOOP_LOST_TIMEOUT_S
    cube_reid_radius_m: float = DEFAULT_CUBE_REID_RADIUS_M
    deliver_realign_rad: float = DEFAULT_DELIVER_REALIGN_RAD
    deliver_straight_tol_rad: float = DEFAULT_DELIVER_STRAIGHT_TOL_RAD
    deliver_push_speed_mps: float = DEFAULT_DELIVER_PUSH_SPEED_MPS
    deliver_max_angular_radps: float = DEFAULT_DELIVER_MAX_ANGULAR_RADPS
    planning_current_observation_enabled: bool = False
    planning_compute_timeout_s: float = CAMERA_TIMEOUT_S
    peer_release_distance_assumption_m: float | None = None
    recover_backup_m: float = DEFAULT_RECOVER_BACKUP_M
    max_recover_retries: int = DEFAULT_MAX_RECOVER_RETRIES
    stage_arrival_m: float = DEFAULT_STAGE_ARRIVAL_M
    pre_zone_tolerance_m: float = DEFAULT_PRE_ZONE_TOLERANCE_M
    line_escape_speed_mps: float = DEFAULT_LINE_ESCAPE_SPEED_MPS
    leave_speed_mps: float = DEFAULT_LEAVE_SPEED_MPS
    leave_clear_x_m: float = DEFAULT_LEAVE_CLEAR_X_M
    default_delivery_slot: Point2D = (
        DEFAULT_DELIVER_SLOT_X_M,
        DEFAULT_DELIVER_SLOT_Y_M,
    )

    def __post_init__(self) -> None:
        """Validates the explicit conditional peer release assumption, not peer authority."""
        if (
            type(self.planning_current_observation_enabled) is not bool
            or not math.isfinite(self.planning_compute_timeout_s)
            or self.planning_compute_timeout_s <= 0.0
            or (
                not self.planning_current_observation_enabled
                and self.planning_compute_timeout_s != CAMERA_TIMEOUT_S
            )
        ):
            raise ValueError("Extended compute budgets require explicit current-observation opt-in")
        distance = self.peer_release_distance_assumption_m
        if distance is not None and (not math.isfinite(distance) or distance < 0):
            raise ValueError("Peer release assumption must be finite and nonnegative")


def default_state_machine_config(robot_name: str) -> StateMachineConfig:
    """Builds the default StateMachineConfig for Phineas or Ferb."""
    return StateMachineConfig(
        mission=default_mission_config(robot_name),
        peer_release_distance_assumption_m=DEFAULT_RECOVER_BACKUP_M,
    )


@dataclass(frozen=True)
class CycleInputs:
    """All external inputs consumed by one 20 Hz state machine tick."""

    now_s: float
    dt_s: float
    line_detected: bool
    peer_plan: PlanSnapshot | None = None
    zone_granted: bool = False
    zone_ready: bool = True
    delivery_slot_xy: Point2D | None = None
    traffic_must_wait: bool = False
    traffic_evasion_cmd: VelocityCmd | None = None


@dataclass(frozen=True)
class CycleOutput:
    """Actuation, Perry zone actions, and plan telemetry produced on each tick."""

    state: PlannerState
    cmd: VelocityCmd
    allow_line_escape: bool
    want_zone: bool
    release_zone: bool
    delivered_color: CubeColor | None
    plan: PlanSnapshot


def is_cube_in_scoop(
    robot_pose: Pose2D,
    cube: CubeObservation,
    *,
    config: StateMachineConfig,
    max_lateral_m: float | None = None,
) -> bool:
    """Returns True when the target cube stays aligned ahead of the robot scoop.

    Args:
        robot_pose: Current robot pose in arena coordinates.
        cube: Observed position of the pursued cube.
        config: Scoop tracking envelope thresholds.
        max_lateral_m: Optional lateral bound override in meters.

    Returns:
        True if the cube is within longitudinal and lateral scoop bounds.
    """
    dx = cube.x_m - robot_pose.x_m
    dy = cube.y_m - robot_pose.y_m
    cos_theta = math.cos(robot_pose.theta_rad)
    sin_theta = math.sin(robot_pose.theta_rad)
    ahead_m = cos_theta * dx + sin_theta * dy
    lateral_m = -sin_theta * dx + cos_theta * dy
    lateral_limit_m = config.scoop_max_lateral_m if max_lateral_m is None else max_lateral_m

    is_ahead_ok = config.scoop_min_ahead_m <= ahead_m <= config.scoop_max_ahead_m
    is_lateral_ok = abs(lateral_m) <= lateral_limit_m
    return is_ahead_ok and is_lateral_ok


def compute_line_escape_cmd(
    robot_pose: Pose2D,
    *,
    escape_speed_mps: float = DEFAULT_LINE_ESCAPE_SPEED_MPS,
) -> VelocityCmd:
    """Computes a safe non-forward body velocity toward the arena center.

    Guarantees vx_mps <= 0.0 so the onboard HalGuard permits the escape pulse
    away from the front-mounted TCRT5000 border sensor.

    Args:
        robot_pose: Current robot pose in arena coordinates.
        escape_speed_mps: Desired linear escape speed magnitude in m/s.

    Returns:
        Non-forward VelocityCmd directing the robot inward off the black tape.
    """
    dx = ARENA_CENTER_X_M - robot_pose.x_m
    dy = ARENA_CENTER_Y_M - robot_pose.y_m
    cos_theta = math.cos(robot_pose.theta_rad)
    sin_theta = math.sin(robot_pose.theta_rad)
    vx_body = min(
        0.0,
        cos_theta * dx + sin_theta * dy,
    )
    vy_body = -sin_theta * dx + cos_theta * dy
    norm = math.hypot(
        vx_body,
        vy_body,
    )
    if norm <= POINT_EPSILON_M:
        return VelocityCmd(
            vx_mps=-escape_speed_mps,
            vy_mps=0.0,
            wz_radps=0.0,
        )

    return VelocityCmd(
        vx_mps=escape_speed_mps * (vx_body / norm),
        vy_mps=escape_speed_mps * (vy_body / norm),
        wz_radps=0.0,
    )


class CollectorStateMachine:
    """Deterministic 20 Hz state machine implementing the 6-pillar strategy."""

    def __init__(
        self, config: StateMachineConfig, *, planning_gateway: PlanningGateway | None = None
    ) -> None:
        """Initializes the collector FSM in IDLE with no assigned cube."""
        self._planning_gateway = planning_gateway
        self._camera_loss_active = False
        self._initialize_rearm()
        self._execution_revoked = False
        self._revoked_zone_intent = False
        self._zone_ownership_observed = False
        self._revoked_phase: PlannerState | None = None
        self._accepted_route_query: TransitQuery | OrientedIngressQuery | None = None
        self._accepted_route: tuple[Point2D, ...] = ()
        self._accepted_route_context: tuple[object, ...] | None = None
        self._planning_scene: PlanningScene | None = None
        self._planning_results: list[tuple[PlanningKind, PlanningScene, GatewayPoll]] = []
        self._planning_status: PlanningStatus | None = None
        self._push_plan_cache = PushPlanCache()
        self._holding_pose: Pose2D | None = None
        self._initialize_planning_witness(config)
        self._centered_delivery: CenteredDelivery | None = None
        self._controller = PoseController(config.controller)
        self._state: PlannerState = PlannerState.IDLE
        self._resume_state: PlannerState = PlannerState.IDLE
        self._target_cube_id: int | None = None
        self._last_cube_xy: Point2D | None = None
        self._push_plan: PushPlan | None = None
        self._stage_idx: int = 0
        self._stage_replan_attempts = 0
        self._stage_block_reason: str | None = None
        self._stage_failed_scene: tuple[object, ...] | None = None
        self._deliver_phase: DeliverPhase = DeliverPhase.STRAIGHT_PUSH
        self._deliver_backoff_start: Pose2D | None = None
        self._scoop_lost_since_s: float | None = None
        self._recover_start_pose: Pose2D | None = None
        self._recover_retries: int = 0
        self._excluded_ids: set[int] = set()
        self._excluded_cube_positions: dict[int, Point2D] = {}
        self._delivered_ok: bool = False
        self._last_cmd: VelocityCmd = ZERO_VELOCITY_CMD
        self._last_target_pose: Pose2D = Pose2D(0.0, 0.0, 0.0)
        self._last_path: tuple[Point2D, ...] = ()
        self._last_peer_pose: Pose2D | None = None
        self._last_peer_received_s: float | None = None
        self._traffic_wait_since_s: float | None = None
        self._traffic_wait_cooldown_until_s: float = -math.inf

    def _initialize_rearm(self) -> None:
        self._clear_reapproach()
        self._last_rearm_request_id = 0
        self._rearm_zero_tick = False

    def _clear_reapproach(self) -> None:
        self._reapproach_cursor: ReapproachCursor | None = None
        self._reapproach_next_plan: PushPlan | None = None
        self._reapproach_next_index = 0
        self._reapproach_released = False
        self._reapproach_failed_query: ReapproachQuery | None = None
        self._reapproach_queries = 0
        self._reapproach_block_reason: str | None = None

    @property
    def state(self) -> PlannerState:
        """Returns the current autonomous PlannerState."""
        return self._state

    @property
    def target_cube_id(self) -> int | None:
        """Returns the currently pursued cube ID, or None."""
        return self._target_cube_id

    @property
    def deliver_phase(self) -> DeliverPhase:
        """Returns the active sub-phase inside PlannerState.DELIVER."""
        return self._deliver_phase

    @property
    def stage_block_reason(self) -> str | None:
        """Reports a bounded observed-stage planning failure until mission reset."""
        return self._stage_block_reason

    def reset_motion(self) -> None:
        """Clears both acceleration histories after a stop without discarding the mission."""
        self._controller.reset()
        self._last_cmd = ZERO_VELOCITY_CMD
        if self._reapproach_cursor is not None:
            self._reapproach_cursor.reset_motion()
        if self._centered_delivery is not None:
            self._centered_delivery.reset_motion()

    def _revoked_execution_hold(self, world_model: WorldModel, inputs: CycleInputs) -> CycleOutput:
        """Keeps a revoked critical phase stopped without releasing its zone reservation."""
        self._revoked_zone_intent = self._revoked_zone_intent or inputs.zone_granted
        self.reset_motion()
        pose = world_model.own_pose(inputs.now_s)
        if pose is not None:
            self._record_override_path(pose, ZERO_VELOCITY_CMD, inputs.dt_s)
        return self._make_output(
            cmd=ZERO_VELOCITY_CMD,
            now_s=inputs.now_s,
            want_zone=self._revoked_zone_intent
            or self._revoked_phase in (PlannerState.DELIVER, PlannerState.LEAVE),
        )

    def _pending_planning_hold(
        self, world_model: WorldModel, inputs: CycleInputs, pending: _PlanningDeferredError
    ) -> CycleOutput:
        """Publishes a stationary plan without consuming deferred phase transitions."""
        self.reset_motion()
        pose = world_model.own_pose(inputs.now_s)
        if pose is not None:
            self._record_override_path(pose, ZERO_VELOCITY_CMD, inputs.dt_s)
        if pending.target_pose is not None:
            self._last_target_pose = pending.target_pose
        return self._make_output(
            cmd=ZERO_VELOCITY_CMD, now_s=inputs.now_s, want_zone=pending.want_zone
        )

    def _observe_peer(self, world_model: WorldModel, inputs: CycleInputs) -> None:
        observed_peer = world_model.peer_pose(inputs.now_s)
        if observed_peer is not None:
            self._last_peer_pose = observed_peer
            self._last_peer_received_s = inputs.now_s - (
                world_model.world_age_s(inputs.now_s) or 0.0
            )

    def step(self, world_model: WorldModel, inputs: CycleInputs) -> CycleOutput:
        """Advances the mission and rejects commands whose chassis sweep leaves the floor."""
        self._sync_planning_phase()
        self._planning_tick_time_s = inputs.now_s
        self._planning_tick_peer_plan = inputs.peer_plan
        self._zone_ownership_observed = self._zone_ownership_observed or inputs.zone_granted
        if self._execution_revoked:
            return self._revoked_execution_hold(world_model, inputs)
        if self._rearm_zero_tick:
            self._rearm_zero_tick = False
            return self._pending_planning_hold(
                world_model,
                inputs,
                _PlanningDeferredError(want_zone=self._zone_ownership_observed),
            )
        self._observe_peer(world_model, inputs)
        try:
            output = self._step_unchecked(world_model, inputs)
        except _PlanningDeferredError as pending:
            output = self._pending_planning_hold(world_model, inputs, pending)
        if self._zone_ownership_observed and not output.release_zone:
            output = replace(output, want_zone=True)
        pose = world_model.own_pose(inputs.now_s)
        if pose is None or output.cmd == ZERO_VELOCITY_CMD:
            return output
        red_positions = tuple(
            (cube.x_m, cube.y_m) for cube in world_model.cubes_by_color(CubeColor.RED, inputs.now_s)
        )
        age_s = world_model.world_age_s(inputs.now_s) or 0.0
        position_uncertainty_m, heading_uncertainty_rad = (
            self._config.perception.motion_uncertainty(
                receipt_age_s=age_s,
                max_linear_mps=self._config.controller.max_linear_mps,
                max_angular_radps=self._config.controller.max_angular_radps,
            )
        )
        next_direction_uncertainty_m = (
            math.hypot(output.cmd.vx_mps, output.cmd.vy_mps)
            * inputs.dt_s
            * min(2.0, heading_uncertainty_rad)
        )
        is_red_safe = is_red_motion_safe(
            pose,
            output.cmd,
            inputs.dt_s,
            red_positions=red_positions,
            position_uncertainty_m=(
                position_uncertainty_m
                + next_direction_uncertainty_m
                + self._config.perception.position_error_bound_m
            ),
        )
        is_border_safe = is_border_motion_safe(
            pose,
            output.cmd,
            inputs.dt_s,
            position_uncertainty_m=position_uncertainty_m,
            heading_uncertainty_rad=heading_uncertainty_rad,
        )
        is_peer_safe = self._is_peer_command_safe(
            pose,
            output.cmd,
            inputs=inputs,
            position_uncertainty_m=position_uncertainty_m + next_direction_uncertainty_m,
        )
        contact_allowed = self._state in (
            PlannerState.PUSH,
            PlannerState.DELIVER,
            PlannerState.GO_TO_APPROACH,
            PlannerState.REQUEST_ZONE,
            PlannerState.LEAVE,
            PlannerState.RECOVER,
        )
        cube_envelope = CubeEnvelopeConfig(
            front_extent_m=ROBOT_CHASSIS_LENGTH_M / 2.0,
            half_width_m=ROBOT_CHASSIS_WIDTH_M / 2.0,
            position_uncertainty_m=position_uncertainty_m
            + self._config.perception.position_error_bound_m,
            heading_uncertainty_rad=heading_uncertainty_rad,
        )
        observed_target = None
        if self._target_cube_id is not None:
            matches = tuple(
                cube
                for cube in world_model.all_cubes(inputs.now_s)
                if cube.cube_id == self._target_cube_id
            )
            if len(matches) == 1 and matches[0].color == self._config.mission.target_color:
                observed_target = matches[0]
        possible_cargo = None
        if observed_target is not None and is_target_front_contact_allowed(
            observed_target,
            pose,
            cube_envelope,
            cmd=output.cmd,
            horizon_s=inputs.dt_s,
            target_cube_id=self._target_cube_id,
            allow_target_contact=contact_allowed,
        ):
            possible_cargo = observed_target
        is_cargo_safe = is_cube_motion_safe(
            pose,
            output.cmd,
            inputs.dt_s,
            cubes=world_model.all_cubes(inputs.now_s),
            config=cube_envelope,
            target_cube_id=self._target_cube_id,
            allow_target_contact=contact_allowed and observed_target is not None,
            possible_carried_cube=possible_cargo,
        )
        cargo_peer_safe = self._is_cargo_peer_command_safe(
            pose,
            output.cmd,
            cargo=possible_cargo,
            inputs=inputs,
            position_uncertainty_m=position_uncertainty_m,
            heading_uncertainty_rad=heading_uncertainty_rad,
        )
        if is_red_safe and is_border_safe and is_peer_safe and is_cargo_safe and cargo_peer_safe:
            return output
        self.reset_motion()
        hold_plan = replace(output.plan, target_pose=pose, path=((pose.x_m, pose.y_m),))
        return replace(output, cmd=ZERO_VELOCITY_CMD, allow_line_escape=False, plan=hold_plan)

    def _is_cargo_peer_command_safe(
        self,
        pose: Pose2D,
        cmd: VelocityCmd,
        *,
        cargo: CubeObservation | None,
        inputs: CycleInputs,
        position_uncertainty_m: float,
        heading_uncertainty_rad: float,
    ) -> bool:
        """Protects possible first-contact cargo against retained peer occupancy."""
        if cargo is None or self._last_peer_pose is None or self._last_peer_received_s is None:
            return True
        return is_cargo_peer_motion_safe(
            pose,
            cmd,
            inputs.dt_s,
            cargo_xy=(cargo.x_m, cargo.y_m),
            peer_pose=self._last_peer_pose,
            peer_age_s=inputs.now_s
            - self._last_peer_received_s
            + self._config.perception.source_latency_bound_s,
            peer_max_speed_mps=max(
                DEFAULT_MAX_WHEEL_SPEED_MPS, self._config.controller.max_linear_mps
            ),
            uncertainty=CargoPeerUncertainty(
                position_m=position_uncertainty_m
                + 2.0 * self._config.perception.position_error_bound_m,
                heading_rad=heading_uncertainty_rad,
            ),
        )

    def _is_peer_command_safe(
        self,
        pose: Pose2D,
        cmd: VelocityCmd,
        *,
        inputs: CycleInputs,
        position_uncertainty_m: float,
    ) -> bool:
        """Retains last observed peer occupancy until vision supplies a newer pose."""
        if self._last_peer_pose is None or self._last_peer_received_s is None:
            return True
        return is_peer_motion_safe(
            pose,
            cmd,
            inputs.dt_s,
            peer_pose=self._last_peer_pose,
            peer_age_s=(
                inputs.now_s
                - self._last_peer_received_s
                + self._config.perception.source_latency_bound_s
            ),
            peer_max_speed_mps=max(
                DEFAULT_MAX_WHEEL_SPEED_MPS,
                self._config.controller.max_linear_mps,
            ),
            position_uncertainty_m=(
                position_uncertainty_m + self._config.perception.position_error_bound_m
            ),
        )

    def _step_unchecked(
        self,
        world_model: WorldModel,
        inputs: CycleInputs,
    ) -> CycleOutput:
        """Advances the state machine by one control cycle.

        Args:
            world_model: Local-clock overhead world model.
            inputs: Cycle timing, sensor reflexes, peer plan, and zone signals.

        Returns:
            CycleOutput with velocity command, zone requests, and plan snapshot.
        """
        own_pose = world_model.own_pose(inputs.now_s)
        if own_pose is None:
            return self._handle_camera_loss(inputs.now_s)

        self._camera_loss_active = False

        if inputs.line_detected:
            return self._handle_line_escape(
                own_pose,
                inputs.now_s,
            )

        if self._state == PlannerState.STOPPED:
            self._state = PlannerState.IDLE

        peer = inputs.peer_plan
        peer_pose = world_model.peer_pose(inputs.now_s)
        peer_is_clear = self._peer_ready_for_handoff(world_model, inputs)
        should_yield_mission = (
            self._config.mission.robot_name == RobotName.FERB.value
            and (self._resume_state if self._state == PlannerState.WAIT else self._state)
            in (PlannerState.IDLE, PlannerState.PARKED, PlannerState.GO_TO_APPROACH)
            and peer is not None
            and peer.name == RobotName.PHINEAS.value
            and 0.0 <= inputs.now_s - peer.received_at_s <= PEER_PLAN_TIMEOUT_S
            and peer.state != PlannerState.STOPPED
            and not peer_is_clear
        )
        if should_yield_mission:
            self._pause_for_priority_handoff(world_model, inputs)
            if inputs.traffic_must_wait:
                self.reset_motion()
                self._record_override_path(own_pose, ZERO_VELOCITY_CMD, inputs.dt_s)
                return self._make_output(cmd=ZERO_VELOCITY_CMD, now_s=inputs.now_s)
            holding_clearance = math.hypot(
                ROBOT_CHASSIS_LENGTH_M, ROBOT_CHASSIS_WIDTH_M
            ) / 2.0 + min(self._config.controller.pos_deadband_m, CUBE_SIZE_M / 2.0)
            holding_pose = self._holding_pose or Pose2D(holding_clearance, holding_clearance, 0.0)
            if peer_pose is not None:
                holding_pose = self._select_hold_query(
                    own_pose,
                    holding_pose,
                    peer_pose=peer_pose,
                    peer_plan=peer,
                    cubes=world_model.all_cubes(inputs.now_s),
                    navigation=self._config.navigation,
                    world_model=world_model,
                    now_s=inputs.now_s,
                )
            self._holding_pose = holding_pose
            holding_controller = replace(
                self._config.controller,
                pos_deadband_m=min(self._config.controller.pos_deadband_m, CUBE_SIZE_M / 2.0),
            )
            cmd = self._drive_transit(
                own_pose,
                holding_pose,
                world_model=world_model,
                inputs=inputs,
                alignment_config=holding_controller,
            )
            return self._make_output(cmd=cmd, now_s=inputs.now_s)

        traffic_output = self._stage_hold_output(
            own_pose, world_model, inputs
        ) or self._handle_traffic_interrupt(
            own_pose,
            inputs,
        )
        if traffic_output is not None:
            return traffic_output

        return self._dispatch_state(
            own_pose,
            world_model,
            inputs,
        )

    def _dispatch_state(
        self,
        own_pose: Pose2D,
        world_model: WorldModel,
        inputs: CycleInputs,
    ) -> CycleOutput:
        """Routes execution to the active state's handler."""
        handlers = {
            PlannerState.IDLE: self._step_idle,
            PlannerState.PARKED: self._step_parked,
            PlannerState.GO_TO_APPROACH: self._step_go_to_approach,
            PlannerState.PUSH: self._step_push,
            PlannerState.REQUEST_ZONE: self._step_request_zone,
            PlannerState.DELIVER: self._step_deliver,
            PlannerState.LEAVE: self._step_leave,
            PlannerState.RECOVER: self._step_recover,
        }
        handler = handlers[self._state]
        return handler(
            own_pose,
            world_model,
            inputs,
        )

    def _handle_camera_loss(self, now_s: float) -> CycleOutput:
        """Stops immediately when overhead pose is missing or stale (> 0.5 s)."""
        if not self._camera_loss_active:
            self.invalidate_planning()
            self._camera_loss_active = True
        self._controller.reset()
        self._state = PlannerState.STOPPED
        return self._make_output(
            cmd=ZERO_VELOCITY_CMD,
            now_s=now_s,
        )

    def _handle_line_escape(
        self,
        own_pose: Pose2D,
        now_s: float,
    ) -> CycleOutput:
        """Commands a safe inward escape pulse off the black border tape."""
        self._controller.reset()
        self._state = PlannerState.STOPPED
        escape_cmd = self._safe_reverse_cmd(
            own_pose,
            compute_line_escape_cmd(
                own_pose,
                escape_speed_mps=self._config.line_escape_speed_mps,
            ),
        )
        self._last_target_pose = Pose2D(
            x_m=ARENA_CENTER_X_M,
            y_m=ARENA_CENTER_Y_M,
            theta_rad=own_pose.theta_rad,
        )
        self._last_path = (
            (own_pose.x_m, own_pose.y_m),
            (ARENA_CENTER_X_M, ARENA_CENTER_Y_M),
        )
        return self._make_output(
            cmd=escape_cmd,
            now_s=now_s,
            allow_line_escape=True,
        )

    def _pause_for_priority_handoff(self, world: WorldModel, inputs: CycleInputs) -> None:
        """Preserves an admitted mission while the empty priority peer finishes relocating."""
        phase = self._resume_state if self._state == PlannerState.WAIT else self._state
        peer = inputs.peer_plan
        keep_assignment = (
            phase == PlannerState.GO_TO_APPROACH
            and self._target_cube_id is not None
            and peer is not None
            and peer.state in (PlannerState.PARKED, PlannerState.WAIT)
            and not peer.target_cube_id
            and not any(
                cube.color == CubeColor.BLUE and not is_cube_in_delivery_zone(cube)
                for cube in world.all_cubes(inputs.now_s)
            )
        )
        self._resume_state = PlannerState.GO_TO_APPROACH if keep_assignment else PlannerState.IDLE
        self._state = PlannerState.WAIT
        if not keep_assignment:
            self._target_cube_id = None
            self._push_plan = None

    def _peer_ready_for_handoff(self, world_model: WorldModel, inputs: CycleInputs) -> bool:
        """Certifies a cooperative handoff, separately from standalone startup policy."""
        peer = inputs.peer_plan
        peer_pose = world_model.peer_pose(inputs.now_s)
        priority_park = default_mission_config(RobotName.PHINEAS.value).park_pose
        return (
            peer is not None
            and peer.name == RobotName.PHINEAS.value
            and 0.0 <= inputs.now_s - peer.received_at_s <= PEER_PLAN_TIMEOUT_S
            and peer.state in (PlannerState.PARKED, PlannerState.WAIT)
            and not peer.target_cube_id
            and peer_pose is not None
            and (
                math.hypot(peer_pose.x_m - priority_park.x_m, peer_pose.y_m - priority_park.y_m)
                <= self._config.controller.pos_deadband_m
                or (
                    advertises_empty_hold(
                        peer_pose, peer, inputs.now_s, own_name=self._config.mission.robot_name
                    )
                    and self._is_approved_handoff_hold(peer_pose)
                    and not any(
                        cube.color == CubeColor.BLUE and not is_cube_in_delivery_zone(cube)
                        for cube in world_model.all_cubes(inputs.now_s)
                    )
                )
            )
        )

    def _is_approved_handoff_hold(self, pose: Pose2D) -> bool:
        """Requires observed arrival at the shared holding catalogue, not a pending zero."""
        tolerance_m = min(self._config.controller.pos_deadband_m, CUBE_SIZE_M / 2.0)
        inset_m = math.hypot(ROBOT_CHASSIS_LENGTH_M, ROBOT_CHASSIS_WIDTH_M) / 2.0 + tolerance_m
        return any(
            math.hypot(pose.x_m - hold.x_m, pose.y_m - hold.y_m) <= tolerance_m
            for hold in cooperative_hold_candidates(inset_m)
        )

    def _safe_reverse_cmd(self, own_pose: Pose2D, cmd: VelocityCmd) -> VelocityCmd:
        """Replaces backward motion that would exit the camera view with an inward strafe."""
        if cmd.vx_mps >= 0.0:
            return cmd

        speed_mps = math.hypot(cmd.vx_mps, cmd.vy_mps)
        if speed_mps <= POINT_EPSILON_M:
            return ZERO_VELOCITY_CMD

        cos_theta = math.cos(own_pose.theta_rad)
        sin_theta = math.sin(own_pose.theta_rad)
        scale = REVERSE_LOOKAHEAD_M / speed_mps
        world_dx = (cos_theta * cmd.vx_mps - sin_theta * cmd.vy_mps) * scale
        world_dy = (sin_theta * cmd.vx_mps + cos_theta * cmd.vy_mps) * scale
        predicted_pose = Pose2D(
            own_pose.x_m + world_dx,
            own_pose.y_m + world_dy,
            own_pose.theta_rad,
        )
        if is_rear_inside_camera_view(predicted_pose):
            return cmd

        center_dx = ARENA_CENTER_X_M - own_pose.x_m
        center_dy = ARENA_CENTER_Y_M - own_pose.y_m
        vy_inward = -sin_theta * center_dx + cos_theta * center_dy
        strafe_sign = 1.0 if vy_inward >= 0.0 else -1.0
        strafe_cmd = VelocityCmd(
            vx_mps=0.0,
            vy_mps=strafe_sign * speed_mps,
            wz_radps=0.0,
        )
        strafe_pose = Pose2D(
            own_pose.x_m - sin_theta * strafe_sign * REVERSE_LOOKAHEAD_M,
            own_pose.y_m + cos_theta * strafe_sign * REVERSE_LOOKAHEAD_M,
            own_pose.theta_rad,
        )
        if is_rear_inside_camera_view(strafe_pose):
            return strafe_cmd

        return ZERO_VELOCITY_CMD

    def _is_peer_zone_active(self, inputs: CycleInputs) -> bool:
        """Returns True when a fresh peer plan is actively requesting or delivering."""
        peer_plan = inputs.peer_plan
        if peer_plan is None:
            return False
        age_s = inputs.now_s - peer_plan.received_at_s
        is_fresh = 0.0 <= age_s <= PEER_PLAN_TIMEOUT_S
        return is_fresh and peer_plan.state in (
            PlannerState.REQUEST_ZONE,
            PlannerState.DELIVER,
        )

    def _handle_traffic_interrupt(
        self,
        own_pose: Pose2D,
        inputs: CycleInputs,
    ) -> CycleOutput | None:
        """Applies WAIT or validated evasion override from the P2P traffic layer."""
        is_zone_critical = self._state in (
            PlannerState.PUSH,
            PlannerState.DELIVER,
            PlannerState.LEAVE,
            PlannerState.RECOVER,
        )
        if is_zone_critical:
            self._traffic_wait_since_s = None
            if self._state == PlannerState.LEAVE and self._is_peer_zone_active(inputs):
                if inputs.traffic_evasion_cmd is not None:
                    self._record_override_path(own_pose, inputs.traffic_evasion_cmd, inputs.dt_s)
                    return self._make_output(cmd=inputs.traffic_evasion_cmd, now_s=inputs.now_s)
                return None

            if inputs.traffic_must_wait or inputs.traffic_evasion_cmd is not None:
                if self._centered_delivery is not None:
                    self._centered_delivery.pause(inputs.dt_s)
                self.reset_motion()
                cmd = ZERO_VELOCITY_CMD if inputs.traffic_must_wait else inputs.traffic_evasion_cmd
                assert cmd is not None
                self._record_override_path(own_pose, cmd, inputs.dt_s)
                return self._make_output(cmd=cmd, now_s=inputs.now_s)
            return None

        in_wait_cooldown = inputs.now_s < self._traffic_wait_cooldown_until_s
        if inputs.traffic_must_wait and not in_wait_cooldown:
            if self._state != PlannerState.WAIT:
                self._resume_state = self._state
                self._state = PlannerState.WAIT
                self._traffic_wait_since_s = inputs.now_s
            elif self._traffic_wait_since_s is None:
                self._traffic_wait_since_s = inputs.now_s

            wait_elapsed_s = inputs.now_s - self._traffic_wait_since_s
            if wait_elapsed_s >= TRAFFIC_WAIT_CAP_S:
                self._traffic_wait_since_s = None
                self._traffic_wait_cooldown_until_s = inputs.now_s + TRAFFIC_WAIT_COOLDOWN_S
                self._state = self._resume_state
                self._invalidate_query_authority()
                _LOGGER.info(
                    "traffic_wait_cap elapsed_s=%.2f cooldown_until_s=%.2f",
                    wait_elapsed_s,
                    self._traffic_wait_cooldown_until_s,
                )
            else:
                self._controller.reset()
                self._record_override_path(own_pose, ZERO_VELOCITY_CMD, inputs.dt_s)
                return self._make_output(
                    cmd=ZERO_VELOCITY_CMD,
                    now_s=inputs.now_s,
                )
        else:
            self._traffic_wait_since_s = None

        if self._state == PlannerState.WAIT:
            self._state = self._resume_state

        if inputs.traffic_evasion_cmd is not None:
            self._record_override_path(own_pose, inputs.traffic_evasion_cmd, inputs.dt_s)
            return self._make_output(
                cmd=inputs.traffic_evasion_cmd,
                now_s=inputs.now_s,
            )

        return None

    def _record_override_path(self, pose: Pose2D, cmd: VelocityCmd, dt_s: float) -> None:
        """Publishes a single Euler command-step preview, not a stale mission route.

        Only the next control interval is represented: an evasion is not a newly
        validated long-horizon mission plan. Actual motion remains separately audited.
        """
        cosine, sine = math.cos(pose.theta_rad), math.sin(pose.theta_rad)
        self._last_target_pose = Pose2D(
            pose.x_m + (cosine * cmd.vx_mps - sine * cmd.vy_mps) * dt_s,
            pose.y_m + (sine * cmd.vx_mps + cosine * cmd.vy_mps) * dt_s,
            wrap_angle(pose.theta_rad + cmd.wz_radps * dt_s),
        )
        self._last_path = ((pose.x_m, pose.y_m),)
        if cmd.vx_mps != 0.0 or cmd.vy_mps != 0.0:
            self._last_path += ((self._last_target_pose.x_m, self._last_target_pose.y_m),)

    def invalidate_planning(self) -> None:
        """Revokes proposals and latches critical execution until explicit safe recovery."""
        phase = self._resume_state if self._state == PlannerState.WAIT else self._state
        if phase in (PlannerState.DELIVER, PlannerState.LEAVE, PlannerState.RECOVER):
            self._execution_revoked = True
            self._revoked_zone_intent |= self._zone_ownership_observed
            self._revoked_phase = phase
            self._centered_delivery = None
        self._invalidate_query_authority()

    def rearm_execution(
        self, world_model: WorldModel, inputs: CycleInputs, *, operator_request_id: int
    ) -> RearmResult:
        """Prepares fresh critical execution for one explicit operator event.

        The adapter must authenticate a distinct manual action and supply a monotonic
        event ID. This method is never called by step, perception, mode/status updates
        or worker completion. A rejected event is consumed, so it cannot later rearm
        automatically when circumstances change. No hardware authority is implied.
        """
        event_status = self._consume_rearm_event(operator_request_id)
        if event_status is not None:
            return RearmResult(event_status)
        own_pose = world_model.own_pose(inputs.now_s)
        if own_pose is None:
            return RearmResult(RearmStatus.STALE_OBSERVATION)
        cube = self._unique_observed_target(world_model, inputs.now_s)
        if cube is None or cube.color != self._config.mission.target_color:
            return RearmResult(RearmStatus.MISSING_TARGET)
        status = self._validate_rearm_context(own_pose, cube, inputs)
        if status is not None:
            return RearmResult(status)
        proposal = self._fresh_delivery_proposal(own_pose, cube, inputs)
        if self._revoked_phase == PlannerState.DELIVER and (
            proposal is None or proposal.stage == Stage.BLOCKED
        ):
            return RearmResult(RearmStatus.AMBIGUOUS_CONTEXT)
        self._commit_rearm(own_pose, cube, inputs, proposal=proposal)
        return RearmResult(RearmStatus.READY)

    def _unique_observed_target(self, world: WorldModel, now_s: float) -> CubeObservation | None:
        matches = tuple(
            cube for cube in world.all_cubes(now_s) if cube.cube_id == self._target_cube_id
        )
        return matches[0] if len(matches) == 1 else None

    def _consume_rearm_event(self, request_id: int) -> RearmStatus | None:
        if type(request_id) is not int or request_id <= 0:
            return RearmStatus.INVALID_REQUEST
        if request_id <= self._last_rearm_request_id:
            return RearmStatus.REPLAYED_REQUEST
        self._last_rearm_request_id = request_id
        return None if self._execution_revoked else RearmStatus.NOT_REVOKED

    def _validate_rearm_context(
        self, pose: Pose2D, cube: CubeObservation, inputs: CycleInputs
    ) -> RearmStatus | None:
        """Validates current phase geometry without inventing a pose-change tolerance."""
        phase = self._revoked_phase
        if (
            phase not in (PlannerState.DELIVER, PlannerState.LEAVE, PlannerState.RECOVER)
            or inputs.line_detected
            or not is_swept_footprint_inside(pose, ZERO_VELOCITY_CMD, 0.0)
        ):
            return RearmStatus.AMBIGUOUS_CONTEXT
        if (self._revoked_zone_intent or phase in (PlannerState.DELIVER, PlannerState.LEAVE)) and (
            not inputs.zone_granted
        ):
            return RearmStatus.ZONE_UNAVAILABLE
        if phase == PlannerState.DELIVER:
            return None if inputs.zone_ready else RearmStatus.ZONE_UNAVAILABLE
        if phase == PlannerState.LEAVE and (
            not self._delivered_ok or not is_cube_in_delivery_zone(cube)
        ):
            return RearmStatus.AMBIGUOUS_CONTEXT
        if phase == PlannerState.RECOVER and is_cube_in_delivery_zone(cube):
            return RearmStatus.AMBIGUOUS_CONTEXT
        return (
            None
            if self._is_fresh_reverse_geometry_clear(pose, phase)
            else (RearmStatus.AMBIGUOUS_CONTEXT)
        )

    def _is_fresh_reverse_geometry_clear(self, pose: Pose2D, phase: PlannerState) -> bool:
        """Checks the reconstructed nominal recovery/exit floor sweep, not future peer motion."""
        speed = self._config.leave_speed_mps
        if speed <= 0.0:
            return False
        distance = self._config.recover_backup_m
        if phase == PlannerState.LEAVE:
            cosine = math.cos(pose.theta_rad)
            if cosine <= 0.0:
                return False
            distance = max(0.0, (pose.x_m - self._config.leave_clear_x_m) / cosine)
        return is_swept_footprint_inside(pose, VelocityCmd(-speed, 0.0, 0.0), distance / speed)

    def _fresh_delivery_proposal(
        self, pose: Pose2D, cube: CubeObservation, inputs: CycleInputs
    ) -> CenteredDelivery | None:
        if self._revoked_phase != PlannerState.DELIVER:
            return None
        slot_x, slot_y = self._resolve_delivery_slot(inputs)
        return CenteredDelivery(
            pose,
            cube,
            now_s=inputs.now_s,
            config=self._config.controller,
            delivery_y_m=slot_y,
            delivery_x_m=slot_x,
        )

    def _commit_rearm(
        self,
        pose: Pose2D,
        cube: CubeObservation,
        inputs: CycleInputs,
        *,
        proposal: CenteredDelivery | None,
    ) -> None:
        """Discards old execution progress and forces a zero-command acceptance tick."""
        phase = self._revoked_phase
        assert phase is not None
        self._invalidate_query_authority()
        self._centered_delivery = proposal
        self._recover_start_pose = pose if phase == PlannerState.RECOVER else None
        self._last_cube_xy = (cube.x_m, cube.y_m)
        self._scoop_lost_since_s = None
        self._deliver_backoff_start = None
        self._deliver_phase = DeliverPhase.STRAIGHT_PUSH
        self._stage_block_reason = None
        self._stage_failed_scene = None
        self._stage_replan_attempts = 0
        self._delivered_ok = phase == PlannerState.LEAVE
        self._state = phase
        self._resume_state = phase
        self._camera_loss_active = False
        self._execution_revoked = False
        self._revoked_phase = None
        self._revoked_zone_intent = False
        self._zone_ownership_observed = inputs.zone_granted
        self._rearm_zero_tick = True

    @property
    def execution_revoked(self) -> bool:
        """Reports the critical hold; fresh observations/results cannot clear it."""
        return self._execution_revoked

    def _invalidate_query_authority(self) -> None:
        """Cancels ordinary query/proposal intent without creating an execution latch."""
        self._clear_reapproach()
        self._push_plan = None
        self._stage_idx = 0
        self._accepted_route_query = None
        self._accepted_route = ()
        self._accepted_route_context = None
        self._last_path = ()
        self.reset_motion()
        if self._planning_gateway is not None:
            self._planning_gateway.invalidate()
        self._planning_scene = None
        self._planning_results.clear()
        self._planning_status = PlanningStatus.CANCELLED

    @property
    def planning_status(self) -> PlanningStatus | None:
        """Reports deferred planning lifecycle without implying motion permission."""
        return self._planning_status

    def _refresh_excluded_cubes(self, world_model: WorldModel, now_s: float) -> None:
        """Clears excluded cubes that shifted significantly so they can be re-evaluated."""
        for cube_id in list(self._excluded_ids):
            recorded_xy = self._excluded_cube_positions.get(cube_id)
            if recorded_xy is None:
                continue
            cube = world_model.cube_by_id(cube_id, now_s)
            if cube is None:
                continue
            if math.hypot(cube.x_m - recorded_xy[0], cube.y_m - recorded_xy[1]) >= (
                EXCLUDED_CUBE_SHIFT_RECHECK_M
            ):
                self._excluded_ids.discard(cube_id)
                self._excluded_cube_positions.pop(cube_id, None)

    def _select_mission(
        self,
        own_pose: Pose2D,
        world_model: WorldModel,
        inputs: CycleInputs,
        *,
        current_target_id: int | None = None,
    ) -> MissionDecision:
        self._refresh_excluded_cubes(world_model, inputs.now_s)
        cubes = world_model.all_cubes(inputs.now_s)
        if self._planning_gateway is None:
            return select_target_cube(
                own_pose,
                cubes,
                inputs.now_s,
                config=self._config.mission,
                current_target_id=current_target_id,
                peer_plan=inputs.peer_plan,
                excluded_ids=frozenset(self._excluded_ids),
                push_plan_cache=self._push_plan_cache,
            )
        if not any(
            cube.color == self._config.mission.target_color
            and cube.cube_id not in self._excluded_ids
            and not is_cube_in_delivery_zone(cube)
            for cube in cubes
        ):
            return MissionDecision(None, None, math.inf, True)
        query = MissionQuery(
            own_pose,
            cubes,
            inputs.now_s,
            self._config.mission,
            current_target_id,
            inputs.peer_plan,
            frozenset(self._excluded_ids),
        )
        outcome = self._query_planner(
            query,
            PlanningKind.MISSION,
            world_model=world_model,
            now_s=inputs.now_s,
            peer_plan=inputs.peer_plan,
        )
        if outcome.status == PlanningStatus.NO_MISSION:
            return MissionDecision(None, None, math.inf, True)
        if outcome.status == PlanningStatus.FEASIBLE and outcome.result is not None:
            decision = outcome.result.value
            assert isinstance(decision, MissionDecision)
            return decision
        raise _PlanningDeferredError

    def _query_planner(
        self,
        query: PlanningQuery,
        kind: PlanningKind,
        *,
        world_model: WorldModel,
        now_s: float,
        peer_plan: PlanSnapshot | None = None,
    ) -> GatewayPoll:
        assert self._planning_gateway is not None
        if self._config.planning_current_observation_enabled:
            return self._query_current_planner(
                query, kind, world_model=world_model, now_s=now_s, peer_plan=peer_plan
            )
        own_pose = world_model.own_pose(now_s)
        assert own_pose is not None
        cubes = world_model.all_cubes(now_s)
        previous = self._planning_scene
        references = [previous] if previous is not None else []
        references.extend(cached_scene for _, cached_scene, _ in self._planning_results)
        for reference in references:
            frozen = self._freeze_query_clock(query, reference.query)
            if planning_semantically_equal(frozen, reference.query):
                query = reference.query
                if isinstance(query, (MissionQuery, CooperativeHoldQuery)):
                    peer_plan = query.peer_plan
                break
        scene = PlanningScene(
            revision=0,
            config_revision=0,
            navigation=self._config.navigation,
            robot_name=self._config.mission.robot_name,
            start=own_pose,
            goal=own_pose,
            cubes=cubes,
            robots=(),
            target_id=self._target_cube_id,
            stage_index=self._stage_idx,
            peer_plan=peer_plan,
            query=query,
        )
        scene = next(
            (
                reference
                for reference in references
                if planning_semantically_equal(scene, reference)
            ),
            scene,
        )
        for cached_kind, cached_scene, cached_outcome in self._planning_results:
            if kind == cached_kind and scene == cached_scene:
                self._planning_status = cached_outcome.status
                return cached_outcome
        outcome = None
        if scene == previous:
            outcome = self._planning_gateway.poll(
                scene,
                now_s=now_s,
                max_age_s=CAMERA_TIMEOUT_S,
            )
        if outcome is None or outcome.status in (PlanningStatus.TIMED_OUT, PlanningStatus.STALE):
            self._planning_scene = scene
            observation_time = now_s - (world_model.world_age_s(now_s) or 0.0)
            outcome = self._planning_gateway.request(
                scene,
                kind=kind,
                observed_at_s=observation_time,
                now_s=now_s,
                deadline_s=now_s + CAMERA_TIMEOUT_S,
                max_age_s=CAMERA_TIMEOUT_S,
            )
        if outcome.status in (
            PlanningStatus.FEASIBLE,
            PlanningStatus.UNREACHABLE,
            PlanningStatus.NO_MISSION,
        ):
            self._planning_results.append((kind, scene, outcome))
            self._planning_results = self._planning_results[-MAX_EXACT_PLANNING_RESULTS:]
        self._planning_status = outcome.status
        return outcome

    def _initialize_planning_witness(self, config: StateMachineConfig) -> None:
        """Initializes control-owned semantic generations without enabling the feature."""
        self._config = config
        self._planning_phase_key: tuple[object, ...] | None = None
        self._planning_phase_generation = 0
        self._planning_config_revision = 1
        self._planning_config_capture = config
        self._planning_tick_time_s: float | None = None
        self._planning_tick_peer_plan: PlanSnapshot | None = None

    def _sync_planning_phase(self) -> None:
        """Records semantic control transitions, never refreshes a worker capture clock."""
        if self._planning_config_capture != self._config:
            self._planning_config_revision += 1
            self._planning_config_capture = self._config
        cursor = self._reapproach_cursor
        key = (
            self._state,
            self._resume_state,
            self._target_cube_id,
            self._stage_idx,
            self._push_plan,
            self._deliver_phase,
            self._execution_revoked,
            None if cursor is None else (cursor.stage_index, cursor.waypoint_index),
            None if self._centered_delivery is None else self._centered_delivery.stage,
            self._reapproach_next_plan,
            self._reapproach_next_index,
        )
        if key != self._planning_phase_key:
            self._planning_phase_generation += 1
            self._planning_phase_key = key

    def _current_planning_observation(
        self,
        query: PlanningQuery,
        *,
        world_model: WorldModel,
        now_s: float,
        peer_plan: PlanSnapshot | None,
    ) -> CurrentPlanningObservation:
        """Captures real current geometry and explicit retained/standalone peer policy."""
        self._sync_planning_phase()
        if peer_plan is None and self._planning_tick_time_s == now_s:
            peer_plan = self._planning_tick_peer_plan
        snapshot = world_model.fresh_snapshot(now_s)
        pose = world_model.own_pose(now_s)
        if snapshot is None or pose is None:
            raise ValueError("Current planning requires a fresh observed own pose")
        phase = self._resume_state if self._state == PlannerState.WAIT else self._state
        observed_peer = world_model.peer_pose(now_s)
        peer_state = (
            "observed"
            if observed_peer is not None
            else "retained"
            if self._last_peer_pose is not None
            else "never_seen_policy"
        )
        peer_pose = observed_peer or self._last_peer_pose
        inputs = CycleInputs(now_s, 0.0, False, peer_plan=peer_plan)
        context = PlanningContext(
            phase=phase,
            phase_generation=self._planning_phase_generation,
            config_revision=self._planning_config_revision,
            peer_name=world_model.config.peer_name,
            peer_pose=peer_pose,
            peer_occupancy=self._reapproach_peer_circles(inputs),
            peer_state=peer_state,
            peer_plan_fresh=peer_plan is not None
            and (0.0 <= now_s - peer_plan.received_at_s <= PEER_PLAN_TIMEOUT_S),
            configuration=(self._config, world_model.config),
        )
        scene = PlanningScene(
            revision=0,
            config_revision=self._planning_config_revision,
            navigation=self._config.navigation,
            robot_name=self._config.mission.robot_name,
            start=pose,
            goal=pose,
            cubes=world_model.all_cubes(now_s),
            robots=tuple(
                robot
                for robot in snapshot.robots
                if world_model.config.min_confidence <= robot.confidence <= 1.0
            ),
            target_id=self._target_cube_id,
            stage_index=self._stage_idx,
            peer_plan=peer_plan,
            query=query,
        )
        return CurrentPlanningObservation(scene, context, snapshot.received_at_s, now_s)

    def _query_current_planner(
        self,
        query: PlanningQuery,
        kind: PlanningKind,
        *,
        world_model: WorldModel,
        now_s: float,
        peer_plan: PlanSnapshot | None,
    ) -> GatewayPoll:
        """Admits unchanged computation against a separate fresh observation witness."""
        assert self._planning_gateway is not None
        try:
            observation = self._current_planning_observation(
                query, world_model=world_model, now_s=now_s, peer_plan=peer_plan
            )
        except ValueError:
            self._planning_gateway.cancel()
            self._planning_scene = None
            self._planning_status = PlanningStatus.STALE
            return GatewayPoll(PlanningStatus.STALE, None, None)
        scene = observation.scene
        outcome = self._planning_gateway.poll(
            scene, now_s=now_s, max_age_s=CAMERA_TIMEOUT_S, observation=observation
        )
        if outcome.status not in (
            PlanningStatus.PENDING,
            PlanningStatus.FEASIBLE,
            PlanningStatus.UNREACHABLE,
            PlanningStatus.NO_MISSION,
            PlanningStatus.FAILED,
        ):
            outcome = self._planning_gateway.request(
                scene,
                kind=kind,
                observed_at_s=observation.received_at_s,
                now_s=now_s,
                deadline_s=now_s + self._config.planning_compute_timeout_s,
                max_age_s=CAMERA_TIMEOUT_S,
                observation=observation,
            )
        self._planning_scene = scene
        self._planning_status = outcome.status
        return outcome

    @staticmethod
    def _freeze_query_clock(query: PlanningQuery, reference: PlanningQuery | None) -> PlanningQuery:
        """Reuses semantic intent only while exact geometry and freshness class match."""
        if not isinstance(query, (MissionQuery, CooperativeHoldQuery)):
            return query
        if type(query) is not type(reference):
            return query
        old_peer, new_peer = reference.peer_plan, query.peer_plan
        if old_peer is not None and new_peer is not None:
            old_fresh = 0 <= reference.now_s - old_peer.received_at_s <= PEER_PLAN_TIMEOUT_S
            new_fresh = 0 <= query.now_s - new_peer.received_at_s <= PEER_PLAN_TIMEOUT_S
            normalized_peer = replace(new_peer, received_at_s=old_peer.received_at_s)
            if old_fresh != new_fresh or normalized_peer != old_peer:
                return query
            query = replace(query, peer_plan=old_peer)
        frozen = replace(query, now_s=reference.now_s)
        return reference if planning_semantically_equal(frozen, reference) else query

    def _plan_push_query(
        self,
        cube_xy: Point2D,
        goal_xy: Point2D,
        obstacles: tuple[Point2D, ...],
        *,
        world_model: WorldModel,
        now_s: float,
    ) -> PushPlan:
        if self._planning_gateway is None:
            return plan_push(cube_xy, goal_xy, obstacles, config=self._config.navigation)
        outcome = self._query_planner(
            PushQuery(cube_xy, goal_xy, obstacles, self._config.navigation),
            PlanningKind.PUSH,
            world_model=world_model,
            now_s=now_s,
        )
        if outcome.status == PlanningStatus.UNREACHABLE:
            return PushPlan(PushMode.UNREACHABLE, None, ())
        if outcome.status == PlanningStatus.FEASIBLE and outcome.result is not None:
            plan = outcome.result.value
            assert isinstance(plan, PushPlan)
            return plan
        raise _PlanningDeferredError

    def _select_hold_query(
        self,
        own_pose: Pose2D,
        current: Pose2D,
        *,
        peer_pose: Pose2D,
        peer_plan: PlanSnapshot,
        cubes: tuple[CubeObservation, ...],
        navigation: NavigationConfig,
        world_model: WorldModel,
        now_s: float,
    ) -> Pose2D:
        if self._planning_gateway is None:
            return select_cooperative_hold(
                own_pose,
                current,
                peer_pose=peer_pose,
                peer_plan=peer_plan,
                cubes=cubes,
                navigation=navigation,
                now_s=now_s,
                peer_release_distance_assumption_m=(
                    self._config.peer_release_distance_assumption_m
                ),
            )
        query = CooperativeHoldQuery(
            own_pose,
            current,
            peer_pose,
            peer_plan,
            cubes,
            navigation,
            now_s,
            peer_release_distance_assumption_m=self._config.peer_release_distance_assumption_m,
        )
        outcome = self._query_planner(
            query,
            PlanningKind.COOPERATIVE_HOLD,
            world_model=world_model,
            now_s=now_s,
            peer_plan=peer_plan,
        )
        if outcome.status == PlanningStatus.FEASIBLE and outcome.result is not None:
            hold = outcome.result.value
            assert isinstance(hold, Pose2D)
            return hold
        raise _PlanningDeferredError(target_pose=current)

    def _plan_route_query(
        self,
        query: TransitQuery | OrientedIngressQuery,
        *,
        world_model: WorldModel,
        now_s: float,
    ) -> tuple[Point2D, ...]:
        if self._planning_gateway is None:
            if isinstance(query, TransitQuery):
                return plan_transit_waypoints(
                    query.start_xy, query.goal_xy, query.obstacles, config=query.config
                )
            return plan_fixed_yaw_ingress(
                query.start,
                query.goal,
                target=query.target,
                obstacles=query.obstacles,
                border_margin_m=query.border_margin_m,
            )
        reused = self._reuse_transit_route(query)
        if reused:
            return reused
        kind = (
            PlanningKind.TRANSIT
            if isinstance(query, TransitQuery)
            else PlanningKind.ORIENTED_INGRESS
        )
        outcome = self._query_planner(
            query,
            kind,
            world_model=world_model,
            now_s=now_s,
        )
        if outcome.status == PlanningStatus.UNREACHABLE:
            return ()
        if outcome.status == PlanningStatus.FEASIBLE and outcome.result is not None:
            route = outcome.result.value
            assert isinstance(route, tuple)
            self._accepted_route_query = query
            self._accepted_route = route
            self._accepted_route_context = (self._state, self._target_cube_id, self._stage_idx)
            return route
        raise _PlanningDeferredError(target_pose=self._last_target_pose)

    def _reuse_transit_route(
        self, query: TransitQuery | OrientedIngressQuery
    ) -> tuple[Point2D, ...]:
        """Revalidates a bounded connector while retaining exact unchanged route obstacles."""
        accepted = self._accepted_route_query
        context = (self._state, self._target_cube_id, self._stage_idx)
        if accepted is None or type(query) is not type(accepted):
            return ()
        if context != self._accepted_route_context:
            return ()
        if isinstance(query, TransitQuery):
            normalized = replace(query, start_xy=accepted.start_xy)
        else:
            if query.start.theta_rad != accepted.start.theta_rad:
                return ()
            normalized = replace(query, start=accepted.start)
        if not planning_semantically_equal(normalized, accepted):
            return ()
        for index in range(len(self._accepted_route) - 1, -1, -1):
            endpoint = self._accepted_route[index]
            if isinstance(query, TransitQuery):
                clear = all(
                    is_inside_virtual_margin(point, margin_m=query.config.border_margin_m)
                    for point in (query.start_xy, endpoint)
                ) and all(
                    distance_point_to_segment((x, y), query.start_xy, endpoint) >= radius
                    for x, y, radius in query.obstacles
                )
            else:
                clear = is_fixed_yaw_ingress_edge_clear(
                    query.start, endpoint, target=query.target, obstacles=query.obstacles
                )
            if clear:
                self._accepted_route = self._accepted_route[index:]
                return self._accepted_route
        return ()

    def _step_idle(
        self,
        own_pose: Pose2D,
        world_model: WorldModel,
        inputs: CycleInputs,
    ) -> CycleOutput:
        """Selects the lowest-cost cube of own color or transitions to PARKED."""
        decision = self._select_mission(
            own_pose,
            world_model,
            inputs,
            current_target_id=self._target_cube_id,
        )
        if decision.should_park or decision.target_cube is None or decision.push_plan is None:
            self._target_cube_id = None
            self._push_plan = None
            self._state = PlannerState.PARKED
            return self._step_parked(
                own_pose,
                world_model,
                inputs,
            )

        self._target_cube_id = decision.target_cube.cube_id
        self._last_cube_xy = (
            decision.target_cube.x_m,
            decision.target_cube.y_m,
        )
        self._push_plan = decision.push_plan
        self._stage_idx = 0
        self._scoop_lost_since_s = None
        self._recover_retries = 0
        self._delivered_ok = False
        self._state = PlannerState.GO_TO_APPROACH
        return self._step_go_to_approach(
            own_pose,
            world_model,
            inputs,
        )

    def _step_parked(
        self,
        own_pose: Pose2D,
        world_model: WorldModel,
        inputs: CycleInputs,
    ) -> CycleOutput:
        """Drives to the safe left parking corner and wakes if a new own cube appears."""
        decision = self._select_mission(own_pose, world_model, inputs)
        if decision.should_park and self._excluded_ids:
            self._excluded_ids.clear()
            self._excluded_cube_positions.clear()
            decision = self._select_mission(own_pose, world_model, inputs)
        if not decision.should_park and decision.target_cube is not None:
            self._state = PlannerState.IDLE
            return self._step_idle(
                own_pose,
                world_model,
                inputs,
            )

        park_pose = self._courtesy_park_pose(own_pose, world_model, inputs)
        cmd = self._drive_transit(
            own_pose,
            park_pose,
            world_model=world_model,
            inputs=inputs,
            alignment_config=replace(
                self._config.controller,
                pos_deadband_m=min(self._config.controller.pos_deadband_m, CUBE_SIZE_M / 2.0),
            )
            if park_pose != self._config.mission.park_pose
            else None,
        )
        return self._make_output(
            cmd=cmd,
            now_s=inputs.now_s,
        )

    def _courtesy_park_pose(
        self, own_pose: Pose2D, world_model: WorldModel, inputs: CycleInputs
    ) -> Pose2D:
        """Yields unused parking space to a fresh active peer, then resumes actual parking."""
        park = self._config.mission.park_pose
        peer = inputs.peer_plan
        peer_pose = world_model.peer_pose(inputs.now_s)
        cubes = world_model.all_cubes(inputs.now_s)
        if (
            self._target_cube_id is not None
            or peer is None
            or peer_pose is None
            or peer.name == self._config.mission.robot_name
            or peer.name not in (RobotName.PHINEAS.value, RobotName.FERB.value)
            or not peer.target_cube_id
            or peer.state in (PlannerState.PARKED, PlannerState.STOPPED)
            or not 0.0 <= inputs.now_s - peer.received_at_s <= PEER_PLAN_TIMEOUT_S
            or any(
                c.color == self._config.mission.target_color and not is_cube_in_delivery_zone(c)
                for c in cubes
            )
        ):
            return park
        inset = math.hypot(ROBOT_CHASSIS_LENGTH_M, ROBOT_CHASSIS_WIDTH_M) / 2.0 + min(
            self._config.controller.pos_deadband_m, CUBE_SIZE_M / 2.0
        )
        default_hold = Pose2D(
            inset, ARENA_HEIGHT_M - inset if park.y_m > ARENA_CENTER_Y_M else inset, 0.0
        )
        self._holding_pose = self._select_hold_query(
            own_pose,
            self._holding_pose or default_hold,
            peer_pose=peer_pose,
            peer_plan=peer,
            cubes=cubes,
            navigation=self._config.navigation,
            world_model=world_model,
            now_s=inputs.now_s,
        )
        return self._holding_pose

    def _step_go_to_approach(
        self,
        own_pose: Pose2D,
        world_model: WorldModel,
        inputs: CycleInputs,
    ) -> CycleOutput:
        """Transits around red cubes to align at approach pose A behind the target cube."""
        cube = self._current_cube(
            world_model,
            inputs.now_s,
        )
        if cube is None or is_cube_in_delivery_zone(cube):
            return self._reset_to_idle(inputs.now_s)

        stage_goal = self._active_stage_goal(
            cube,
            world_model,
            inputs.now_s,
        )
        if stage_goal is None:
            return self._reset_to_idle(inputs.now_s)

        approach_pose = self._active_approach_pose(
            cube,
            stage_goal,
        )
        alignment = self._push_alignment_config(cube, stage_goal)
        if is_at_pose(own_pose, approach_pose, alignment):
            self._scoop_lost_since_s = None
            self._state = PlannerState.PUSH
            return self._step_push(
                own_pose,
                world_model,
                inputs,
            )

        cmd = self._drive_transit(
            own_pose,
            approach_pose,
            world_model=world_model,
            inputs=inputs,
            alignment_config=alignment,
        )
        return self._make_output(
            cmd=cmd,
            now_s=inputs.now_s,
        )

    def _step_push(
        self,
        own_pose: Pose2D,
        world_model: WorldModel,
        inputs: CycleInputs,
    ) -> CycleOutput:
        """Pushes the cube straight toward the current stage goal or pre-zone line."""
        cube = self._current_cube(
            world_model,
            inputs.now_s,
        )
        if (
            self._stage_block_reason is not None
            or cube is None
            or not is_cube_in_scoop(own_pose, cube, config=self._config)
        ):
            return self._stage_hold_output(
                own_pose, world_model, inputs
            ) or self._handle_scoop_loss(
                own_pose,
                inputs.now_s,
                want_zone=False,
            )

        self._scoop_lost_since_s = None

        stage_goal = self._active_stage_goal(
            cube,
            world_model,
            inputs.now_s,
        )
        if stage_goal is None:
            return self._reset_to_idle(inputs.now_s)

        is_final_stage = (
            self._push_plan is None or self._stage_idx >= len(self._push_plan.waypoints) - 1
        )
        if is_final_stage and cube.x_m >= PRE_ZONE_X_M - self._config.pre_zone_tolerance_m:
            self._controller.reset()
            self._state = PlannerState.REQUEST_ZONE
            return self._step_request_zone(
                own_pose,
                world_model,
                inputs,
            )

        dist_to_stage = math.hypot(
            stage_goal[0] - cube.x_m,
            stage_goal[1] - cube.y_m,
        )
        stage_tolerance_m = min(self._config.stage_arrival_m, CUBE_SIZE_M / 2.0)
        if not is_final_stage and dist_to_stage <= stage_tolerance_m:
            return self._begin_stage_reapproach(own_pose, cube, world_model, inputs=inputs)

        heading = math.atan2(stage_goal[1] - cube.y_m, stage_goal[0] - cube.x_m)
        heading_error = wrap_angle(heading - own_pose.theta_rad)
        cross_track_m = abs(math.sin(heading_error)) * dist_to_stage
        if math.cos(heading_error) <= 0.0 or cross_track_m > CUBE_SIZE_M / 2.0:
            # This is a planned cube-free correction, not evidence of a lost cube.
            self._recover_start_pose = own_pose
            self._state = PlannerState.RECOVER
            self.reset_motion()
            return self._make_output(cmd=ZERO_VELOCITY_CMD, now_s=inputs.now_s)
        self._last_target_pose = Pose2D(stage_goal[0], stage_goal[1], heading)
        self._last_path = ((own_pose.x_m, own_pose.y_m), stage_goal)
        desired = VelocityCmd(self._config.controller.max_linear_mps, 0.0, 0.0)
        previous = VelocityCmd(self._last_cmd.vx_mps, 0.0, 0.0)
        cmd = ramp_velocity(previous, desired, inputs.dt_s, config=self._config.controller)
        return self._make_output(
            cmd=cmd,
            now_s=inputs.now_s,
        )

    def _stage_hold_output(
        self, own_pose: Pose2D, world_model: WorldModel, inputs: CycleInputs
    ) -> CycleOutput | None:
        """Holds a failed exact scene, permitting a bounded retry after relevant change."""
        if self._stage_block_reason is None:
            return None
        if self._stage_failed_scene != self._stage_scene(world_model, inputs.now_s):
            self._stage_block_reason = None
            self._stage_failed_scene = None
            self._stage_replan_attempts = 0
            return None
        self.reset_motion()
        self._record_override_path(own_pose, ZERO_VELOCITY_CMD, inputs.dt_s)
        return self._make_output(cmd=ZERO_VELOCITY_CMD, now_s=inputs.now_s)

    def _stage_scene(self, world_model: WorldModel, now_s: float) -> tuple[object, ...]:
        final_goal = (
            self._push_plan.waypoints[-1] if self._push_plan and self._push_plan.waypoints else None
        )
        return (
            tuple(
                (cube.cube_id, cube.color, cube.x_m, cube.y_m)
                for cube in world_model.all_cubes(now_s)
            ),
            self._target_cube_id,
            self._config.navigation,
            final_goal,
        )

    def _advance_observed_stage(
        self, cube: CubeObservation, world_model: WorldModel, now_s: float
    ) -> bool:
        """Revalidates actual arrival and attempts one bounded replacement before release."""
        assert self._push_plan is not None
        next_goal = self._push_plan.waypoints[self._stage_idx + 1]
        obstacles = tuple(
            (other.x_m, other.y_m)
            for other in world_model.all_cubes(now_s)
            if other.cube_id != cube.cube_id
        )
        if is_stage_reapproach_clear(
            (cube.x_m, cube.y_m),
            next_goal,
            obstacles,
            config=self._config.navigation,
            arrival_tolerance_m=self._config.navigation.stage_arrival_reserve_m,
        ) or self._observed_push_corridor_clear(cube, next_goal, world=world_model, now_s=now_s):
            self._stage_idx += 1
            return True
        # At most one replan per original stage; the finite stage count bounds work.
        if self._stage_replan_attempts >= len(self._push_plan.waypoints):
            self._stage_failed_scene = self._stage_scene(world_model, now_s)
            self._stage_block_reason = "observed_stage_replan_budget_exhausted"
            return False
        replacement = self._plan_push_query(
            (cube.x_m, cube.y_m),
            self._push_plan.waypoints[-1],
            obstacles,
            world_model=world_model,
            now_s=now_s,
        )
        self._stage_replan_attempts += 1
        if replacement.mode == PushMode.UNREACHABLE:
            self._stage_failed_scene = self._stage_scene(world_model, now_s)
            self._stage_block_reason = "observed_stage_replan_unreachable"
            return False
        self._push_plan = replacement
        self._stage_idx = 0
        return True

    def _observed_push_corridor_clear(
        self, cube: CubeObservation, goal: Point2D, *, world: WorldModel, now_s: float
    ) -> bool:
        """Certifies only an observed next push; explicit reapproach remains mandatory."""
        config = self._config.navigation
        approach = compute_approach_pose(
            (cube.x_m, cube.y_m), goal, offset_m=config.approach_offset_m
        )
        if not is_inside_virtual_margin(
            (approach.x_m, approach.y_m), margin_m=config.border_margin_m
        ):
            return False
        return is_observed_push_corridor_safe(
            cube,
            goal,
            other_cubes=tuple(c for c in world.all_cubes(now_s) if c.cube_id != cube.cube_id),
            approach_offset_m=config.approach_offset_m,
            reserve_m=max(
                MIN_NON_TARGET_RESERVE_M,
                config.corridor_half_width_m - NOMINAL_RED_CHASSIS_CLEARANCE_M,
            ),
            arrival_reserve_m=config.stage_arrival_reserve_m,
        )

    @property
    def reapproach_block_reason(self) -> str | None:
        """Distinguishes current peer occupancy from completed transition search failure."""
        return self._reapproach_block_reason

    def _begin_stage_reapproach(
        self, pose: Pose2D, cube: CubeObservation, world: WorldModel, *, inputs: CycleInputs
    ) -> CycleOutput:
        if self._reapproach_next_plan is None:
            previous_plan, previous_index = self._push_plan, self._stage_idx
            if not self._advance_observed_stage(cube, world, inputs.now_s):
                return self._make_output(cmd=ZERO_VELOCITY_CMD, now_s=inputs.now_s)
            self._reapproach_next_plan = self._push_plan
            self._reapproach_next_index = self._stage_idx
            self._push_plan, self._stage_idx = previous_plan, previous_index
        return self._step_reapproach(pose, world, inputs)

    def _reapproach_peer_circles(
        self, inputs: CycleInputs
    ) -> tuple[tuple[float, float, float], ...]:
        if self._last_peer_pose is None or self._last_peer_received_s is None:
            return ()
        age = max(0.0, inputs.now_s - self._last_peer_received_s)
        base = (
            HOLD_PEER_CLEARANCE_M
            if advertises_empty_hold(
                self._last_peer_pose,
                inputs.peer_plan,
                inputs.now_s,
                own_name=self._config.mission.robot_name,
            )
            else PEER_COLLISION_ALERT_M
        )
        radius = base + age * max(
            DEFAULT_MAX_WHEEL_SPEED_MPS, self._config.controller.max_linear_mps
        )
        return ((self._last_peer_pose.x_m, self._last_peer_pose.y_m, radius),)

    def _reapproach_query(
        self, pose: Pose2D, cube: CubeObservation, world: WorldModel, *, inputs: CycleInputs
    ) -> ReapproachQuery:
        assert self._reapproach_next_plan is not None
        goal = self._reapproach_next_plan.waypoints[self._reapproach_next_index]
        return ReapproachQuery(
            pose,
            cube,
            compute_approach_pose(
                (cube.x_m, cube.y_m), goal, offset_m=self._config.navigation.approach_offset_m
            ),
            tuple(
                other for other in world.all_cubes(inputs.now_s) if other.cube_id != cube.cube_id
            ),
            self._reapproach_peer_circles(inputs),
            MIN_NON_TARGET_RESERVE_M,
            0.0 if self._reapproach_released else self._config.recover_backup_m,
        )

    def _admit_reapproach(
        self, query: ReapproachQuery, world: WorldModel, inputs: CycleInputs
    ) -> ReapproachPlan | None:
        if any(
            math.hypot(query.next_approach.x_m - x, query.next_approach.y_m - y)
            < max(radius, PEER_RADIUS_FLOOR_M + query.reserve_m)
            for x, y, radius in query.peer_obstacles
        ):
            self._reapproach_block_reason = "peer_blocks_transition_goal"
            return None
        if planning_semantically_equal(query, self._reapproach_failed_query):
            return None
        self._reapproach_block_reason = None
        assert self._reapproach_next_plan is not None
        if self._reapproach_queries >= len(self._reapproach_next_plan.waypoints) + 1:
            self._reapproach_block_reason = "transition_replan_budget_exhausted"
            return None
        if self._planning_gateway is None:
            stages = plan_reapproach_transition(
                query.start,
                query.target,
                query.next_approach,
                other_cubes=query.other_cubes,
                peer_obstacles=query.peer_obstacles,
                reserve_m=query.reserve_m,
                backoff_distance_m=query.backoff_distance_m,
            )
            proposal = ReapproachPlan(stages) if stages is not None else None
        else:
            outcome = self._query_planner(
                query, PlanningKind.REAPPROACH, world_model=world, now_s=inputs.now_s
            )
            if outcome.status == PlanningStatus.UNREACHABLE:
                proposal = None
            elif outcome.status == PlanningStatus.FEASIBLE and outcome.result is not None:
                assert isinstance(outcome.result.value, ReapproachPlan)
                proposal = outcome.result.value
            else:
                raise _PlanningDeferredError(target_pose=query.next_approach)
        self._reapproach_queries += 1
        if proposal is None:
            self._reapproach_failed_query = query
            self._reapproach_block_reason = "transition_unreachable"
        return proposal

    def _step_reapproach(self, pose: Pose2D, world: WorldModel, inputs: CycleInputs) -> CycleOutput:
        cube = self._unique_observed_target(world, inputs.now_s)
        if cube is None or cube.color != self._config.mission.target_color:
            self._state = PlannerState.RECOVER
            self.invalidate_planning()
            return self._revoked_execution_hold(world, inputs)
        query = self._reapproach_query(pose, cube, world, inputs=inputs)
        if self._reapproach_cursor is None:
            proposal = self._admit_reapproach(query, world, inputs)
            if proposal is not None:
                self._reapproach_cursor = ReapproachCursor(
                    proposal,
                    target=cube,
                    reserve_m=query.reserve_m,
                    release_ahead_m=self._config.scoop_max_ahead_m,
                )
                self._state = PlannerState.RECOVER
            self.reset_motion()
            self._record_override_path(pose, ZERO_VELOCITY_CMD, inputs.dt_s)
            self._last_target_pose = query.next_approach
            return self._make_output(cmd=ZERO_VELOCITY_CMD, now_s=inputs.now_s)
        return self._advance_reapproach_cursor(pose, query, inputs)

    def _advance_reapproach_cursor(
        self, pose: Pose2D, query: ReapproachQuery, inputs: CycleInputs
    ) -> CycleOutput:
        cursor = self._reapproach_cursor
        assert cursor is not None and self._reapproach_next_plan is not None
        goal = self._reapproach_next_plan.waypoints[self._reapproach_next_index]
        config = self._push_alignment_config(query.target, goal)
        if cursor.phase == ReapproachKind.BACKOFF:
            config = replace(
                config, max_linear_mps=min(config.max_linear_mps, self._config.leave_speed_mps)
            )
        result = cursor.step(
            pose,
            target=query.target,
            other_cubes=query.other_cubes,
            peer_obstacles=query.peer_obstacles,
            dt_s=inputs.dt_s,
            config=config,
        )
        self._reapproach_released |= cursor.release_completed
        self._last_target_pose = result.target
        self._last_path = result.path
        if result.needs_replan:
            self._reapproach_cursor = None
            self.reset_motion()
        elif result.complete:
            self._push_plan = self._reapproach_next_plan
            self._stage_idx = self._reapproach_next_index
            self._clear_reapproach()
            self._state = PlannerState.GO_TO_APPROACH
            self.reset_motion()
        return self._make_output(cmd=result.cmd, now_s=inputs.now_s)

    def _slot_heading_error_rad(
        self,
        own_pose: Pose2D,
        cube: CubeObservation,
        *,
        inputs: CycleInputs,
    ) -> tuple[Point2D, float, float]:
        """Returns (slot_xy, slot_heading_rad, wrapped_heading_error_rad)."""
        slot_xy = self._resolve_delivery_slot(inputs)
        slot_heading = wrap_angle(
            math.atan2(
                slot_xy[1] - cube.y_m,
                slot_xy[0] - cube.x_m,
            )
        )
        heading_err_rad = wrap_angle(slot_heading - own_pose.theta_rad)
        return slot_xy, slot_heading, heading_err_rad

    def _step_request_zone(
        self,
        own_pose: Pose2D,
        world_model: WorldModel,
        inputs: CycleInputs,
    ) -> CycleOutput:
        """Aligns with the delivery slot, then waits cleanly until Perry grants the lease."""
        cube = self._current_cube(
            world_model,
            inputs.now_s,
        )
        if cube is None:
            return self._reset_to_idle(inputs.now_s)

        self._last_target_pose = own_pose
        self._last_path = ((own_pose.x_m, own_pose.y_m),)

        if inputs.zone_ready and inputs.zone_granted:
            self._enter_deliver(
                own_pose,
                cube,
                inputs=inputs,
            )
            return self._step_deliver(
                own_pose,
                world_model,
                inputs,
            )

        slot_xy, _, heading_err_rad = self._slot_heading_error_rad(
            own_pose,
            cube,
            inputs=inputs,
        )
        if abs(heading_err_rad) > self._config.deliver_realign_rad:
            in_scoop = is_cube_in_scoop(
                own_pose,
                cube,
                config=self._config,
                max_lateral_m=self._config.deliver_scoop_max_lateral_m,
            )
            if in_scoop:
                self._scoop_lost_since_s = None
                backoff_cmd = self._safe_reverse_cmd(
                    own_pose,
                    VelocityCmd(
                        vx_mps=-self._config.leave_speed_mps,
                        vy_mps=0.0,
                        wz_radps=0.0,
                    ),
                )
                return self._make_output(
                    cmd=backoff_cmd,
                    now_s=inputs.now_s,
                    want_zone=False,
                )

            approach_pose = compute_approach_pose(
                (cube.x_m, cube.y_m),
                slot_xy,
                offset_m=self._config.navigation.approach_offset_m,
            )
            try:
                cmd = self._drive_transit(
                    own_pose,
                    approach_pose,
                    world_model=world_model,
                    inputs=inputs,
                )
            except _PlanningDeferredError as pending:
                raise _PlanningDeferredError(
                    want_zone=False,
                    target_pose=pending.target_pose,
                ) from pending
            return self._make_output(
                cmd=cmd,
                now_s=inputs.now_s,
                want_zone=False,
            )

        self._scoop_lost_since_s = None

        peer_plan = inputs.peer_plan
        should_clear_staging = (
            not inputs.zone_granted
            and peer_plan is not None
            and 0.0 <= inputs.now_s - peer_plan.received_at_s <= PEER_PLAN_TIMEOUT_S
            and peer_plan.state in (PlannerState.DELIVER, PlannerState.LEAVE)
        )
        if should_clear_staging:
            holding_pose = Pose2D(
                self._config.mission.park_pose.x_m,
                self._config.mission.park_pose.y_m,
                own_pose.theta_rad,
            )
            try:
                cmd = self._drive_transit(
                    own_pose, holding_pose, world_model=world_model, inputs=inputs
                )
            except _PlanningDeferredError as pending:
                raise _PlanningDeferredError(
                    want_zone=True, target_pose=pending.target_pose
                ) from pending
            return self._make_output(cmd=cmd, now_s=inputs.now_s, want_zone=True)

        self._controller.reset()
        return self._make_output(
            cmd=ZERO_VELOCITY_CMD,
            now_s=inputs.now_s,
            want_zone=inputs.zone_ready,
        )

    def _enter_deliver(
        self,
        own_pose: Pose2D,
        cube: CubeObservation,
        *,
        inputs: CycleInputs,
    ) -> None:
        """Enters DELIVER, scheduling cube-free realignment if misaligned with slot."""
        slot_xy, _, raw_err_rad = self._slot_heading_error_rad(
            own_pose,
            cube,
            inputs=inputs,
        )
        slot_x, slot_y = slot_xy
        self._centered_delivery = CenteredDelivery(
            own_pose,
            cube,
            now_s=inputs.now_s,
            config=self._config.controller,
            delivery_y_m=slot_y,
            delivery_x_m=slot_x,
        )
        heading_err_rad = abs(raw_err_rad)
        self._scoop_lost_since_s = None
        self._controller.reset()
        self._last_cmd = ZERO_VELOCITY_CMD
        if heading_err_rad > self._config.deliver_realign_rad:
            self._deliver_phase = DeliverPhase.ALIGN_BACKOFF
            self._deliver_backoff_start = own_pose
        else:
            self._deliver_phase = DeliverPhase.STRAIGHT_PUSH
            self._deliver_backoff_start = None
        self._state = PlannerState.DELIVER

    def _resolve_delivery_slot(self, inputs: CycleInputs) -> Point2D:
        """Returns the target delivery slot clamped to ZONE_MAX_X_M."""
        raw_slot = inputs.delivery_slot_xy or self._config.default_delivery_slot
        return (
            min(
                raw_slot[0],
                ZONE_MAX_X_M,
            ),
            raw_slot[1],
        )

    def _step_deliver(
        self,
        own_pose: Pose2D,
        world_model: WorldModel,
        inputs: CycleInputs,
    ) -> CycleOutput:
        """Aligns without the cube if needed, then pushes straight into the slot."""
        cube = self._current_cube(
            world_model,
            inputs.now_s,
        )
        if cube is None:
            self._delivered_ok = False
            self._state = PlannerState.LEAVE
            return self._step_leave(
                own_pose,
                world_model,
                inputs,
            )

        delivery_complete = is_cube_in_delivery_zone(cube) and (
            self._centered_delivery is None or self._centered_delivery.is_complete(cube)
        )
        if delivery_complete:
            self._delivered_ok = True
            self._controller.reset()
            self._state = PlannerState.LEAVE
            return self._step_leave(
                own_pose,
                world_model,
                inputs,
            )

        if self._centered_delivery is not None:
            return self._step_centered_delivery(
                own_pose, cube, world_model=world_model, inputs=inputs
            )

        slot_xy = self._resolve_delivery_slot(inputs)
        if self._deliver_phase == DeliverPhase.ALIGN_BACKOFF:
            return self._step_deliver_backoff(
                own_pose,
                inputs=inputs,
            )

        if self._deliver_phase == DeliverPhase.ALIGN_APPROACH:
            return self._step_deliver_approach(
                own_pose,
                cube,
                slot_xy=slot_xy,
                world_model=world_model,
                inputs=inputs,
            )

        return self._step_deliver_straight_push(
            own_pose,
            cube,
            slot_xy=slot_xy,
            world_model=world_model,
            inputs=inputs,
        )

    def _step_centered_delivery(
        self,
        own_pose: Pose2D,
        cube: CubeObservation,
        *,
        world_model: WorldModel,
        inputs: CycleInputs,
    ) -> CycleOutput:
        """Runs centered staging while retaining scoop-loss and lease protections."""
        assert self._centered_delivery is not None
        is_contact_phase = self._centered_delivery.stage in (Stage.PUSH, Stage.FINAL_PUSH)
        if is_contact_phase and not is_cube_in_scoop(own_pose, cube, config=self._config):
            return self._handle_scoop_loss(own_pose, inputs.now_s, want_zone=True)
        self._scoop_lost_since_s = None
        cmd = self._centered_delivery.step(
            own_pose,
            cube,
            now_s=inputs.now_s,
            dt_s=inputs.dt_s,
            red_positions=tuple(
                (red.x_m, red.y_m)
                for red in world_model.cubes_by_color(CubeColor.RED, inputs.now_s)
            ),
        )
        self._last_target_pose = self._centered_delivery.target
        self._last_path = (
            (own_pose.x_m, own_pose.y_m),
            (self._last_target_pose.x_m, self._last_target_pose.y_m),
        )
        return self._make_output(cmd=cmd, now_s=inputs.now_s, want_zone=True)

    def _step_deliver_backoff(
        self,
        own_pose: Pose2D,
        *,
        inputs: CycleInputs,
    ) -> CycleOutput:
        """Backs straight away from the cube before rotating toward the slot."""
        if self._deliver_backoff_start is None:
            self._deliver_backoff_start = own_pose

        backed_m = math.hypot(
            own_pose.x_m - self._deliver_backoff_start.x_m,
            own_pose.y_m - self._deliver_backoff_start.y_m,
        )
        if backed_m >= self._config.recover_backup_m:
            self._deliver_backoff_start = None
            self._controller.reset()
            self._deliver_phase = DeliverPhase.ALIGN_APPROACH
            return self._make_output(
                cmd=ZERO_VELOCITY_CMD,
                now_s=inputs.now_s,
                want_zone=True,
            )

        reverse_cmd = VelocityCmd(
            vx_mps=-self._config.leave_speed_mps,
            vy_mps=0.0,
            wz_radps=0.0,
        )
        self._last_target_pose = own_pose
        self._last_path = ((own_pose.x_m, own_pose.y_m),)
        return self._make_output(
            cmd=reverse_cmd,
            now_s=inputs.now_s,
            want_zone=True,
        )

    def _step_deliver_approach(
        self,
        own_pose: Pose2D,
        cube: CubeObservation,
        *,
        slot_xy: Point2D,
        world_model: WorldModel,
        inputs: CycleInputs,
    ) -> CycleOutput:
        """Moves behind the cube along the slot heading without carrying it."""
        approach_pose = compute_approach_pose(
            (cube.x_m, cube.y_m),
            slot_xy,
            offset_m=self._config.navigation.approach_offset_m,
        )
        if is_at_pose(own_pose, approach_pose, self._config.controller):
            self._scoop_lost_since_s = None
            self._controller.reset()
            self._last_cmd = ZERO_VELOCITY_CMD
            self._deliver_phase = DeliverPhase.STRAIGHT_PUSH
            return self._step_deliver_straight_push(
                own_pose,
                cube,
                slot_xy=slot_xy,
                world_model=world_model,
                inputs=inputs,
            )

        cmd = self._drive_transit(
            own_pose,
            approach_pose,
            world_model=world_model,
            inputs=inputs,
        )
        return self._make_output(
            cmd=cmd,
            now_s=inputs.now_s,
            want_zone=True,
        )

    def _step_deliver_straight_push(
        self,
        own_pose: Pose2D,
        cube: CubeObservation,
        *,
        slot_xy: Point2D,
        world_model: WorldModel,
        inputs: CycleInputs,
    ) -> CycleOutput:
        """Pushes the cube straight into the delivery slot with debounced scoop check."""
        in_scoop = is_cube_in_scoop(
            own_pose,
            cube,
            config=self._config,
            max_lateral_m=self._config.deliver_scoop_max_lateral_m,
        )
        if not in_scoop:
            return self._handle_scoop_loss(
                own_pose,
                inputs.now_s,
                want_zone=True,
            )

        self._scoop_lost_since_s = None
        if own_pose.x_m >= ZONE_MAX_X_M:
            self._delivered_ok = False
            self._state = PlannerState.LEAVE
            return self._step_leave(
                own_pose,
                world_model,
                inputs,
            )

        slot_heading = wrap_angle(
            math.atan2(
                slot_xy[1] - own_pose.y_m,
                slot_xy[0] - own_pose.x_m,
            )
        )
        heading_err_rad = wrap_angle(slot_heading - own_pose.theta_rad)
        wz_radps = (
            0.0
            if abs(heading_err_rad) <= self._config.deliver_straight_tol_rad
            else clamp(
                self._config.controller.kp_angular * heading_err_rad,
                -self._config.deliver_max_angular_radps,
                self._config.deliver_max_angular_radps,
            )
        )
        desired_cmd = VelocityCmd(
            vx_mps=self._config.deliver_push_speed_mps,
            vy_mps=0.0,
            wz_radps=wz_radps,
        )
        cmd = ramp_velocity(
            self._last_cmd,
            desired_cmd,
            dt_s=inputs.dt_s,
            config=self._config.controller,
        )
        self._last_target_pose = Pose2D(
            x_m=slot_xy[0],
            y_m=slot_xy[1],
            theta_rad=slot_heading,
        )
        self._last_path = (
            (own_pose.x_m, own_pose.y_m),
            slot_xy,
        )
        return self._make_output(
            cmd=cmd,
            now_s=inputs.now_s,
            want_zone=True,
        )

    def _step_leave(
        self,
        own_pose: Pose2D,
        world_model: WorldModel,
        inputs: CycleInputs,
    ) -> CycleOutput:
        """Backs out straight (-vx, wz=0) until left:zone, then releases Perry's lease."""
        front_extent_m = (
            abs(math.cos(own_pose.theta_rad)) * ROBOT_CHASSIS_LENGTH_M
            + abs(math.sin(own_pose.theta_rad)) * ROBOT_CHASSIS_WIDTH_M
        ) / 2.0
        is_physically_clear = (
            not world_model.is_own_in_zone(inputs.now_s)
            and own_pose.x_m <= self._config.leave_clear_x_m
            and own_pose.x_m + front_extent_m <= ZONE_GREEN_LINE_X_M
        )
        if is_physically_clear:
            delivered_color = self._config.mission.target_color if self._delivered_ok else None
            peer_pose = world_model.peer_pose(inputs.now_s)
            peer_near = (
                peer_pose is not None
                and math.hypot(peer_pose.x_m - own_pose.x_m, peer_pose.y_m - own_pose.y_m)
                <= PEER_COLLISION_ALERT_M
            )
            if self._is_peer_zone_active(inputs) and peer_near:
                park_pose = self._courtesy_park_pose(own_pose, world_model, inputs)
                if not is_at_pose(own_pose, park_pose, self._config.controller):
                    release_now = self._zone_ownership_observed
                    if release_now:
                        self._delivered_ok = False
                    cmd = self._drive_transit(
                        own_pose,
                        park_pose,
                        world_model=world_model,
                        inputs=inputs,
                    )
                    return self._make_output(
                        cmd=cmd,
                        now_s=inputs.now_s,
                        release_zone=release_now,
                        delivered_color=delivered_color if release_now else None,
                    )

            self._target_cube_id = None
            self._last_cube_xy = None
            self._push_plan = None
            self._deliver_phase = DeliverPhase.STRAIGHT_PUSH
            self._deliver_backoff_start = None
            self._scoop_lost_since_s = None
            self._delivered_ok = False
            self._controller.reset()
            self._state = PlannerState.IDLE
            return self._make_output(
                cmd=ZERO_VELOCITY_CMD,
                now_s=inputs.now_s,
                release_zone=True,
                delivered_color=delivered_color,
            )

        reverse_cmd = VelocityCmd(
            vx_mps=-self._config.leave_speed_mps,
            vy_mps=0.0,
            wz_radps=0.0,
        )
        self._last_target_pose = Pose2D(
            x_m=self._config.leave_clear_x_m,
            y_m=own_pose.y_m,
            theta_rad=own_pose.theta_rad,
        )
        self._last_path = (
            (own_pose.x_m, own_pose.y_m),
            (self._config.leave_clear_x_m, own_pose.y_m),
        )
        return self._make_output(
            cmd=reverse_cmd,
            now_s=inputs.now_s,
            want_zone=True,
        )

    def _step_recover(
        self,
        own_pose: Pose2D,
        world_model: WorldModel,
        inputs: CycleInputs,
    ) -> CycleOutput:
        """Backs up ~12 cm straight to re-acquire a slipped cube (max 2 retries)."""
        if self._reapproach_next_plan is not None:
            return self._step_reapproach(own_pose, world_model, inputs)

        if self._recover_start_pose is None:
            self._recover_start_pose = own_pose

        backed_m = math.hypot(
            own_pose.x_m - self._recover_start_pose.x_m,
            own_pose.y_m - self._recover_start_pose.y_m,
        )
        if backed_m >= self._config.recover_backup_m:
            self._recover_start_pose = None
            self._controller.reset()
            if self._recover_retries > self._config.max_recover_retries:
                if self._target_cube_id is not None:
                    self._excluded_ids.add(self._target_cube_id)
                    excluded_cube = world_model.cube_by_id(self._target_cube_id, inputs.now_s)
                    if excluded_cube is not None:
                        self._excluded_cube_positions[self._target_cube_id] = (
                            excluded_cube.x_m,
                            excluded_cube.y_m,
                        )
                    elif self._last_cube_xy is not None:
                        self._excluded_cube_positions[self._target_cube_id] = self._last_cube_xy
                return self._reset_to_idle(inputs.now_s)

            self._state = PlannerState.GO_TO_APPROACH
            return self._make_output(
                cmd=ZERO_VELOCITY_CMD,
                now_s=inputs.now_s,
            )

        reverse_cmd = self._safe_reverse_cmd(
            own_pose,
            VelocityCmd(
                vx_mps=-self._config.leave_speed_mps,
                vy_mps=0.0,
                wz_radps=0.0,
            ),
        )
        # Publish only the current recovery leg; retain the accepted mission route separately.
        self._record_override_path(own_pose, reverse_cmd, inputs.dt_s)
        return self._make_output(
            cmd=reverse_cmd,
            now_s=inputs.now_s,
        )

    def _handle_scoop_loss(
        self,
        own_pose: Pose2D,
        now_s: float,
        *,
        want_zone: bool,
    ) -> CycleOutput:
        """Debounces scoop-loss detection before transitioning to RECOVER."""
        if self._scoop_lost_since_s is None:
            self._scoop_lost_since_s = now_s

        elapsed_s = now_s - self._scoop_lost_since_s
        if elapsed_s >= self._config.scoop_lost_timeout_s:
            return self._enter_recover(
                own_pose,
                now_s,
            )

        return self._make_output(
            cmd=ZERO_VELOCITY_CMD,
            now_s=now_s,
            want_zone=want_zone,
        )

    def _enter_recover(
        self,
        own_pose: Pose2D,
        now_s: float,
    ) -> CycleOutput:
        """Starts a recovery backup after a cube slips off the scoop."""
        release_held_zone = self._zone_ownership_observed
        self._controller.reset()
        self._deliver_phase = DeliverPhase.STRAIGHT_PUSH
        self._deliver_backoff_start = None
        self._scoop_lost_since_s = None
        self._recover_start_pose = own_pose
        self._recover_retries += 1
        self._state = PlannerState.RECOVER
        return self._make_output(
            cmd=ZERO_VELOCITY_CMD,
            now_s=now_s,
            release_zone=release_held_zone,
        )

    def _reset_to_idle(self, now_s: float) -> CycleOutput:
        """Clears ordinary mission intent without clearing any safety execution latch."""
        release_held_zone = self._zone_ownership_observed
        self._invalidate_query_authority()
        self._target_cube_id = None
        self._last_cube_xy = None
        self._push_plan = None
        self._stage_idx = 0
        self._stage_replan_attempts = 0
        self._stage_block_reason = None
        self._stage_failed_scene = None
        self._deliver_phase = DeliverPhase.STRAIGHT_PUSH
        self._deliver_backoff_start = None
        self._scoop_lost_since_s = None
        self._recover_start_pose = None
        self._controller.reset()
        self._state = PlannerState.IDLE
        return self._make_output(
            cmd=ZERO_VELOCITY_CMD,
            now_s=now_s,
            release_zone=release_held_zone,
        )

    def _current_cube(
        self,
        world_model: WorldModel,
        now_s: float,
    ) -> CubeObservation | None:
        """Looks up the pursued cube ID, falling back to nearest same-color re-ID."""
        if self._target_cube_id is None:
            return None

        cube = world_model.cube_by_id(
            self._target_cube_id,
            now_s,
        )
        if cube is not None:
            matching_ids = tuple(
                item
                for item in world_model.all_cubes(now_s)
                if item.cube_id == self._target_cube_id
            )
            if len(matching_ids) != 1 or cube.color != self._config.mission.target_color:
                return None
            self._last_cube_xy = (
                cube.x_m,
                cube.y_m,
            )
            return cube

        reidentified = self._find_reidentified_cube(
            world_model,
            now_s,
        )
        if reidentified is not None:
            self._target_cube_id = reidentified.cube_id
            self._last_cube_xy = (
                reidentified.x_m,
                reidentified.y_m,
            )
        return reidentified

    def _find_reidentified_cube(
        self,
        world_model: WorldModel,
        now_s: float,
    ) -> CubeObservation | None:
        """Finds the nearest same-color cube within cube_reid_radius_m of last position."""
        if self._last_cube_xy is None:
            return None

        last_x, last_y = self._last_cube_xy
        candidates = world_model.cubes_by_color(
            self._config.mission.target_color,
            now_s,
        )
        best_cube: CubeObservation | None = None
        best_dist = self._config.cube_reid_radius_m
        for candidate in candidates:
            dist_m = math.hypot(
                candidate.x_m - last_x,
                candidate.y_m - last_y,
            )
            if dist_m <= best_dist:
                best_dist = dist_m
                best_cube = candidate

        return best_cube

    def _active_stage_goal(
        self,
        cube: CubeObservation,
        world_model: WorldModel,
        now_s: float,
    ) -> Point2D | None:
        """Returns the active push waypoint, recomputing PushPlan if needed."""
        if self._push_plan is None:
            red_positions = tuple(
                (red.x_m, red.y_m)
                for red in world_model.all_cubes(now_s)
                if red.cube_id != cube.cube_id or red.color == CubeColor.RED
            )
            self._push_plan = self._plan_push_query(
                (cube.x_m, cube.y_m),
                self._config.mission.pre_zone_goal_xy,
                red_positions,
                world_model=world_model,
                now_s=now_s,
            )
            self._stage_idx = 0

        if self._push_plan.mode == PushMode.UNREACHABLE or not self._push_plan.waypoints:
            return None

        clamped_idx = min(
            self._stage_idx,
            len(self._push_plan.waypoints) - 1,
        )
        return self._push_plan.waypoints[clamped_idx]

    def _active_approach_pose(
        self,
        cube: CubeObservation,
        stage_goal: Point2D,
    ) -> Pose2D:
        """Returns the approach pose for the active push stage."""
        is_border_first = (
            self._push_plan is not None
            and self._push_plan.mode == PushMode.BORDER_SWEEP
            and self._stage_idx == 0
            and self._push_plan.approach_pose is not None
        )
        if is_border_first and self._push_plan is not None and self._push_plan.approach_pose:
            return self._push_plan.approach_pose

        return compute_approach_pose(
            (cube.x_m, cube.y_m),
            stage_goal,
            offset_m=self._config.navigation.approach_offset_m,
        )

    def _push_alignment_config(self, cube: CubeObservation, goal: Point2D) -> ControllerConfig:
        """Bounds ideal push-line drift to half a cube width without changing gains."""
        distance = math.hypot(goal[0] - cube.x_m, goal[1] - cube.y_m)
        tolerance = math.atan2(CUBE_SIZE_M / 2.0, max(distance, CUBE_SIZE_M))
        return replace(
            self._config.controller,
            pos_deadband_m=min(self._config.controller.pos_deadband_m, CUBE_SIZE_M / 2.0),
            angle_deadband_rad=min(self._config.controller.angle_deadband_rad, tolerance),
        )

    def _retain_oriented_ingress(
        self,
        pose: Pose2D,
        goal: Pose2D,
        *,
        target: CubeObservation,
        obstacles: tuple[tuple[float, float, float], ...],
    ) -> bool:
        """Keeps a validated exact-body maneuver instead of retreating at its soft circle."""
        if not isinstance(self._accepted_route_query, OrientedIngressQuery):
            return False
        query = OrientedIngressQuery(
            pose, goal, target, obstacles, self._config.navigation.border_margin_m
        )
        return bool(self._reuse_transit_route(query))

    def _prepare_target_ingress(
        self,
        own_pose: Pose2D,
        goal_pose: Pose2D,
        *,
        target: CubeObservation,
        precision: ControllerConfig,
        stand_off_blockers: tuple[tuple[float, float, float], ...],
        obstacles: list[tuple[float, float, float]],
    ) -> tuple[Pose2D, CubeObservation | None]:
        """Separates target avoidance, circular stand-off, and fixed-yaw ingress."""
        if self._retain_oriented_ingress(
            own_pose, goal_pose, target=target, obstacles=stand_off_blockers
        ):
            return goal_pose, target
        oriented_target = None
        dx, dy = target.x_m - own_pose.x_m, target.y_m - own_pose.y_m
        cosine, sine = math.cos(goal_pose.theta_rad), math.sin(goal_pose.theta_rad)
        ahead = cosine * dx + sine * dy
        lateral = -sine * dx + cosine * dy
        is_final_ingress = (
            ahead > 0.0
            and abs(lateral) <= precision.pos_deadband_m
            and abs(wrap_angle(goal_pose.theta_rad - own_pose.theta_rad))
            <= precision.angle_deadband_rad
        )
        if not is_final_ingress:
            radius = self._config.navigation.red_transit_radius_m
            separation = math.hypot(dx, dy)
            stand_off = radius + self._config.navigation.detour_margin_m
            if 0.0 < separation < radius:
                # Recover only away from an already-near target; the
                # universal body/cargo guard still validates this prefix.
                retreat_pose = Pose2D(
                    target.x_m - dx * stand_off / separation,
                    target.y_m - dy * stand_off / separation,
                    own_pose.theta_rad,
                )
                retreat_is_clear = is_inside_virtual_margin(
                    (retreat_pose.x_m, retreat_pose.y_m),
                    margin_m=self._config.navigation.border_margin_m,
                ) and all(
                    distance_point_to_segment(
                        (x, y), (own_pose.x_m, own_pose.y_m), (retreat_pose.x_m, retreat_pose.y_m)
                    )
                    >= radius
                    for x, y, radius in stand_off_blockers
                )
                if retreat_is_clear:
                    goal_pose = retreat_pose
                else:
                    # A soft target-envelope exit may be blocked while an
                    # oriented side ingress is geometrically clear.
                    oriented_target = target
            else:
                stand_off_pose = Pose2D(
                    target.x_m - stand_off * cosine,
                    target.y_m - stand_off * sine,
                    goal_pose.theta_rad,
                )
                if is_inside_virtual_margin(
                    (stand_off_pose.x_m, stand_off_pose.y_m),
                    margin_m=self._config.navigation.border_margin_m,
                ) and all(
                    math.hypot(stand_off_pose.x_m - x, stand_off_pose.y_m - y) >= radius
                    for x, y, radius in stand_off_blockers
                ):
                    obstacles.append((target.x_m, target.y_m, radius))
                    goal_pose = stand_off_pose
                else:
                    oriented_target = target
        return goal_pose, oriented_target

    def _prepare_peer_transit(
        self,
        own_pose: Pose2D,
        goal_pose: Pose2D,
        *,
        peer_pose: Pose2D,
        inputs: CycleInputs,
        obstacles: list[tuple[float, float, float]],
    ) -> Pose2D:
        """Refines soft peer reservations while preserving validated separating goals."""
        peer_clearance_m = (
            HOLD_PEER_CLEARANCE_M
            if advertises_empty_hold(
                peer_pose,
                inputs.peer_plan,
                inputs.now_s,
                own_name=self._config.mission.robot_name,
            )
            else PEER_COLLISION_ALERT_M
        )
        dx = own_pose.x_m - peer_pose.x_m
        dy = own_pose.y_m - peer_pose.y_m
        separation = math.hypot(dx, dy)
        if 0.0 < separation < peer_clearance_m:
            goal_dx, goal_dy = goal_pose.x_m - own_pose.x_m, goal_pose.y_m - own_pose.y_m
            direct_separating = (
                dx * goal_dx + dy * goal_dy > 0.0
                and is_inside_virtual_margin(
                    (goal_pose.x_m, goal_pose.y_m), margin_m=self._config.navigation.border_margin_m
                )
                and all(
                    distance_point_to_segment(
                        (x, y), (own_pose.x_m, own_pose.y_m), (goal_pose.x_m, goal_pose.y_m)
                    )
                    >= radius
                    for x, y, radius in obstacles
                )
            )
            if not direct_separating:
                # Exit an already-active alert before routing around the peer;
                # a detour inside the alert envelope would be interrupted forever.
                clearance = peer_clearance_m + self._config.navigation.detour_margin_m
                goal_pose = Pose2D(
                    peer_pose.x_m + dx * clearance / separation,
                    peer_pose.y_m + dy * clearance / separation,
                    own_pose.theta_rad,
                )
        else:
            obstacles.append((peer_pose.x_m, peer_pose.y_m, peer_clearance_m))
        return goal_pose

    def _drive_transit(
        self,
        own_pose: Pose2D,
        goal_pose: Pose2D,
        *,
        world_model: WorldModel,
        inputs: CycleInputs,
        alignment_config: ControllerConfig | None = None,
    ) -> VelocityCmd:
        """Plans red- and peer-free transit waypoints and steps the holonomic controller."""
        oriented_target: CubeObservation | None = None
        target: CubeObservation | None = None
        obstacles = [
            (
                red.x_m,
                red.y_m,
                self._config.navigation.red_transit_radius_m,
            )
            for red in world_model.all_cubes(inputs.now_s)
            if (
                self._state == PlannerState.WAIT
                or red.cube_id != self._target_cube_id
                or red.color == CubeColor.RED
            )
        ]
        peer_pose = world_model.peer_pose(inputs.now_s)
        stand_off_blockers = list(obstacles)
        if peer_pose is not None:
            peer_radius = (
                HOLD_PEER_CLEARANCE_M
                if advertises_empty_hold(
                    peer_pose,
                    inputs.peer_plan,
                    inputs.now_s,
                    own_name=self._config.mission.robot_name,
                )
                else PEER_COLLISION_ALERT_M
            )
            stand_off_blockers.append((peer_pose.x_m, peer_pose.y_m, peer_radius))
        if self._state == PlannerState.GO_TO_APPROACH and self._target_cube_id is not None:
            target = world_model.cube_by_id(self._target_cube_id, inputs.now_s)
            if target is not None:
                goal_pose, oriented_target = self._prepare_target_ingress(
                    own_pose,
                    goal_pose,
                    target=target,
                    precision=alignment_config or self._config.controller,
                    stand_off_blockers=tuple(stand_off_blockers),
                    obstacles=obstacles,
                )
        peer_pose = world_model.peer_pose(inputs.now_s)
        if peer_pose is not None:
            goal_pose = self._prepare_peer_transit(
                own_pose,
                goal_pose,
                peer_pose=peer_pose,
                inputs=inputs,
                obstacles=obstacles,
            )
        self._last_target_pose = goal_pose
        waypoints = ()
        if oriented_target is None:
            waypoints = self._plan_route_query(
                TransitQuery(
                    (own_pose.x_m, own_pose.y_m),
                    (goal_pose.x_m, goal_pose.y_m),
                    tuple(obstacles),
                    self._config.navigation,
                ),
                world_model=world_model,
                now_s=inputs.now_s,
            )
            if (
                not waypoints
                and target is not None
                and (
                    target_circle := (
                        target.x_m,
                        target.y_m,
                        self._config.navigation.red_transit_radius_m,
                    )
                )
                in obstacles
            ):
                # Replace only target inflation with exact oriented body checks;
                # every other obstacle retains its original circular clearance.
                obstacles.remove(target_circle)
                oriented_target = target
        if oriented_target is not None:
            waypoints, alignment_cmd = self._prepare_oriented_ingress(
                own_pose,
                goal_pose,
                oriented_target=oriented_target,
                obstacles=tuple(obstacles),
                world_model=world_model,
                inputs=inputs,
                alignment_config=alignment_config,
            )
            if alignment_cmd is not None:
                return alignment_cmd
        if not waypoints:
            self._controller.reset()
            self._last_target_pose = goal_pose
            self._last_path = ((own_pose.x_m, own_pose.y_m),)
            return ZERO_VELOCITY_CMD

        return self._follow_transit_route(
            own_pose,
            goal_pose,
            waypoints=waypoints,
            inputs=inputs,
            alignment_config=alignment_config,
        )

    def _prepare_oriented_ingress(
        self,
        own_pose: Pose2D,
        goal_pose: Pose2D,
        *,
        oriented_target: CubeObservation,
        obstacles: tuple[tuple[float, float, float], ...],
        world_model: WorldModel,
        inputs: CycleInputs,
        alignment_config: ControllerConfig | None,
    ) -> tuple[tuple[Point2D, ...], VelocityCmd | None]:
        """Returns validated fixed-yaw waypoints or a guarded alignment request."""
        precision = alignment_config or self._config.controller
        if abs(wrap_angle(goal_pose.theta_rad - own_pose.theta_rad)) > precision.angle_deadband_rad:
            rotation_pose = Pose2D(own_pose.x_m, own_pose.y_m, goal_pose.theta_rad)
            self._last_target_pose = rotation_pose
            self._last_path = ((own_pose.x_m, own_pose.y_m),)
            desired = compute_go_to_pose(own_pose, rotation_pose, precision)
            return (), ramp_velocity(self._last_cmd, desired, inputs.dt_s, config=precision)
        waypoints = self._plan_route_query(
            OrientedIngressQuery(
                own_pose,
                goal_pose,
                oriented_target,
                tuple(obstacles),
                self._config.navigation.border_margin_m,
            ),
            world_model=world_model,
            now_s=inputs.now_s,
        )
        if not waypoints:
            aligned_pose = Pose2D(own_pose.x_m, own_pose.y_m, goal_pose.theta_rad)
            aligned_route = self._plan_route_query(
                OrientedIngressQuery(
                    aligned_pose,
                    goal_pose,
                    oriented_target,
                    tuple(obstacles),
                    self._config.navigation.border_margin_m,
                ),
                world_model=world_model,
                now_s=inputs.now_s,
            )
            if aligned_route:
                # A yaw inside the controller deadband can still make a narrow
                # stance infeasible. Continue only the needed in-place alignment;
                # the universal swept guards validate the actual rotation.
                geometric_alignment = replace(precision, angle_deadband_rad=0.0)
                self._last_target_pose = aligned_pose
                self._last_path = ((own_pose.x_m, own_pose.y_m),)
                desired = compute_go_to_pose(own_pose, aligned_pose, geometric_alignment)
                return (), ramp_velocity(
                    self._last_cmd, desired, inputs.dt_s, config=geometric_alignment
                )
        return waypoints, None

    def _follow_transit_route(
        self,
        own_pose: Pose2D,
        goal_pose: Pose2D,
        *,
        waypoints: tuple[Point2D, ...],
        inputs: CycleInputs,
        alignment_config: ControllerConfig | None,
    ) -> VelocityCmd:
        """Follows a validated route with fixed-yaw bends and optional precise arrival."""
        next_xy = waypoints[0]
        is_last = len(waypoints) == 1
        # Mecanum transit can strafe; intermediate bends do not require car-like yaw.
        target_theta = goal_pose.theta_rad if is_last else own_pose.theta_rad
        target_pose = Pose2D(
            x_m=next_xy[0],
            y_m=next_xy[1],
            theta_rad=target_theta,
        )
        self._last_target_pose = goal_pose
        self._last_path = (
            (own_pose.x_m, own_pose.y_m),
            *waypoints,
        )
        if not is_last:
            # A grid bend can be closer than the normal arrival deadband. It is
            # not a parking tolerance: stopping early can leave the next edge blocked.
            bend_config = replace(self._config.controller, pos_deadband_m=0.0)
            desired = compute_go_to_pose(own_pose, target_pose, bend_config)
            command = ramp_velocity(self._last_cmd, desired, inputs.dt_s, config=bend_config)
            distance = math.hypot(target_pose.x_m - own_pose.x_m, target_pose.y_m - own_pose.y_m)
            travel = math.hypot(command.vx_mps, command.vy_mps) * inputs.dt_s
            scale = min(1.0, distance / travel) if travel > 0.0 else 0.0
            return VelocityCmd(command.vx_mps * scale, command.vy_mps * scale, command.wz_radps)
        if is_last and alignment_config is not None:
            if (
                abs(wrap_angle(target_pose.theta_rad - own_pose.theta_rad))
                > alignment_config.angle_deadband_rad
            ):
                target_pose = Pose2D(own_pose.x_m, own_pose.y_m, target_pose.theta_rad)
            desired = compute_go_to_pose(own_pose, target_pose, alignment_config)
            return ramp_velocity(self._last_cmd, desired, inputs.dt_s, config=alignment_config)
        return self._controller.step(
            own_pose,
            target_pose,
            inputs.dt_s,
        )

    def _make_output(
        self,
        *,
        cmd: VelocityCmd,
        now_s: float,
        allow_line_escape: bool = False,
        want_zone: bool = False,
        release_zone: bool = False,
        delivered_color: CubeColor | None = None,
    ) -> CycleOutput:
        """Packages the CycleOutput and current PlanSnapshot."""
        self._sync_planning_phase()
        if release_zone:
            self._zone_ownership_observed = False
        self._last_cmd = cmd
        plan = PlanSnapshot(
            name=self._config.mission.robot_name,
            state=self._state,
            target_cube_id=self._target_cube_id or 0,
            target_pose=self._last_target_pose,
            path=self._last_path,
            received_at_s=now_s,
        )
        return CycleOutput(
            state=self._state,
            cmd=cmd,
            allow_line_escape=allow_line_escape,
            want_zone=want_zone,
            release_zone=release_zone,
            delivered_color=delivered_color,
            plan=plan,
        )
