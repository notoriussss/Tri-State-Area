"""Clean, bounded autonomous state machine for Phineas and Ferb (fleet_v4).

Nominal flow:
    IDLE -> GO_TO_APPROACH -> PUSH -> REQUEST_ZONE -> DELIVER -> LEAVE -> IDLE
Interrupts (in priority order):
    STOPPED (no camera) > LINE_ESCAPE (3-step border reflex) > WAIT (traffic) > RECOVER
"""

import logging
import math
from dataclasses import dataclass, field, replace

from fleet_v4_core.arena_map import (
    distance_point_to_segment,
    doorway_y_bounds_at_x,
    is_cube_in_delivery_zone,
    is_point_in_safe_arena,
    is_straight_entry_clear,
    select_omni_approach_pose,
    strategy_for_approach_angle,
    turn_clearance_m,
)
from fleet_v4_core.border_drag import (
    BorderDragPlan,
    compute_border_drag_cmd,
    plan_border_drag,
)
from fleet_v4_core.carry_controller import (
    CarryConfig,
    CarryDecision,
    compute_carry_cmd,
)
from fleet_v4_core.constants import (
    APPROACH_BLOCKED_DEBOUNCE_S,
    APPROACH_CLOSE_CAPTURE_DIST_M,
    APPROACH_COMMIT_RADIUS_M,
    APPROACH_CONTACT_STANDOFF_M,
    APPROACH_FRONT_CAM_COMMIT_DIST_M,
    APPROACH_LOCK_RADIUS_M,
    APPROACH_OCCLUSION_GRACE_S,
    APPROACH_PROGRESS_MIN_M,
    APPROACH_PROGRESS_MIN_RAD,
    ARENA_CENTER_X_M,
    ARENA_CENTER_Y_M,
    BORDER_DRAG_ARRIVAL_M,
    BORDER_DRAG_MAX_S,
    CAMERA_PIPELINE_LATENCY_S,
    CUBE_PIVOT_MAX_S,
    DEFAULT_APPROACH_STALL_TIMEOUT_S,
    DEFAULT_CUBE_REID_RADIUS_M,
    DEFAULT_CUBE_STRAFE_HOLD_VX_MPS,
    DEFAULT_CUBE_STRAFE_SPEED_MPS,
    DEFAULT_DELIVER_ALIGN_TOL_RAD,
    DEFAULT_DELIVER_MAX_ROBOT_X_M,
    DEFAULT_DELIVER_OCCLUSION_TIMEOUT_S,
    DEFAULT_DELIVER_SLOT_X_M,
    DEFAULT_DELIVER_SLOT_Y_M,
    DEFAULT_DELIVER_TURN_RADPS,
    DEFAULT_EXCLUSION_TTL_S,
    DEFAULT_LEAVE_CLEAR_X_M,
    DEFAULT_LEAVE_MAX_S,
    DEFAULT_LEAVE_SETTLE_S,
    DEFAULT_LEAVE_SPEED_MPS,
    DEFAULT_LINE_BACKUP_MAX_S,
    DEFAULT_LINE_BACKUP_S,
    DEFAULT_LINE_ESCAPE_SPEED_MPS,
    DEFAULT_LINE_STOP_S,
    DEFAULT_LINE_TURN_S,
    DEFAULT_MAX_RECOVER_RETRIES,
    DEFAULT_PRE_ZONE_ARRIVAL_M,
    DEFAULT_RECOVER_BACKUP_M,
    DEFAULT_RECOVER_REID_RADIUS_M,
    DEFAULT_RECOVER_SPEED_MPS,
    DEFAULT_RECOVER_TIMEOUT_S,
    DEFAULT_SCOOP_OCCLUSION_GRACE_S,
    DEFAULT_STAR_TURN_RADPS,
    DELIVER_ABORT_HEADING_ERR_RAD,
    DELIVER_BACKSTOP_CLEARANCE_M,
    DELIVER_BLIND_POSE_MAX_S,
    DELIVER_COMMIT_HEADING_TOL_RAD,
    DELIVER_COMMIT_MAX_S,
    DELIVER_COMMIT_MIN_X_M,
    DELIVER_COMMIT_STALL_MIN_DX_M,
    DELIVER_COMMIT_STALL_S,
    DELIVER_CORNER_STRAFE_HOLD_VX_MPS,
    DELIVER_DOORWAY_ALIGN_TOL_RAD,
    DELIVER_DOORWAY_HARD_ALIGN_RAD,
    DELIVER_DOORWAY_HARD_STOP_SPAN_M,
    DELIVER_DOORWAY_PREALIGN_SPAN_M,
    DELIVER_DOORWAY_VY_GAIN_PER_S,
    DELIVER_DOORWAY_Y_DEADBAND_M,
    DELIVER_DOORWAY_YAW_DEADBAND_RAD,
    DELIVER_DOORWAY_YAW_KP_PER_S,
    DELIVER_ENTRY_Y_INSET_M,
    DELIVER_NO_TURN_X_M,
    DELIVER_PUSH_OVERTRAVEL_M,
    PUSH_OCCLUDED_ALIGNED_REACH_PAD_M,
    DELIVER_ZONE_COMMIT_DEPTH_M,
    EXCLUSION_BACKOFF_S,
    EXCLUSION_MOVED_M,
    FOOTPRINT_LOOKAHEAD_S,
    FRONT_CAM_ENGAGE_DIST_M,
    FRONT_CAM_ENGAGE_MAX_S,
    FRONT_CAM_OCCLUDED_PUSH_MAX_S,
    HAL_LINE_ESCAPE_LOOKAHEAD_S,
    HAL_LINE_MAX_TURN_SINCE_LINEAR_RAD,
    LINE_INWARD_BLEND_WEIGHT,
    LINE_INWARD_BORDER_RANGE_M,
    LINE_INWARD_MIN_GAP_M,
    MAX_LINE_ESCAPES_PER_TARGET,
    PARK_HEADING_TOLERANCE_RAD,
    PARK_POS_HYSTERESIS_M,
    PARK_POS_TOLERANCE_M,
    PARK_REPLAN_PERIOD_S,
    PLAN_REFRESH_PERIOD_S,
    PLAN_REPLAN_CUBE_SHIFT_M,
    PLAN_REPLAN_PATH_DEV_M,
    POINT_EPSILON_M,
    POSE_LOSS_GRACE_S,
    POSE_LOSS_WINDOW_S,
    POSE_REACQUIRE_CONFIRM_S,
    POSE_RECOVERY_ARRIVAL_M,
    POSE_RECOVERY_BLIND_MAX_S,
    POSE_RECOVERY_MAX_ATTEMPTS,
    PRE_ZONE_X_M,
    SCOOP_CONTACT_MAX_AHEAD_M,
    SCOOP_CONTACT_MAX_LATERAL_M,
    SEAT_CAPTURE_MAX_AHEAD_M,
    SEAT_CONTACT_LIMIT_M,
    SEAT_CONTACT_SHIFT_M,
    SEAT_CONTACT_SLACK_M,
    SEAT_ENTRY_MAX_AHEAD_M,
    SEAT_MAX_DURATION_S,
    STRAFE_ALIGN_MAX_S,
    ZONE_GREEN_LINE_X_M,
    ZONE_MAX_Y_M,
    ZONE_MIN_Y_M,
    ZONE_NO_ROTATE_MARGIN_M,
    ZONE_NOTCH_BACKSTOP_X_M,
    ZONE_VERIFY_MAX_AHEAD_M,
    BorderDragPhase,
    CarryPhase,
    CubeColor,
    DeliverPhase,
    PlannerState,
    PoseRecoveryPhase,
    PushStrategy,
)
from fleet_v4_core.footprint_guard import (
    guard_arena_footprint,
    guard_red_footprint,
    is_scoop_in_protected_zone,
    min_border_gap_m,
    predict_pose_after,
    red_retreat_cmd,
    robot_footprint_points,
)
from fleet_v4_core.front_camera import (
    FrontCubeDetection,
    compute_front_alignment_vy,
)
from fleet_v4_core.math_utils import clamp, wrap_angle
from fleet_v4_core.mission import (
    MissionConfig,
    default_mission_config,
    find_tracked_cube,
    is_cube_in_scoop,
    plan_omni_target_approach,
    resolve_push_goal_xy,
    select_mission_target,
)
from fleet_v4_core.motion import (
    MotionConfig,
    StarMotionController,
    compute_cube_guided_push,
    pure_strafe,
    pure_straight,
    pure_turn,
)
from fleet_v4_core.path_planner import plan_arena_path
from fleet_v4_core.pose_history import (
    PoseHistory,
    compute_blind_return_cmd,
)
from fleet_v4_core.red_bypass import (
    choose_bypass_shift_m,
    choose_detour_cmd,
    find_blocking_red_xy,
)
from fleet_v4_core.types import (
    ZERO_VELOCITY_CMD,
    ArenaMapConfig,
    CubeObservation,
    PlanSnapshot,
    Point2D,
    Pose2D,
    VelocityCmd,
)
from fleet_v4_core.world_model import WorldModel

LOGGER = logging.getLogger(__name__)
WAYPOINT_REACH_M: float = 0.05


@dataclass(frozen=True)
class StateMachineConfig:
    """Configuration for the clean fleet_v4 autonomous collector FSM."""

    mission: MissionConfig
    motion: MotionConfig = field(default_factory=MotionConfig)
    scoop_occlusion_grace_s: float = DEFAULT_SCOOP_OCCLUSION_GRACE_S
    pre_zone_arrival_m: float = DEFAULT_PRE_ZONE_ARRIVAL_M
    deliver_align_tol_rad: float = DEFAULT_DELIVER_ALIGN_TOL_RAD
    deliver_max_robot_x_m: float = DEFAULT_DELIVER_MAX_ROBOT_X_M
    leave_settle_s: float = DEFAULT_LEAVE_SETTLE_S
    leave_speed_mps: float = DEFAULT_LEAVE_SPEED_MPS
    leave_clear_x_m: float = DEFAULT_LEAVE_CLEAR_X_M
    leave_max_s: float = DEFAULT_LEAVE_MAX_S
    recover_backup_m: float = DEFAULT_RECOVER_BACKUP_M
    recover_speed_mps: float = DEFAULT_RECOVER_SPEED_MPS
    recover_timeout_s: float = DEFAULT_RECOVER_TIMEOUT_S
    max_recover_retries: int = DEFAULT_MAX_RECOVER_RETRIES
    exclusion_ttl_s: float = DEFAULT_EXCLUSION_TTL_S
    exclusion_backoff_s: tuple[float, ...] = EXCLUSION_BACKOFF_S
    line_stop_s: float = DEFAULT_LINE_STOP_S
    line_backup_s: float = DEFAULT_LINE_BACKUP_S
    line_backup_max_s: float = DEFAULT_LINE_BACKUP_MAX_S
    line_turn_s: float = DEFAULT_LINE_TURN_S
    line_escape_speed_mps: float = DEFAULT_LINE_ESCAPE_SPEED_MPS
    cube_strafe_speed_mps: float = DEFAULT_CUBE_STRAFE_SPEED_MPS
    cube_strafe_hold_vx_mps: float = DEFAULT_CUBE_STRAFE_HOLD_VX_MPS
    default_delivery_slot: Point2D = (DEFAULT_DELIVER_SLOT_X_M, DEFAULT_DELIVER_SLOT_Y_M)


def default_state_machine_config(robot_name: str) -> StateMachineConfig:
    """Builds the default StateMachineConfig for Phineas or Ferb."""
    return StateMachineConfig(mission=default_mission_config(robot_name))


@dataclass(frozen=True)
class CubeExclusion:
    """Temporary ban of one cube, lifted on timeout or as soon as the cube moves."""

    until_s: float
    cube_xy: Point2D | None


@dataclass(frozen=True)
class CycleInputs:
    """External inputs consumed by one 20 Hz state machine tick."""

    now_s: float
    dt_s: float
    line_detected: bool
    peer_plan: PlanSnapshot | None = None
    zone_granted: bool = False
    zone_ready: bool = True
    delivery_slot_xy: Point2D | None = None
    traffic_must_wait: bool = False
    traffic_evasion_cmd: VelocityCmd | None = None
    last_applied_cmd: VelocityCmd | None = None
    """Last moving command the HAL actually applied, after guard and traffic filters."""
    front_cube: FrontCubeDetection | None = None


@dataclass(frozen=True)
class CycleOutput:
    """Command, plan snapshot, and Perry zone intents produced by one FSM tick."""

    state: PlannerState
    cmd: VelocityCmd
    plan: PlanSnapshot
    want_zone: bool = False
    release_zone: bool = False
    delivered_color: CubeColor | None = None
    allow_line_escape: bool = False


class CollectorStateMachine:
    """Deterministic single-robot pick, push, deliver, and recovery FSM."""

    def __init__(self, config: StateMachineConfig) -> None:
        """Initializes in IDLE with no active target or escape timers."""
        self._cfg = config
        self._motion = StarMotionController(config.motion)
        self.state: PlannerState = PlannerState.IDLE
        self.target_cube_id: int = 0
        self.delivered_count: int = 0
        self._last_cube_xy: Point2D | None = None
        self._push_line_start: Point2D | None = None
        self._push_started_s: float | None = None
        self._approach_pose: Pose2D | None = None
        self._path: tuple[Point2D, ...] = ()
        self._approach_plan_cube_xy: Point2D | None = None
        self._approach_plan_at_s: float = -math.inf
        self._is_standoff_approach: bool = False
        self._push_strategy: PushStrategy = PushStrategy.DIRECT_PUSH
        self._push_goal_xy: Point2D = self._cfg.mission.pre_zone_xy
        self._strafe_lane_y_m: float = 0.0
        self._strafe_started_s: float | None = None
        self._pivot_started_s: float | None = None
        self._seat_started_s: float | None = None
        self._contact_ahead_m: float = SCOOP_CONTACT_MAX_AHEAD_M
        self._carry_phase: CarryPhase = CarryPhase.PUSH
        self._park_settled: bool = False
        self._pose_history: PoseHistory = PoseHistory()
        self._pose_loss_since_s: float | None = None
        self._pose_reacquire_since_s: float | None = None
        self._pose_recovery_started_s: float | None = None
        self._pose_recovery_anchor_xy: Point2D | None = None
        self._pose_recovery_blind_cmd: VelocityCmd = ZERO_VELOCITY_CMD
        self._pose_loss_events_s: list[float] = []
        self._pose_recovery_phase: PoseRecoveryPhase = PoseRecoveryPhase.NONE
        self._delivery_slot: Point2D = config.default_delivery_slot
        self._cube_occluded_since_s: float | None = None
        self._front_occluded_since_s: float | None = None
        self._deliver_cube_confirmed: bool = False
        self._deliver_saw_cube_in_scoop: bool = False
        self._deliver_phase: DeliverPhase = DeliverPhase.ALIGN_AND_APPROACH
        self._deliver_commit_started_s: float | None = None
        self._deliver_commit_best_x_m: float | None = None
        self._deliver_commit_progress_s: float | None = None
        self._deliver_blind_push_until_s: float | None = None
        self._approach_started_s: float | None = None
        self._approach_best_dist_m: float | None = None
        self._approach_ref_theta_rad: float | None = None
        self._approach_no_progress_s: float = 0.0
        self._last_approach_tick_s: float | None = None
        self._approach_blocked_since_s: float | None = None
        self._recover_start_xy: Point2D | None = None
        self._recover_started_s: float | None = None
        self._recover_retries: dict[int, int] = {}
        self._line_escape_counts: dict[int, int] = {}
        self._just_recovered: bool = False
        self._exclusions: dict[int, CubeExclusion] = {}
        self._border_drag: BorderDragPlan | None = None
        self._border_drag_phase: BorderDragPhase = BorderDragPhase.TRANSIT
        self._border_drag_started_s: float = 0.0
        self._border_drag_tried_xy: dict[int, Point2D] = {}
        self._exclusion_counts: dict[int, int] = {}
        self._seen_cubes_xy: dict[int, Point2D] = {}
        self._last_target_release_reason: str = ""
        self._leave_started_s: float | None = None
        self._line_started_s: float | None = None
        self._line_backup_started_s: float | None = None
        self._line_white_since_s: float | None = None
        self._line_turn_started_s: float | None = None
        self._line_escape_cmd: VelocityCmd = ZERO_VELOCITY_CMD
        self._line_turn_dir: float = 1.0
        self._last_drive_cmd: VelocityCmd = ZERO_VELOCITY_CMD
        self._turn_since_linear_rad: float = 0.0
        self._last_dt_s: float = 0.0
        self._line_escape_fault: bool = False

    @property
    def last_target_release_reason(self) -> str:
        """Returns the reason why the most recent target cube was released."""
        return self._last_target_release_reason

    def excluded_cubes_s(self, now_s: float) -> dict[int, float]:
        """Returns the remaining exclusion time of each excluded cube, in seconds."""
        # Snapshot first: the web thread reads this while the control loop edits the dict.
        exclusions = tuple(self._exclusions.items())
        return {cube_id: max(0.0, exclusion.until_s - now_s) for cube_id, exclusion in exclusions}

    @property
    def deliver_phase(self) -> DeliverPhase:
        """Returns the current internal sub-phase within DELIVER."""
        return self._deliver_phase

    @property
    def pose_recovery_phase(self) -> PoseRecoveryPhase:
        """Returns the current overhead pose-loss recovery sub-state."""
        return self._pose_recovery_phase

    @property
    def pose_recovery_attempts(self) -> int:
        """Returns the number of pose-loss recoveries inside the sliding window."""
        return len(self._pose_loss_events_s)

    @property
    def pose_recovery_anchor_xy(self) -> Point2D | None:
        """Returns the active interior safe anchor point during pose recovery."""
        return self._pose_recovery_anchor_xy

    def record_pose(self, pose: Pose2D, now_s: float) -> None:
        """Records a valid overhead pose into history (even while in MANUAL)."""
        self._pose_history.record(pose, now_s)

    def reset(self) -> None:
        """Resets active target and transient state back to IDLE."""
        self.state = PlannerState.IDLE
        self.target_cube_id = 0
        self._last_cube_xy = None
        self._push_line_start = None
        self._push_started_s = None
        self._approach_pose = None
        self._path = ()
        self._approach_plan_cube_xy = None
        self._approach_plan_at_s = -math.inf
        self._is_standoff_approach = False
        self._push_strategy = PushStrategy.DIRECT_PUSH
        self._push_goal_xy = self._cfg.mission.pre_zone_xy
        self._strafe_lane_y_m = 0.0
        self._border_drag = None
        self._strafe_started_s = None
        self._pivot_started_s = None
        self._seat_started_s = None
        self._carry_phase = CarryPhase.PUSH
        self._park_settled = False
        # Keep _pose_history across mission/line-escape resets so recovery still knows last pose.
        self._pose_loss_since_s = None
        self._pose_reacquire_since_s = None
        self._pose_recovery_started_s = None
        self._pose_recovery_anchor_xy = None
        self._pose_recovery_blind_cmd = ZERO_VELOCITY_CMD
        self._pose_recovery_phase = PoseRecoveryPhase.NONE
        self._cube_occluded_since_s = None
        self._front_occluded_since_s = None
        self._deliver_cube_confirmed = False
        self._deliver_saw_cube_in_scoop = False
        self._deliver_phase = DeliverPhase.ALIGN_AND_APPROACH
        self._deliver_commit_started_s = None
        self._deliver_commit_best_x_m = None
        self._deliver_commit_progress_s = None
        self._deliver_blind_push_until_s = None
        self._approach_started_s = None
        self._approach_best_dist_m = None
        self._approach_ref_theta_rad = None
        self._approach_no_progress_s = 0.0
        self._last_approach_tick_s = None
        self._approach_blocked_since_s = None
        self._recover_start_xy = None
        self._recover_started_s = None
        self._just_recovered = False
        self._leave_started_s = None
        self._line_started_s = None
        self._line_backup_started_s = None
        self._line_white_since_s = None
        self._line_turn_started_s = None
        self._last_drive_cmd = ZERO_VELOCITY_CMD
        self._turn_since_linear_rad = 0.0
        self._line_escape_fault = False
        self._motion.reset()

    def step(self, world: WorldModel, inputs: CycleInputs) -> CycleOutput:
        """Executes one deterministic control cycle and returns CycleOutput."""
        self._last_dt_s = max(0.0, inputs.dt_s)
        self._refresh_exclusions(world, inputs.now_s)
        own_pose = world.own_pose(inputs.now_s)
        if self._line_escape_fault:
            is_recovered_inside = (
                not inputs.line_detected
                and own_pose is not None
                and is_point_in_safe_arena(
                    (own_pose.x_m, own_pose.y_m),
                    config=self._cfg.mission.planner.arena,
                )
            )
            if is_recovered_inside:
                self._line_escape_fault = False
            else:
                self._last_approach_tick_s = None
                self._motion.reset()
                self.state = PlannerState.STOPPED
                return self._emit(ZERO_VELOCITY_CMD, inputs.now_s)

        # Escape the physical border even if the camera lost the robot at the image edge.
        if self._line_started_s is not None or inputs.line_detected:
            self._last_approach_tick_s = None
            return self._step_line_escape(own_pose, inputs)

        if own_pose is None:
            return self._handle_missing_pose(world, inputs)

        self._pose_history.record(own_pose, inputs.now_s)
        self._pose_loss_since_s = None
        self._deliver_blind_push_until_s = None
        recovery_out = self._step_visible_pose_recovery(world, own_pose, inputs)
        if recovery_out is not None:
            return recovery_out

        if inputs.traffic_evasion_cmd is not None:
            self._last_approach_tick_s = None
            self._motion.reset()
            return self._emit(
                inputs.traffic_evasion_cmd,
                inputs.now_s,
                want_zone=self._holds_intent(),
            )

        is_in_zone_commit = self.state in (PlannerState.DELIVER, PlannerState.LEAVE)
        if inputs.traffic_must_wait and not is_in_zone_commit:
            self._last_approach_tick_s = None
            self._motion.reset()
            return self._emit(
                ZERO_VELOCITY_CMD,
                inputs.now_s,
                override_state=PlannerState.WAIT,
                want_zone=self._holds_intent(),
            )

        if self.state == PlannerState.STOPPED:
            self.state = PlannerState.IDLE
        out = self._dispatch_state(world, own_pose, inputs)
        if self.state in (PlannerState.GO_TO_APPROACH, PlannerState.IDLE):
            return self._detour_red_cube(out, world, own_pose, now_s=inputs.now_s)
        return out

    def _detour_red_cube(
        self,
        out: CycleOutput,
        world: WorldModel,
        own: Pose2D,
        *,
        now_s: float,
    ) -> CycleOutput:
        """Swaps a transit command that a red cube blocks for one that works around it."""
        red_xy = tuple((c.x_m, c.y_m) for c in world.cubes_by_color(CubeColor.RED, now_s))
        if not red_xy or self._approach_pose is None:
            return out
        cmd = choose_detour_cmd(
            out.cmd,
            own,
            red_cubes_xy=red_xy,
            target_theta_rad=self._approach_pose.theta_rad,
            config=self._cfg.mission.planner.arena,
        )
        return out if cmd == out.cmd else replace(out, cmd=cmd)

    def _handle_missing_pose(
        self,
        world: WorldModel,
        inputs: CycleInputs,
    ) -> CycleOutput:
        self._last_approach_tick_s = None
        self._pose_reacquire_since_s = None
        self._prune_pose_loss_events(inputs.now_s)
        last_sample = self._pose_history.last_sample()
        is_individual_loss = world.is_world_fresh(inputs.now_s) and last_sample is not None
        if not is_individual_loss:
            should_release = self._holds_intent()
            self._pose_loss_since_s = None
            self._pose_recovery_started_s = None
            if self._pose_recovery_phase != PoseRecoveryPhase.STOP_FALLBACK:
                self._pose_recovery_phase = PoseRecoveryPhase.NONE
            self.state = PlannerState.STOPPED
            self._motion.reset()
            return self._emit(ZERO_VELOCITY_CMD, inputs.now_s, release_zone=should_release)

        if self._pose_recovery_phase == PoseRecoveryPhase.STOP_FALLBACK:
            self.state = PlannerState.STOPPED
            self._motion.reset()
            return self._emit(ZERO_VELOCITY_CMD, inputs.now_s)

        if (
            self.state == PlannerState.DELIVER
            and self._deliver_phase == DeliverPhase.COMMITTED_PUSH
            and last_sample is not None
        ):
            return self._handle_missing_pose_committed_deliver(last_sample.pose, inputs.now_s)

        if self._pose_loss_since_s is None:
            self._pose_loss_since_s = inputs.now_s
        loss_elapsed_s = inputs.now_s - self._pose_loss_since_s
        is_in_grace = (
            self._pose_recovery_phase in (PoseRecoveryPhase.NONE, PoseRecoveryPhase.GRACE_WAIT)
            and loss_elapsed_s < POSE_LOSS_GRACE_S
        )
        if is_in_grace:
            self._pose_recovery_phase = PoseRecoveryPhase.GRACE_WAIT
            self._motion.reset()
            return self._emit(ZERO_VELOCITY_CMD, inputs.now_s)

        if self._pose_recovery_phase != PoseRecoveryPhase.BLIND_RETURN:
            self._pose_loss_events_s.append(inputs.now_s)
            if len(self._pose_loss_events_s) > POSE_RECOVERY_MAX_ATTEMPTS:
                return self._enter_pose_stop_fallback(inputs.now_s)
            anchor_xy = self._pose_history.select_safe_return_anchor()
            if anchor_xy is None:
                return self._enter_pose_stop_fallback(inputs.now_s)
            ref_cmd = inputs.last_applied_cmd or self._last_drive_cmd
            assert last_sample is not None
            self._pose_recovery_anchor_xy = anchor_xy
            self._pose_recovery_blind_cmd = compute_blind_return_cmd(
                last_sample.pose,
                anchor_xy,
                last_cmd=ref_cmd,
                elapsed_s=max(0.0, inputs.now_s - last_sample.timestamp_s),
            )
            self._pose_recovery_started_s = inputs.now_s
            self._pose_recovery_phase = PoseRecoveryPhase.BLIND_RETURN
            self._motion.reset()
            LOGGER.warning(
                "Pose lost; starting BLIND_RETURN toward anchor (%.2f, %.2f) cmd=(%.2f, %.2f).",
                anchor_xy[0],
                anchor_xy[1],
                self._pose_recovery_blind_cmd.vx_mps,
                self._pose_recovery_blind_cmd.vy_mps,
            )

        assert self._pose_recovery_started_s is not None
        if (inputs.now_s - self._pose_recovery_started_s) >= POSE_RECOVERY_BLIND_MAX_S:
            return self._enter_pose_stop_fallback(inputs.now_s)

        return self._emit(
            self._pose_recovery_blind_cmd,
            inputs.now_s,
            override_state=PlannerState.RECOVER,
        )

    def _enter_pose_stop_fallback(self, now_s: float) -> CycleOutput:
        LOGGER.warning(
            "Pose recovery entered STOP_FALLBACK (attempts=%d).",
            len(self._pose_loss_events_s),
        )
        should_release = self._holds_intent()
        self._pose_recovery_phase = PoseRecoveryPhase.STOP_FALLBACK
        self._pose_recovery_started_s = None
        self.state = PlannerState.STOPPED
        self._motion.reset()
        return self._emit(ZERO_VELOCITY_CMD, now_s, release_zone=should_release)

    def _step_visible_pose_recovery(
        self,
        world: WorldModel,
        own: Pose2D,
        inputs: CycleInputs,
    ) -> CycleOutput | None:
        self._prune_pose_loss_events(inputs.now_s)
        if self._pose_recovery_phase == PoseRecoveryPhase.GRACE_WAIT:
            self._pose_recovery_phase = PoseRecoveryPhase.NONE
            self._pose_reacquire_since_s = None
            return None

        if self._pose_recovery_phase in (
            PoseRecoveryPhase.BLIND_RETURN,
            PoseRecoveryPhase.REACQUIRE_DEBOUNCE,
            PoseRecoveryPhase.STOP_FALLBACK,
        ):
            was_stop_fallback = self._pose_recovery_phase == PoseRecoveryPhase.STOP_FALLBACK
            if self._pose_reacquire_since_s is None:
                self._pose_reacquire_since_s = inputs.now_s
                if not was_stop_fallback:
                    self._pose_recovery_phase = PoseRecoveryPhase.REACQUIRE_DEBOUNCE
            if (inputs.now_s - self._pose_reacquire_since_s) < POSE_REACQUIRE_CONFIRM_S:
                self._motion.reset()
                return self._emit(
                    ZERO_VELOCITY_CMD,
                    inputs.now_s,
                    override_state=(
                        PlannerState.STOPPED if was_stop_fallback else PlannerState.RECOVER
                    ),
                )
            self._pose_reacquire_since_s = None
            if was_stop_fallback:
                self._pose_recovery_phase = PoseRecoveryPhase.NONE
                self._pose_recovery_anchor_xy = None
                if self.target_cube_id > 0:
                    self._exclude_target(inputs.now_s, reason="pose_loss_budget")
                self.state = PlannerState.IDLE
                return None

            if len(self._pose_loss_events_s) >= POSE_RECOVERY_MAX_ATTEMPTS:
                self._pose_recovery_phase = PoseRecoveryPhase.NONE
                self._pose_recovery_anchor_xy = None
                if self.target_cube_id > 0:
                    self._exclude_target(inputs.now_s, reason="pose_loss_budget")
                self.state = PlannerState.IDLE
                return None

            anchor_xy = self._pose_recovery_anchor_xy
            if anchor_xy is not None:
                dist_m = math.hypot(anchor_xy[0] - own.x_m, anchor_xy[1] - own.y_m)
                if dist_m > POSE_RECOVERY_ARRIVAL_M + POINT_EPSILON_M:
                    self._pose_recovery_phase = PoseRecoveryPhase.GUIDED_SETTLE
                    self._motion.reset()
                    return self._step_guided_pose_settle(world, own, inputs)

            self._pose_recovery_phase = PoseRecoveryPhase.NONE
            self._pose_recovery_anchor_xy = None
            return None

        if self._pose_recovery_phase == PoseRecoveryPhase.GUIDED_SETTLE:
            return self._step_guided_pose_settle(world, own, inputs)

        return None

    def _step_guided_pose_settle(
        self,
        world: WorldModel,
        own: Pose2D,
        inputs: CycleInputs,
    ) -> CycleOutput | None:
        anchor_xy = self._pose_recovery_anchor_xy
        if anchor_xy is None:
            self._pose_recovery_phase = PoseRecoveryPhase.NONE
            return None

        dist_m = math.hypot(anchor_xy[0] - own.x_m, anchor_xy[1] - own.y_m)
        if dist_m <= POSE_RECOVERY_ARRIVAL_M:
            self._pose_recovery_phase = PoseRecoveryPhase.NONE
            self._pose_recovery_anchor_xy = None
            has_budget = len(self._pose_loss_events_s) < POSE_RECOVERY_MAX_ATTEMPTS
            if self.target_cube_id > 0 and has_budget:
                self._resume_same_target_approach()
            else:
                if self.target_cube_id > 0:
                    self._exclude_target(inputs.now_s, reason="pose_loss_budget")
                self.state = PlannerState.IDLE
            self._motion.reset()
            return None

        cubes = world.all_cubes(inputs.now_s)
        path = plan_arena_path(
            (own.x_m, own.y_m),
            anchor_xy,
            cubes=cubes,
            peer_pose=world.peer_pose(inputs.now_s),
            config=self._cfg.mission.planner,
        )
        self._path = path.waypoints if path.is_valid else ((own.x_m, own.y_m), anchor_xy)
        self._approach_pose = Pose2D(anchor_xy[0], anchor_xy[1], own.theta_rad)
        cmd = self._follow_path(own, self._path, allow_strafe=True)
        return self._emit(cmd, inputs.now_s, override_state=PlannerState.RECOVER)

    def _prune_pose_loss_events(self, now_s: float) -> None:
        self._pose_loss_events_s = [
            ts for ts in self._pose_loss_events_s if (now_s - ts) <= POSE_LOSS_WINDOW_S
        ]

    def _dispatch_state(
        self,
        world: WorldModel,
        own_pose: Pose2D,
        inputs: CycleInputs,
    ) -> CycleOutput:
        if self._border_drag is not None:
            return self._step_border_drag(world, own_pose, inputs)
        if self.state == PlannerState.RECOVER:
            return self._step_recover(world, own_pose, inputs)
        handlers = {
            PlannerState.LEAVE: self._step_leave,
            PlannerState.DELIVER: self._step_deliver,
            PlannerState.REQUEST_ZONE: self._step_request_zone,
            PlannerState.PUSH: self._step_push,
            PlannerState.PIVOT_ALIGN: self._step_pivot_align,
            PlannerState.STRAFE_ALIGN: self._step_strafe_align,
            PlannerState.GO_TO_APPROACH: self._step_go_to_approach,
        }
        handler = handlers.get(self.state, self._step_idle)
        return handler(world, own_pose, inputs)

    def _step_idle(self, world: WorldModel, own: Pose2D, inputs: CycleInputs) -> CycleOutput:
        cubes = world.all_cubes(inputs.now_s)
        target = select_mission_target(
            own,
            cubes,
            config=self._cfg.mission,
            current_target_id=self.target_cube_id,
            excluded_ids=frozenset(self._exclusions),
            peer_pose=world.peer_pose(inputs.now_s),
            peer_plan=inputs.peer_plan,
        )
        if target is None:
            for cube in cubes:
                if self._start_border_drag(world, cube.cube_id, now_s=inputs.now_s):
                    return self._step_border_drag(world, own, inputs)
            return self._step_park_idle(world, own, cubes=cubes, inputs=inputs)

        self._park_settled = False

        self.target_cube_id = target.cube.cube_id
        self._last_cube_xy = (target.cube.x_m, target.cube.y_m)
        self._approach_pose = target.approach_pose
        self._path = target.approach_path.waypoints
        self._approach_plan_cube_xy = (target.cube.x_m, target.cube.y_m)
        self._approach_plan_at_s = inputs.now_s
        if target.push_plan is not None:
            self._push_strategy = target.push_plan.strategy
            self._is_standoff_approach = target.push_plan.is_standoff
            self._push_goal_xy = target.push_plan.push_goal_xy
            self._strafe_lane_y_m = target.push_plan.lane_y_m
        else:
            self._push_strategy = PushStrategy.DIRECT_PUSH
            self._push_goal_xy = self._cfg.mission.pre_zone_xy
            self._strafe_lane_y_m = self._cfg.mission.pre_zone_xy[1]
        self._strafe_started_s = None
        self._pivot_started_s = None
        self._park_settled = False
        self._reset_approach_tracking()
        self.state = PlannerState.GO_TO_APPROACH
        self._motion.reset()
        return self._step_go_to_approach(world, own, inputs)

    def _start_border_drag(self, world: WorldModel, cube_id: int, *, now_s: float) -> bool:
        """Starts the single touch-and-turn attempt allowed for a cube next to the border."""
        cubes = world.all_cubes(now_s)
        cube = next((c for c in cubes if c.cube_id == cube_id), None)
        if cube is None or cube.color != self._cfg.mission.target_color:
            return False
        cube_xy = (cube.x_m, cube.y_m)
        is_tried = cube_id in self._border_drag_tried_xy or any(
            math.dist(cube_xy, tried_xy) <= EXCLUSION_MOVED_M
            for tried_xy in self._border_drag_tried_xy.values()
        )
        if is_tried:
            return False
        plan = plan_border_drag(
            cube_xy,
            red_cubes_xy=tuple((c.x_m, c.y_m) for c in cubes if c.color == CubeColor.RED),
            peer_pose=world.peer_pose(now_s),
            config=self._cfg.mission.planner.arena,
        )
        if plan is None:
            return False

        LOGGER.info("Dragging cube #%d off the border", cube_id)
        self.reset()
        self._border_drag = plan
        self._border_drag_phase = BorderDragPhase.TRANSIT
        self._border_drag_started_s = now_s
        self._border_drag_tried_xy[cube_id] = cube_xy
        self.target_cube_id = cube_id
        self._last_cube_xy = cube_xy
        self._approach_pose = plan.entry_pose
        self.state = PlannerState.GO_TO_APPROACH
        return True

    def _step_border_drag(
        self,
        world: WorldModel,
        own: Pose2D,
        inputs: CycleInputs,
    ) -> CycleOutput:
        """Drives to the entry pose, touches the cube and turns it away from the border."""
        plan = self._border_drag
        if inputs.now_s - self._border_drag_started_s > BORDER_DRAG_MAX_S:
            self._exclude_target(inputs.now_s, reason="border_drag_timeout", is_retryable=True)
            return self._emit(ZERO_VELOCITY_CMD, inputs.now_s)

        entry = plan.entry_pose
        if self._border_drag_phase == BorderDragPhase.TRANSIT:
            dist_m = math.hypot(entry.x_m - own.x_m, entry.y_m - own.y_m)
            if dist_m > BORDER_DRAG_ARRIVAL_M:
                return self._emit(self._border_drag_transit_cmd(world, own, inputs), inputs.now_s)
            self._border_drag_phase = BorderDragPhase.ENTER
            self._path = ((own.x_m, own.y_m), (plan.pivot_pose.x_m, plan.pivot_pose.y_m))

        cmd, self._border_drag_phase = compute_border_drag_cmd(
            own,
            plan,
            self._border_drag_phase,
            config=self._cfg.mission.planner.arena,
        )
        if self._border_drag_phase == BorderDragPhase.TURN:
            self.state = PlannerState.PIVOT_ALIGN
        if self._border_drag_phase == BorderDragPhase.DONE:
            # The cube is now off the border, so the normal approach takes over from here.
            self._border_drag = None
            self._approach_pose = None
            self._path = ()
            self._reset_approach_tracking()
            self.state = PlannerState.GO_TO_APPROACH
        return self._emit(cmd, inputs.now_s)

    def _border_drag_transit_cmd(
        self,
        world: WorldModel,
        own: Pose2D,
        inputs: CycleInputs,
    ) -> VelocityCmd:
        entry = self._border_drag.entry_pose
        if self._needs_park_replan(own, entry, inputs.now_s):
            path = plan_arena_path(
                (own.x_m, own.y_m),
                (entry.x_m, entry.y_m),
                cubes=world.all_cubes(inputs.now_s),
                peer_pose=world.peer_pose(inputs.now_s),
                target_cube_id=self.target_cube_id,
                config=self._cfg.mission.planner,
            )
            self._path = path.waypoints
            self._approach_plan_at_s = inputs.now_s
        return self._follow_path(
            own,
            self._path,
            final_heading=entry.theta_rad,
        )

    def _step_park_idle(
        self,
        world: WorldModel,
        own: Pose2D,
        *,
        cubes: tuple[CubeObservation, ...],
        inputs: CycleInputs,
    ) -> CycleOutput:
        self.target_cube_id = 0
        park_pose = self._cfg.mission.park_pose
        self._approach_pose = park_pose
        dist_m = math.hypot(park_pose.x_m - own.x_m, park_pose.y_m - own.y_m)
        if self._park_settled and dist_m <= PARK_POS_HYSTERESIS_M:
            self._path = ()
            self._motion.reset()
            return self._emit(ZERO_VELOCITY_CMD, inputs.now_s)

        self._park_settled = False
        has_scoop_cube = any(
            cube.color != CubeColor.RED and is_cube_in_scoop(own, (cube.x_m, cube.y_m))
            for cube in cubes
        )
        if has_scoop_cube and is_point_in_safe_arena(
            (own.x_m, own.y_m),
            config=self._cfg.mission.planner.arena,
        ):
            self._path = ()
            self._motion.reset()
            return self._emit(pure_straight(-self._cfg.recover_speed_mps), inputs.now_s)

        if dist_m <= PARK_POS_TOLERANCE_M:
            self._path = ()
            heading_err_rad = wrap_angle(park_pose.theta_rad - own.theta_rad)
            if abs(heading_err_rad) <= PARK_HEADING_TOLERANCE_RAD:
                self._park_settled = True
                self._motion.reset()
                return self._emit(ZERO_VELOCITY_CMD, inputs.now_s)
            turn_speed = min(
                self._cfg.motion.turn_speed_radps,
                max(
                    self._cfg.motion.min_turn_speed_radps,
                    abs(heading_err_rad) * self._cfg.motion.turn_kp,
                ),
            )
            return self._emit(pure_turn(heading_err_rad, turn_speed), inputs.now_s)

        if self._needs_park_replan(own, park_pose, inputs.now_s):
            park_path = plan_arena_path(
                (own.x_m, own.y_m),
                (park_pose.x_m, park_pose.y_m),
                cubes=cubes,
                peer_pose=world.peer_pose(inputs.now_s),
                config=self._cfg.mission.planner,
            )
            if not park_path.is_valid:
                red_only = tuple(c for c in cubes if c.color == CubeColor.RED)
                park_path = plan_arena_path(
                    (own.x_m, own.y_m),
                    (park_pose.x_m, park_pose.y_m),
                    cubes=red_only,
                    peer_pose=world.peer_pose(inputs.now_s),
                    config=self._cfg.mission.planner,
                )
            if not park_path.is_valid:
                red_only = tuple(c for c in cubes if c.color == CubeColor.RED)
                park_path = plan_arena_path(
                    (own.x_m, own.y_m),
                    (park_pose.x_m, park_pose.y_m),
                    cubes=red_only,
                    peer_pose=None,
                    config=self._cfg.mission.planner,
                )
            self._path = park_path.waypoints
            self._approach_plan_at_s = inputs.now_s
        cmd = self._follow_path(
            own,
            self._path,
            final_heading=park_pose.theta_rad,
        )
        return self._emit(cmd, inputs.now_s)

    def _needs_park_replan(
        self,
        own: Pose2D,
        park_pose: Pose2D,
        now_s: float,
    ) -> bool:
        """Returns whether the committed IDLE park path needs refreshing."""
        if len(self._path) < 2 or self._path[-1] != (park_pose.x_m, park_pose.y_m):
            return True
        if now_s - self._approach_plan_at_s >= PARK_REPLAN_PERIOD_S:
            return True
        own_xy = (own.x_m, own.y_m)
        min_dev_m = min(
            distance_point_to_segment(own_xy, self._path[idx], self._path[idx + 1])
            for idx in range(len(self._path) - 1)
        )
        return min_dev_m > PLAN_REPLAN_PATH_DEV_M

    def _resolve_approach_plan(
        self,
        world: WorldModel,
        own: Pose2D,
        *,
        cube: CubeObservation,
        cubes: tuple[CubeObservation, ...],
        inputs: CycleInputs,
    ) -> Pose2D | CycleOutput:
        cube_xy = (cube.x_m, cube.y_m)
        if not self._needs_approach_replan(own, cube_xy, inputs.now_s):
            assert self._approach_pose is not None
            return self._approach_pose

        push_goal_xy = resolve_push_goal_xy(
            cube_xy,
            pre_zone_xy=self._cfg.mission.pre_zone_xy,
            delivery_slot_xy=inputs.delivery_slot_xy,
        )
        red_xy = tuple((c.x_m, c.y_m) for c in cubes if c.color == CubeColor.RED)
        preferred_theta_rad = (
            self._approach_pose.theta_rad if self._approach_pose is not None else None
        )
        planned = plan_omni_target_approach(
            own,
            cube,
            push_goal_xy,
            cubes=cubes,
            red_xy=red_xy,
            peer_pose=world.peer_pose(inputs.now_s),
            peer_path=inputs.peer_plan.path if inputs.peer_plan else (),
            planner_cfg=self._cfg.mission.planner,
            preferred_theta_rad=preferred_theta_rad,
        )
        if planned is None:
            return self._handle_blocked_approach(
                cube,
                push_goal_xy=push_goal_xy,
                red_xy=red_xy,
                now_s=inputs.now_s,
            )

        self._approach_blocked_since_s = None
        push_plan, path = planned
        self._approach_pose = push_plan.approach_pose
        self._path = path.waypoints
        self._approach_plan_cube_xy = cube_xy
        self._approach_plan_at_s = inputs.now_s
        self._push_strategy = push_plan.strategy
        self._is_standoff_approach = push_plan.is_standoff
        self._push_goal_xy = push_plan.push_goal_xy
        self._strafe_lane_y_m = push_plan.lane_y_m
        return push_plan.approach_pose

    def _is_approach_committed(self, own: Pose2D) -> bool:
        """Returns True when the robot is within final commitment radius of approach."""
        if self._approach_pose is None:
            return False
        dist_m = math.hypot(
            self._approach_pose.x_m - own.x_m,
            self._approach_pose.y_m - own.y_m,
        )
        return dist_m <= APPROACH_COMMIT_RADIUS_M

    def _is_front_cube_confirming_target(
        self,
        own: Pose2D,
        front_cube: FrontCubeDetection | None,
    ) -> bool:
        """Returns True when onboard front vision confirms the occluded target cube."""
        if front_cube is None or not front_cube.is_visible:
            return False
        if self._last_cube_xy is None:
            return False
        dx_m = self._last_cube_xy[0] - own.x_m
        dy_m = self._last_cube_xy[1] - own.y_m
        ahead_m = math.cos(own.theta_rad) * dx_m + math.sin(own.theta_rad) * dy_m
        dist_m = math.hypot(dx_m, dy_m)
        return ahead_m > 0.0 and dist_m <= APPROACH_FRONT_CAM_COMMIT_DIST_M

    def _find_visible_approach_cube(
        self,
        cubes: tuple[CubeObservation, ...],
        *,
        now_s: float,
    ) -> CubeObservation | None:
        reid_radius_m = (
            DEFAULT_RECOVER_REID_RADIUS_M if self._just_recovered else DEFAULT_CUBE_REID_RADIUS_M
        )
        cube = find_tracked_cube(
            cubes,
            target_id=self.target_cube_id,
            target_color=self._cfg.mission.target_color,
            last_xy=self._last_cube_xy,
            reid_radius_m=reid_radius_m,
            allow_in_zone=self._just_recovered,
        )
        if cube is None:
            return None

        self._cube_occluded_since_s = None
        self._front_occluded_since_s = None
        self._just_recovered = False
        is_fully_delivered = (
            is_cube_in_delivery_zone((cube.x_m, cube.y_m))
            and cube.x_m >= ZONE_GREEN_LINE_X_M + DELIVER_ZONE_COMMIT_DEPTH_M
        )
        if is_fully_delivered:
            self.reset()
            return None
        return cube

    def _handle_missing_approach_cube(
        self,
        world: WorldModel,
        own: Pose2D,
        inputs: CycleInputs,
    ) -> CycleOutput:
        """Handles temporary cube occlusion during GO_TO_APPROACH without premature reset."""
        if self._is_front_cube_confirming_target(own, inputs.front_cube):
            self._cube_occluded_since_s = None
            assert self._last_cube_xy is not None
            return self._enter_carry_transport(
                world,
                own,
                cube_xy=self._last_cube_xy,
                inputs=inputs,
            )

        if self._cube_occluded_since_s is None:
            self._cube_occluded_since_s = inputs.now_s
        is_committed = self._is_approach_committed(own)
        grace_s = (
            max(self._cfg.scoop_occlusion_grace_s, APPROACH_OCCLUSION_GRACE_S)
            if is_committed
            else self._cfg.scoop_occlusion_grace_s
        )
        if inputs.now_s - self._cube_occluded_since_s > grace_s:
            if is_committed:
                return self._start_recover(own, inputs.now_s, reason="approach_occluded")
            self._last_target_release_reason = "approach_lost"
            self.reset()
        return self._emit(ZERO_VELOCITY_CMD, inputs.now_s)

    def _step_go_to_approach(
        self,
        world: WorldModel,
        own: Pose2D,
        inputs: CycleInputs,
    ) -> CycleOutput:
        cubes = world.all_cubes(inputs.now_s)
        cube = self._find_visible_approach_cube(cubes, now_s=inputs.now_s)
        if cube is None:
            if self.state == PlannerState.IDLE:
                return self._emit(ZERO_VELOCITY_CMD, inputs.now_s)
            return self._handle_missing_approach_cube(world, own, inputs)

        self.target_cube_id = cube.cube_id
        self._last_cube_xy = (cube.x_m, cube.y_m)
        if self._approach_started_s is None:
            self._approach_started_s = inputs.now_s
        plan_or_out = self._resolve_approach_plan(
            world,
            own,
            cube=cube,
            cubes=cubes,
            inputs=inputs,
        )
        if isinstance(plan_or_out, CycleOutput):
            return plan_or_out

        approach = plan_or_out
        cube_xy = (cube.x_m, cube.y_m)
        is_entry_ready = self._is_standoff_approach and self._is_entry_ready(
            world,
            own,
            cube_xy=cube_xy,
            cubes=cubes,
            inputs=inputs,
        )
        is_seated = self._is_cube_seated(
            own,
            cube_xy,
            max_ahead_m=SCOOP_CONTACT_MAX_AHEAD_M,
        )
        if is_seated:
            self._adopt_current_heading(own, cube_xy)
        if is_entry_ready or is_seated:
            return self._enter_carry_transport(
                world,
                own,
                cube_xy=cube_xy,
                inputs=inputs,
            )
        dist_m = math.hypot(approach.x_m - own.x_m, approach.y_m - own.y_m)
        angle_err = abs(wrap_angle(approach.theta_rad - own.theta_rad))
        is_arrived = (
            dist_m <= self._cfg.motion.pos_tolerance_m
            and angle_err <= self._cfg.motion.align_tolerance_rad
        )
        is_stalled = self._check_approach_stalled(
            dist_m,
            own.theta_rad,
            now_s=inputs.now_s,
            dt_s=inputs.dt_s,
        )
        has_scoop_target = is_cube_in_scoop(
            own,
            cube_xy,
            max_ahead_m=SEAT_ENTRY_MAX_AHEAD_M,
        ) or self._is_front_cube_confirming_target(own, inputs.front_cube)
        is_close_capture = (
            is_stalled and dist_m <= APPROACH_CLOSE_CAPTURE_DIST_M and has_scoop_target
        )
        if is_arrived or is_close_capture or (is_stalled and is_cube_in_scoop(own, cube_xy)):
            return self._enter_carry_transport(
                world,
                own,
                cube_xy=cube_xy,
                inputs=inputs,
            )
        if is_stalled:
            LOGGER.warning(
                "Excluding cube #%d after approach stall (dist=%.3fm, no_progress=%.1fs).",
                cube.cube_id,
                dist_m,
                self._approach_no_progress_s,
            )
            self._exclude_target(inputs.now_s, reason="approach_stall", is_retryable=True)
            return self._emit(ZERO_VELOCITY_CMD, inputs.now_s)

        cmd = self._resolve_approach_cmd(own, final_heading=approach.theta_rad)
        cmd = self._back_off_before_turning(cmd, own=own, cube_xy=cube_xy)
        is_close_aligned = (
            dist_m <= FRONT_CAM_ENGAGE_DIST_M and angle_err <= self._cfg.motion.align_tolerance_rad
        )
        if is_close_aligned and inputs.front_cube is not None:
            vy_mps = compute_front_alignment_vy(inputs.front_cube)
            if vy_mps != 0.0:
                cmd = VelocityCmd(cmd.vx_mps, vy_mps, cmd.wz_radps)
        return self._emit(cmd, inputs.now_s)

    def _is_cube_seated(
        self,
        own: Pose2D,
        cube_xy: Point2D,
        *,
        max_ahead_m: float,
    ) -> bool:
        """Returns True when the cube already rests between the wings, so A is pointless."""
        return is_cube_in_scoop(
            own,
            cube_xy,
            min_ahead_m=self._cfg.mission.planner.arena.geometry.body_front_x_m,
            max_ahead_m=max_ahead_m,
            max_lateral_m=SCOOP_CONTACT_MAX_LATERAL_M,
        )

    def _is_entry_ready(
        self,
        world: WorldModel,
        own: Pose2D,
        *,
        cube_xy: Point2D,
        cubes: tuple[CubeObservation, ...],
        inputs: CycleInputs,
    ) -> bool:
        """Returns True when the cube can be entered from here, without reaching A exactly."""
        assert self._approach_pose is not None
        heading_err_rad = abs(wrap_angle(self._approach_pose.theta_rad - own.theta_rad))
        if heading_err_rad > self._cfg.motion.align_tolerance_rad:
            return False
        return is_straight_entry_clear(
            own,
            cube_xy,
            red_cubes_xy=tuple((c.x_m, c.y_m) for c in cubes if c.color == CubeColor.RED),
            peer_pose=world.peer_pose(inputs.now_s),
            config=self._cfg.mission.planner.arena,
        )

    def _adopt_current_heading(self, own: Pose2D, cube_xy: Point2D) -> None:
        # The plan assumed the heading of A; the cube is carried from the current one instead.
        if self._push_strategy == PushStrategy.TWO_STAGE_EXTRACT:
            return
        goal_xy = self._push_goal_xy
        self._push_strategy = strategy_for_approach_angle(
            own.theta_rad,
            goal_angle_rad=math.atan2(goal_xy[1] - cube_xy[1], goal_xy[0] - cube_xy[0]),
        )

    def _enter_carry_transport(
        self,
        world: WorldModel,
        own: Pose2D,
        *,
        cube_xy: Point2D,
        inputs: CycleInputs,
    ) -> CycleOutput:
        self._reset_approach_tracking()
        self._cube_occluded_since_s = None
        self._motion.reset()
        is_seat_strategy = self._push_strategy in (
            PushStrategy.STRAFE_TO_LANE,
            PushStrategy.CAPTURE_AND_PIVOT,
        )
        cos_t = math.cos(own.theta_rad)
        sin_t = math.sin(own.theta_rad)
        lateral_m = -sin_t * (cube_xy[0] - own.x_m) + cos_t * (cube_xy[1] - own.y_m)
        ahead_m = cos_t * (cube_xy[0] - own.x_m) + sin_t * (cube_xy[1] - own.y_m)
        needs_seat = (
            is_seat_strategy
            or abs(lateral_m) > SCOOP_CONTACT_MAX_LATERAL_M
            or ahead_m > APPROACH_CONTACT_STANDOFF_M + self._cfg.motion.pos_tolerance_m
        )
        self._carry_phase = CarryPhase.SEAT if needs_seat else CarryPhase.PUSH
        self._seat_started_s = inputs.now_s if needs_seat else None
        self._contact_ahead_m = self._nominal_contact_ahead_m()
        self._push_line_start = cube_xy
        self._push_started_s = inputs.now_s
        self._strafe_started_s = None
        self._pivot_started_s = None
        return self._step_carry_transport(world, own, inputs)

    def _resolve_approach_cmd(
        self,
        own: Pose2D,
        *,
        final_heading: float,
    ) -> VelocityCmd:
        """Follows approach path, turning to final_heading if border blocks translation."""
        arena_cfg = self._cfg.mission.planner.arena
        cmd = self._follow_path(own, self._path, final_heading=final_heading, allow_strafe=True)
        guarded = guard_arena_footprint(cmd, own, config=arena_cfg)
        has_cmd_linear = math.hypot(cmd.vx_mps, cmd.vy_mps) > POINT_EPSILON_M
        has_guarded_linear = math.hypot(guarded.vx_mps, guarded.vy_mps) > POINT_EPSILON_M
        if (has_cmd_linear and not has_guarded_linear) or (
            cmd != ZERO_VELOCITY_CMD and guarded == ZERO_VELOCITY_CMD
        ):
            self._motion.reset()
            fallback = self._follow_path(
                own,
                self._path,
                final_heading=final_heading,
                allow_strafe=False,
            )
            guarded_fb = guard_arena_footprint(fallback, own, config=arena_cfg)
            if math.hypot(guarded_fb.vx_mps, guarded_fb.vy_mps) <= POINT_EPSILON_M:
                turn_hint = wrap_angle(final_heading - own.theta_rad) or 1.0
                return guard_arena_footprint(
                    pure_turn(turn_hint, self._cfg.motion.turn_speed_radps),
                    own,
                    config=arena_cfg,
                )
            return fallback
        return cmd

    def _back_off_before_turning(
        self,
        cmd: VelocityCmd,
        *,
        own: Pose2D,
        cube_xy: Point2D,
    ) -> VelocityCmd:
        """Replaces a turn that would sweep the target cube with a move away from it."""
        dx_m = cube_xy[0] - own.x_m
        dy_m = cube_xy[1] - own.y_m
        arena_cfg = self._cfg.mission.planner.arena
        is_turning = abs(cmd.wz_radps) > self._cfg.motion.straight_max_wz_radps
        is_clear = math.hypot(dx_m, dy_m) >= turn_clearance_m(arena_cfg)
        if not self._is_standoff_approach or not is_turning or is_clear:
            return cmd
        ahead_m = math.cos(own.theta_rad) * dx_m + math.sin(own.theta_rad) * dy_m
        left_m = -math.sin(own.theta_rad) * dx_m + math.cos(own.theta_rad) * dy_m
        if abs(ahead_m) >= abs(left_m):
            retreat = pure_straight(-math.copysign(self._cfg.recover_speed_mps, ahead_m))
        else:
            retreat = pure_strafe(-left_m, self._cfg.cube_strafe_speed_mps)
        guarded = guard_arena_footprint(retreat, own, config=arena_cfg)
        # Without room to back off, the old close turn is still better than standing still.
        return cmd if guarded == ZERO_VELOCITY_CMD else guarded

    def _needs_approach_replan(
        self,
        own: Pose2D,
        cube_xy: Point2D,
        now_s: float,
    ) -> bool:
        """Returns whether the latched approach pose or A* path needs refreshing."""
        if (
            self._approach_pose is None
            or len(self._path) < 2
            or self._approach_plan_cube_xy is None
        ):
            return True
        cube_shift_m = math.hypot(
            cube_xy[0] - self._approach_plan_cube_xy[0],
            cube_xy[1] - self._approach_plan_cube_xy[1],
        )
        if cube_shift_m > PLAN_REPLAN_CUBE_SHIFT_M:
            return True
        dist_to_approach_m = math.hypot(
            self._approach_pose.x_m - own.x_m,
            self._approach_pose.y_m - own.y_m,
        )
        own_xy = (own.x_m, own.y_m)
        min_dev_m = min(
            distance_point_to_segment(own_xy, self._path[idx], self._path[idx + 1])
            for idx in range(len(self._path) - 1)
        )
        # The lock is meant to start near the cube, so a farther A shrinks it.
        extra_standoff_m = (
            math.dist(cube_xy, (self._approach_pose.x_m, self._approach_pose.y_m))
            - APPROACH_CONTACT_STANDOFF_M
        )
        if dist_to_approach_m <= APPROACH_LOCK_RADIUS_M - max(0.0, extra_standoff_m):
            return min_dev_m > PLAN_REPLAN_PATH_DEV_M
        if now_s - self._approach_plan_at_s >= PLAN_REFRESH_PERIOD_S:
            return True
        return min_dev_m > PLAN_REPLAN_PATH_DEV_M

    def _step_strafe_align(
        self,
        world: WorldModel,
        own: Pose2D,
        inputs: CycleInputs,
    ) -> CycleOutput:
        return self._step_carry_transport(world, own, inputs)

    def _step_pivot_align(
        self,
        world: WorldModel,
        own: Pose2D,
        inputs: CycleInputs,
    ) -> CycleOutput:
        return self._step_carry_transport(world, own, inputs)

    def _step_push(self, world: WorldModel, own: Pose2D, inputs: CycleInputs) -> CycleOutput:
        return self._step_carry_transport(world, own, inputs)

    def _resolve_carry_goal(
        self,
        cube: CubeObservation | None,
        inputs: CycleInputs,
    ) -> Point2D:
        if self._push_strategy == PushStrategy.TWO_STAGE_EXTRACT:
            return self._push_goal_xy
        if cube is not None:
            return resolve_push_goal_xy(
                (cube.x_m, cube.y_m),
                pre_zone_xy=self._cfg.mission.pre_zone_xy,
                delivery_slot_xy=inputs.delivery_slot_xy,
            )
        return self._cfg.mission.pre_zone_xy

    def _step_carry_transport(
        self,
        world: WorldModel,
        own: Pose2D,
        inputs: CycleInputs,
    ) -> CycleOutput:
        cubes = world.all_cubes(inputs.now_s)
        allow_zone_reid = self._last_cube_xy is not None and self._last_cube_xy[0] >= PRE_ZONE_X_M
        cube = find_tracked_cube(
            cubes,
            target_id=self.target_cube_id,
            target_color=self._cfg.mission.target_color,
            last_xy=self._last_cube_xy,
            allow_in_zone=allow_zone_reid,
        )
        goal_xy = self._resolve_carry_goal(cube, inputs)
        self._path = ((own.x_m, own.y_m), goal_xy)
        self._approach_pose = Pose2D(goal_xy[0], goal_xy[1], 0.0)

        if cube is None:
            return self._handle_occluded_push(own, goal_xy, inputs)

        self._cube_occluded_since_s = None
        self._front_occluded_since_s = None
        self.target_cube_id = cube.cube_id
        self._last_cube_xy = (cube.x_m, cube.y_m)
        is_seating = self._carry_phase == CarryPhase.SEAT
        if is_seating:
            if self._seat_started_s is None:
                self._seat_started_s = inputs.now_s
            if inputs.now_s - self._seat_started_s >= SEAT_MAX_DURATION_S:
                return self._start_recover(own, inputs.now_s, reason="seat_timeout")
        in_scoop = (
            is_cube_in_scoop(
                own,
                (cube.x_m, cube.y_m),
                max_ahead_m=SEAT_CAPTURE_MAX_AHEAD_M,
            )
            if is_seating
            else is_cube_in_scoop(own, (cube.x_m, cube.y_m))
        )
        if not in_scoop:
            return self._start_recover(own, inputs.now_s, reason="cube_slipped")

        at_pre_zone_x = cube.x_m >= PRE_ZONE_X_M - self._cfg.pre_zone_arrival_m
        at_goal = (
            math.hypot(goal_xy[0] - cube.x_m, goal_xy[1] - cube.y_m) <= self._cfg.pre_zone_arrival_m
        )
        if self._push_strategy == PushStrategy.TWO_STAGE_EXTRACT and at_goal:
            return self._finish_extract_stage(inputs.now_s)
        # A cube next to the pre-zone still has to reach the blade before asking for the zone.
        if is_seating:
            self._learn_contact_distance(own, (cube.x_m, cube.y_m))
        is_entering = is_seating and not self._is_cube_seated(
            own,
            (cube.x_m, cube.y_m),
            max_ahead_m=self._contact_ahead_m,
        )
        is_in_doorway_entry = self._is_doorway_handoff_cube((cube.x_m, cube.y_m))
        if (at_pre_zone_x or at_goal) and (not is_entering or is_in_doorway_entry):
            self.state = PlannerState.REQUEST_ZONE
            return self._step_request_zone(world, own, inputs)

        active_line_start = (
            self._push_line_start if self._carry_phase == CarryPhase.PUSH else (cube.x_m, cube.y_m)
        )
        allow_lane_strafe = (
            self._push_strategy in (PushStrategy.STRAFE_TO_LANE, PushStrategy.CAPTURE_AND_PIVOT)
            and self._carry_phase != CarryPhase.PUSH
        ) or self.state == PlannerState.STRAFE_ALIGN
        red_xy = tuple((c.x_m, c.y_m) for c in cubes if c.color == CubeColor.RED)
        carry_cfg = CarryConfig(
            lane_y_m=self._strafe_lane_y_m or self._cfg.mission.pre_zone_xy[1],
            allow_lane_strafe=allow_lane_strafe,
            strafe_speed_mps=self._cfg.cube_strafe_speed_mps,
            strafe_hold_vx_mps=self._cfg.cube_strafe_hold_vx_mps,
            contact_max_ahead_m=self._contact_ahead_m,
            motion_cfg=self._cfg.motion,
            arena_cfg=self._cfg.mission.planner.arena,
        )
        dec = compute_carry_cmd(
            own,
            (cube.x_m, cube.y_m),
            goal_xy,
            config=carry_cfg,
            red_cubes_xy=red_xy,
            peer_pose=world.peer_pose(inputs.now_s),
            line_start_xy=active_line_start,
            active_phase=self._carry_phase,
        )
        if dec.phase == CarryPhase.PUSH:
            bypass = self._bypass_red_cube(own, goal_xy, red_xy=red_xy, now_s=inputs.now_s)
            if bypass is not None:
                return bypass
        if dec.phase == CarryPhase.SEAT:
            side_step = self._side_step_red_while_seating(
                own,
                (cube.x_m, cube.y_m),
                red_xy=red_xy,
                now_s=inputs.now_s,
            )
            if side_step is not None:
                return side_step
        if dec.should_abort:
            return self._start_recover(own, inputs.now_s, reason="carry_abort")

        return self._apply_carry_decision(dec, own=own, cube=cube, inputs=inputs)

    def _side_step_red_while_seating(
        self,
        own: Pose2D,
        cube_xy: Point2D,
        *,
        red_xy: tuple[Point2D, ...],
        now_s: float,
    ) -> CycleOutput | None:
        """Moves sideways when a wing would hit a red cube before the blade reaches the cube.

        The scoop is much wider than a cube, so the entry can be off center and still capture it.
        """
        arena_cfg = self._cfg.mission.planner.arena
        dx_m = cube_xy[0] - own.x_m
        dy_m = cube_xy[1] - own.y_m
        ahead_m = math.cos(own.theta_rad) * dx_m + math.sin(own.theta_rad) * dy_m
        left_m = -math.sin(own.theta_rad) * dx_m + math.cos(own.theta_rad) * dy_m
        blocking_xy = find_blocking_red_xy(
            own,
            red_xy,
            travel_m=max(0.0, ahead_m - arena_cfg.geometry.contact_x_m),
            config=arena_cfg,
        )
        if blocking_xy is None:
            return None
        shift_m = choose_bypass_shift_m(
            own,
            red_xy,
            blocking_xy=blocking_xy,
            config=arena_cfg,
        )
        if shift_m is None or abs(left_m - shift_m) > SCOOP_CONTACT_MAX_LATERAL_M:
            return None
        cmd = VelocityCmd(
            0.0,
            math.copysign(self._cfg.cube_strafe_speed_mps, shift_m),
            0.0,
        )
        return self._emit(cmd, now_s)

    def _bypass_red_cube(
        self,
        own: Pose2D,
        goal_xy: Point2D,
        *,
        red_xy: tuple[Point2D, ...],
        now_s: float,
        want_zone: bool = False,
    ) -> CycleOutput | None:
        """Slides the carried cube sideways past a red cube standing in the push lane."""
        arena_cfg = self._cfg.mission.planner.arena
        blocking_xy = find_blocking_red_xy(
            own,
            red_xy,
            travel_m=math.dist((own.x_m, own.y_m), goal_xy),
            config=arena_cfg,
        )
        if blocking_xy is None:
            return None

        shift_m = choose_bypass_shift_m(
            own,
            red_xy,
            blocking_xy=blocking_xy,
            config=arena_cfg,
        )
        if shift_m is None:
            return self._start_recover(own, now_s, reason="red_in_push_lane")

        # The detour leaves the old push line on purpose, so steering restarts from here.
        self._push_line_start = self._last_cube_xy
        cmd = VelocityCmd(
            self._cfg.cube_strafe_hold_vx_mps,
            math.copysign(self._cfg.cube_strafe_speed_mps, shift_m),
            0.0,
        )
        return self._emit(cmd, now_s, want_zone=want_zone)

    def _learn_contact_distance(self, own: Pose2D, cube_xy: Point2D) -> None:
        """Detects contact from the cube moving along, since the pose offset is uncalibrated."""
        if self._push_line_start is None:
            return
        if math.dist(cube_xy, self._push_line_start) < SEAT_CONTACT_SHIFT_M:
            return
        ahead_m = math.cos(own.theta_rad) * (cube_xy[0] - own.x_m) + math.sin(own.theta_rad) * (
            cube_xy[1] - own.y_m
        )
        self._contact_ahead_m = clamp(
            ahead_m + SEAT_CONTACT_SLACK_M,
            self._nominal_contact_ahead_m(),
            SEAT_CONTACT_LIMIT_M,
        )

    def _nominal_contact_ahead_m(self) -> float:
        """Returns the distance at which the measured blade should already touch the cube.

        Strafing or turning earlier would leave the cube behind, above all with short wings.
        """
        geometry = self._cfg.mission.planner.arena.geometry
        return min(
            SCOOP_CONTACT_MAX_AHEAD_M,
            geometry.contact_x_m + SEAT_CONTACT_SLACK_M,
        )

    def _finish_extract_stage(self, now_s: float) -> CycleOutput:
        self._push_strategy = PushStrategy.DIRECT_PUSH
        self._push_goal_xy = self._cfg.mission.pre_zone_xy
        self._approach_pose = None
        self._path = ()
        self._just_recovered = True
        self._cube_occluded_since_s = None
        self._reset_approach_tracking()
        self.state = PlannerState.GO_TO_APPROACH
        self._motion.reset()
        return self._emit(pure_straight(-self._cfg.recover_speed_mps), now_s)

    def _apply_carry_pivot(
        self,
        own: Pose2D,
        cmd: VelocityCmd,
        inputs: CycleInputs,
    ) -> CycleOutput:
        self._strafe_started_s = None
        if self._pivot_started_s is None:
            self._pivot_started_s = inputs.now_s
        if inputs.now_s - self._pivot_started_s >= CUBE_PIVOT_MAX_S:
            return self._start_recover(own, inputs.now_s)
        self.state = PlannerState.PIVOT_ALIGN
        self._carry_phase = CarryPhase.PIVOT
        return self._emit(cmd, inputs.now_s)

    def _apply_carry_decision(
        self,
        dec: CarryDecision,
        *,
        own: Pose2D,
        cube: CubeObservation,
        inputs: CycleInputs,
    ) -> CycleOutput:
        phase = dec.phase
        cmd = dec.cmd
        if phase == CarryPhase.SEAT:
            if self._seat_started_s is None:
                self._seat_started_s = inputs.now_s
            self._carry_phase = CarryPhase.SEAT
            self.state = PlannerState.PUSH
            return self._emit(cmd, inputs.now_s)

        self._seat_started_s = None
        if phase == CarryPhase.PIVOT:
            return self._apply_carry_pivot(own, cmd, inputs)

        if phase in (CarryPhase.UNSTICK, CarryPhase.STRAFE):
            self._pivot_started_s = None
            if self._strafe_started_s is None:
                self._strafe_started_s = inputs.now_s
            if inputs.now_s - self._strafe_started_s < STRAFE_ALIGN_MAX_S:
                self.state = PlannerState.STRAFE_ALIGN
                self._carry_phase = phase
                return self._emit(cmd, inputs.now_s)
            if phase == CarryPhase.UNSTICK:
                return self._start_recover(own, inputs.now_s)
            phase = CarryPhase.PUSH
            cmd = pure_straight(self._cfg.motion.push_speed_mps)

        if self._carry_phase != CarryPhase.PUSH:
            self._push_line_start = (cube.x_m, cube.y_m)
            self._push_started_s = inputs.now_s
        if self._push_started_s is None:
            self._push_started_s = inputs.now_s
        self._pivot_started_s = None
        self._strafe_started_s = None
        self._carry_phase = phase
        self.state = PlannerState.PUSH
        is_initial_engage = inputs.now_s - self._push_started_s <= FRONT_CAM_ENGAGE_MAX_S
        if is_initial_engage and inputs.front_cube is not None:
            vy_mps = compute_front_alignment_vy(inputs.front_cube)
            if vy_mps != 0.0:
                cmd = VelocityCmd(cmd.vx_mps, vy_mps, cmd.wz_radps)
        return self._emit(cmd, inputs.now_s)

    def _handle_occluded_push(
        self,
        own: Pose2D,
        goal_xy: Point2D,
        inputs: CycleInputs,
    ) -> CycleOutput:
        now_s = inputs.now_s
        goal_dx_m = goal_xy[0] - own.x_m
        goal_dy_m = goal_xy[1] - own.y_m
        goal_dist_m = math.hypot(goal_dx_m, goal_dy_m)
        desired_rad = math.atan2(goal_dy_m, goal_dx_m)
        heading_err_rad = wrap_angle(desired_rad - own.theta_rad)
        occluded_reach_m = self._cfg.pre_zone_arrival_m + self._cfg.recover_backup_m
        is_front_visible = inputs.front_cube is not None and inputs.front_cube.is_visible
        is_aligned_near_prezone = (
            not is_front_visible
            and goal_dist_m <= occluded_reach_m + PUSH_OCCLUDED_ALIGNED_REACH_PAD_M
            and abs(heading_err_rad) <= DEFAULT_DELIVER_ALIGN_TOL_RAD
        )
        if goal_dist_m <= occluded_reach_m or is_aligned_near_prezone:
            self.state = PlannerState.REQUEST_ZONE
            return self._emit(ZERO_VELOCITY_CMD, now_s, want_zone=True)

        if is_front_visible:
            if self._front_occluded_since_s is None:
                self._front_occluded_since_s = now_s
            if now_s - self._front_occluded_since_s > FRONT_CAM_OCCLUDED_PUSH_MAX_S:
                self._front_occluded_since_s = None
                return self._start_recover(own, now_s, reason="front_occluded_timeout")
            self._cube_occluded_since_s = None
            vy_mps = compute_front_alignment_vy(inputs.front_cube)
            self.state = PlannerState.PUSH
            return self._emit(
                VelocityCmd(self._cfg.motion.push_speed_mps, vy_mps, 0.0),
                now_s,
            )

        self._front_occluded_since_s = None
        if self._cube_occluded_since_s is None:
            self._cube_occluded_since_s = now_s
        if now_s - self._cube_occluded_since_s > self._cfg.scoop_occlusion_grace_s:
            return self._start_recover(own, now_s, reason="push_occluded")

        wz_radps = (
            clamp(
                heading_err_rad * DELIVER_DOORWAY_YAW_KP_PER_S,
                -DEFAULT_DELIVER_TURN_RADPS,
                DEFAULT_DELIVER_TURN_RADPS,
            )
            if abs(heading_err_rad) > DELIVER_DOORWAY_YAW_DEADBAND_RAD
            else 0.0
        )
        return self._emit(
            VelocityCmd(self._cfg.motion.push_speed_mps, 0.0, wz_radps),
            now_s,
        )

    def _step_request_zone(
        self,
        world: WorldModel,
        own: Pose2D,
        inputs: CycleInputs,
    ) -> CycleOutput:
        allow_zone_reid = self._last_cube_xy is not None and self._last_cube_xy[0] >= PRE_ZONE_X_M
        cube = find_tracked_cube(
            world.all_cubes(inputs.now_s),
            target_id=self.target_cube_id,
            target_color=self._cfg.mission.target_color,
            last_xy=self._last_cube_xy,
            allow_in_zone=allow_zone_reid,
        )
        if cube is None:
            if self._cube_occluded_since_s is None:
                self._cube_occluded_since_s = inputs.now_s
            if inputs.now_s - self._cube_occluded_since_s > self._cfg.scoop_occlusion_grace_s:
                return self._start_recover(own, inputs.now_s)
        else:
            self._cube_occluded_since_s = None
            max_ahead_m = (
                SEAT_CAPTURE_MAX_AHEAD_M
                if self._is_doorway_handoff_cube((cube.x_m, cube.y_m))
                else None
            )
            in_scoop = (
                is_cube_in_scoop(own, (cube.x_m, cube.y_m), max_ahead_m=max_ahead_m)
                if max_ahead_m is not None
                else is_cube_in_scoop(own, (cube.x_m, cube.y_m))
            )
            if not in_scoop:
                return self._start_recover(own, inputs.now_s)

        target_slot = inputs.delivery_slot_xy or self._cfg.default_delivery_slot
        if inputs.zone_granted and inputs.zone_ready:
            self._delivery_slot = target_slot
            self._push_line_start = (cube.x_m, cube.y_m) if cube is not None else (own.x_m, own.y_m)
            self._deliver_cube_confirmed = False
            self._deliver_saw_cube_in_scoop = cube is not None
            self._deliver_phase = DeliverPhase.ALIGN_AND_APPROACH
            self._deliver_commit_started_s = None
            self._deliver_commit_best_x_m = None
            self._deliver_commit_progress_s = None
            self._deliver_blind_push_until_s = None
            self._cube_occluded_since_s = None
            self.state = PlannerState.DELIVER
            return self._step_deliver(world, own, inputs)

        arena = self._cfg.mission.planner.arena
        min_safe_y_m, max_safe_y_m = _notch_safe_y_bounds(arena)
        entry_target_y_m = clamp(target_slot[1], min_safe_y_m, max_safe_y_m)
        desired_rad = math.atan2(entry_target_y_m - own.y_m, target_slot[0] - own.x_m)
        err_rad = wrap_angle(desired_rad - own.theta_rad)
        if abs(err_rad) > self._cfg.deliver_align_tol_rad and not is_scoop_in_protected_zone(
            own,
            config=arena,
        ):
            return self._emit(
                pure_turn(err_rad, DEFAULT_DELIVER_TURN_RADPS),
                inputs.now_s,
                want_zone=False,
            )

        min_entry_y_m = arena.zone_entry_min_y_m + DELIVER_ENTRY_Y_INSET_M
        max_entry_y_m = arena.zone_entry_max_y_m - DELIVER_ENTRY_Y_INSET_M
        is_at_entry_edge = (
            own.x_m >= PRE_ZONE_X_M - self._cfg.pre_zone_arrival_m
            and arena.zone_min_y_m <= own.y_m <= arena.zone_max_y_m
            and (own.y_m < min_entry_y_m or own.y_m > max_entry_y_m)
        )
        if is_at_entry_edge:
            center_cmd = self._safe_strafe_toward_y(own, entry_target_y_m)
            if center_cmd is not None:
                return self._emit(center_cmd, inputs.now_s, want_zone=False)

        return self._emit(ZERO_VELOCITY_CMD, inputs.now_s, want_zone=True)

    def _handle_missing_pose_committed_deliver(
        self,
        last_pose: Pose2D,
        now_s: float,
    ) -> CycleOutput:
        """Continues bounded straight push on pose loss during COMMITTED_PUSH."""
        max_robot_x_m = self._effective_deliver_max_robot_x_m(self._delivery_slot)
        if self._deliver_blind_push_until_s is None:
            rem_m = max(0.0, max_robot_x_m - last_pose.x_m)
            speed_mps = max(self._cfg.motion.push_speed_mps, POINT_EPSILON_M)
            blind_dur_s = min(DELIVER_BLIND_POSE_MAX_S, rem_m / speed_mps)
            self._deliver_blind_push_until_s = now_s + blind_dur_s
            LOGGER.info(
                "Pose lost during COMMITTED_PUSH at x=%.3fm; blind push for %.2fs.",
                last_pose.x_m,
                blind_dur_s,
            )

        if now_s < self._deliver_blind_push_until_s:
            return self._emit(
                pure_straight(self._cfg.motion.push_speed_mps),
                now_s,
                want_zone=True,
            )

        self._deliver_cube_confirmed = False
        self._deliver_phase = DeliverPhase.ALIGN_AND_APPROACH
        self._deliver_blind_push_until_s = None
        return self._enter_pose_stop_fallback(now_s)

    def _should_enter_deliver_commit(self, own: Pose2D) -> bool:
        """Returns True when aligned at the doorway throat with a confirmed cube."""
        if not self._deliver_saw_cube_in_scoop:
            return False
        if not self._is_in_doorway_throat(own):
            return False
        if abs(wrap_angle(own.theta_rad)) > DELIVER_COMMIT_HEADING_TOL_RAD:
            return False
        arena = self._cfg.mission.planner.arena
        min_y_m, max_y_m = doorway_y_bounds_at_x(own.x_m, arena)
        return min_y_m <= own.y_m <= max_y_m

    def _check_deliver_commit_guards(
        self,
        own: Pose2D,
        now_s: float,
        *,
        is_cube_occluded: bool,
    ) -> str | None:
        """Returns a LEAVE reason when blind COMMITTED_PUSH times out or stalls."""
        if not is_cube_occluded:
            self._deliver_commit_started_s = now_s
            self._deliver_commit_best_x_m = own.x_m
            self._deliver_commit_progress_s = now_s
            return None
        if self._deliver_commit_started_s is None:
            self._deliver_commit_started_s = now_s
        if (now_s - self._deliver_commit_started_s) >= DELIVER_COMMIT_MAX_S:
            return "commit_timeout"
        arena = self._cfg.mission.planner.arena
        doorway_center_y_m = (arena.zone_min_y_m + arena.zone_max_y_m) / 2.0
        is_centering_y = abs(own.y_m - doorway_center_y_m) > DELIVER_ENTRY_Y_INSET_M
        if self._deliver_commit_best_x_m is None or self._deliver_commit_progress_s is None:
            self._deliver_commit_best_x_m = own.x_m
            self._deliver_commit_progress_s = now_s
            return None
        if is_centering_y or own.x_m >= self._deliver_commit_best_x_m + DELIVER_COMMIT_STALL_MIN_DX_M:
            self._deliver_commit_best_x_m = max(self._deliver_commit_best_x_m, own.x_m)
            self._deliver_commit_progress_s = now_s
            return None
        if (now_s - self._deliver_commit_progress_s) >= DELIVER_COMMIT_STALL_S:
            return "commit_stall"
        return None

    def _step_deliver(self, world: WorldModel, own: Pose2D, inputs: CycleInputs) -> CycleOutput:
        slot = self._delivery_slot
        self._path = ((own.x_m, own.y_m), slot)
        self._approach_pose = Pose2D(slot[0], slot[1], 0.0)
        cubes = world.all_cubes(inputs.now_s)
        cube = find_tracked_cube(
            cubes,
            target_id=self.target_cube_id,
            target_color=self._cfg.mission.target_color,
            last_xy=self._last_cube_xy,
            allow_in_zone=True,
        )
        commit_x_m = max(ZONE_GREEN_LINE_X_M + DELIVER_ZONE_COMMIT_DEPTH_M, slot[0])
        is_committed_push = self._deliver_phase == DeliverPhase.COMMITTED_PUSH
        if cube is not None:
            self._cube_occluded_since_s = None
            self.target_cube_id = cube.cube_id
            self._last_cube_xy = (cube.x_m, cube.y_m)
            if is_cube_in_delivery_zone((cube.x_m, cube.y_m)) and cube.x_m >= commit_x_m:
                self._deliver_cube_confirmed = True
                return self._enter_leave(
                    own,
                    inputs,
                    world=world,
                    cube=cube,
                    reason="cube_committed",
                )
            if not is_committed_push:
                is_in_deliver_box = is_cube_in_scoop(
                    own,
                    (cube.x_m, cube.y_m),
                    max_ahead_m=SEAT_CAPTURE_MAX_AHEAD_M,
                )
                if not is_in_deliver_box:
                    # Never keep a sticky scoop flag after a visible slip (handoff 3 §2.3).
                    self._deliver_cube_confirmed = False
                    self._deliver_saw_cube_in_scoop = False
                    return self._start_recover(own, inputs.now_s)
                self._deliver_saw_cube_in_scoop = True
        elif not is_committed_push:
            if inputs.front_cube is not None and inputs.front_cube.is_visible:
                # Onboard front camera still sees the target cube inside the scoop.
                self._cube_occluded_since_s = None
                self._deliver_saw_cube_in_scoop = True
            else:
                if self._cube_occluded_since_s is None:
                    self._cube_occluded_since_s = inputs.now_s
                max_robot_x_m = self._effective_deliver_max_robot_x_m(slot)
                is_occlusion_timed_out = (
                    inputs.now_s - self._cube_occluded_since_s > DEFAULT_DELIVER_OCCLUSION_TIMEOUT_S
                    and own.x_m < max_robot_x_m
                )
                if is_occlusion_timed_out:
                    zone_cube = self._find_delivered_zone_cube(
                        cubes,
                        slot=slot,
                        commit_x_m=commit_x_m,
                    )
                    if zone_cube is not None:
                        self._deliver_cube_confirmed = True
                        self.target_cube_id = zone_cube.cube_id
                        self._last_cube_xy = (zone_cube.x_m, zone_cube.y_m)
                        return self._enter_leave(
                            own,
                            inputs,
                            world=world,
                            cube=zone_cube,
                            reason="zone_reid",
                        )
                    LOGGER.warning(
                        "DELIVER -> RECOVER (occluded): own_x=%.3fm cube_id=%d",
                        own.x_m,
                        self.target_cube_id,
                    )
                    self._deliver_cube_confirmed = False
                    out = self._start_recover(own, inputs.now_s)
                    return CycleOutput(
                        state=out.state,
                        cmd=out.cmd,
                        plan=out.plan,
                        want_zone=False,
                        release_zone=True,
                    )

        if not is_committed_push and self._should_enter_deliver_commit(own):
            self._deliver_phase = DeliverPhase.COMMITTED_PUSH
            self._deliver_commit_started_s = inputs.now_s
            self._deliver_commit_best_x_m = own.x_m
            self._deliver_commit_progress_s = inputs.now_s
            self._cube_occluded_since_s = None
            is_committed_push = True
            LOGGER.info(
                "DELIVER entered COMMITTED_PUSH: own=(%.2f, %.2f) theta=%.1fdeg cube_id=%d",
                own.x_m,
                own.y_m,
                math.degrees(own.theta_rad),
                self.target_cube_id,
            )

        if is_committed_push:
            is_front_visible = inputs.front_cube is not None and inputs.front_cube.is_visible
            guard_reason = self._check_deliver_commit_guards(
                own,
                inputs.now_s,
                is_cube_occluded=(cube is None and not is_front_visible),
            )
            if guard_reason is not None:
                arena_cfg = self._cfg.mission.planner.arena
                self._deliver_cube_confirmed = (
                    self._deliver_saw_cube_in_scoop and own.x_m >= arena_cfg.width_m
                )
                return self._enter_leave(
                    own,
                    inputs,
                    world=world,
                    cube=cube,
                    reason=guard_reason,
                )

        max_robot_x_m = self._effective_deliver_max_robot_x_m(slot)
        if own.x_m >= max_robot_x_m:
            arena_cfg = self._cfg.mission.planner.arena
            is_cube_short = cube is not None and cube.x_m < arena_cfg.zone_green_line_x_m
            self._deliver_cube_confirmed = (
                self._deliver_saw_cube_in_scoop and not is_cube_short
            )
            return self._enter_leave(
                own,
                inputs,
                world=world,
                cube=cube,
                reason="robot_max_x",
            )

        return self._step_deliver_motion(
            world,
            own,
            inputs,
            cube=cube,
            slot=slot,
        )

    def _step_deliver_motion(
        self,
        world: WorldModel,
        own: Pose2D,
        inputs: CycleInputs,
        *,
        cube: CubeObservation | None,
        slot: Point2D,
    ) -> CycleOutput:
        arena = self._cfg.mission.planner.arena
        min_safe_y_m, max_safe_y_m = _notch_safe_y_bounds(arena)
        entry_target_y_m = clamp(slot[1], min_safe_y_m, max_safe_y_m)
        guide_slot = (slot[0], entry_target_y_m)
        desired_rad = math.atan2(guide_slot[1] - own.y_m, guide_slot[0] - own.x_m)
        err_rad = wrap_angle(desired_rad - own.theta_rad)
        if own.x_m >= DELIVER_NO_TURN_X_M and is_scoop_in_protected_zone(own, config=arena):
            return self._step_deliver_protected_motion(
                world,
                own,
                inputs,
                cube=cube,
                guide_slot=guide_slot,
                err_rad=err_rad,
            )

        bypass = self._bypass_red_cube(
            own,
            guide_slot,
            red_xy=tuple(
                (c.x_m, c.y_m)
                for c in world.cubes_by_color(CubeColor.RED, inputs.now_s)
                if not is_cube_in_delivery_zone((c.x_m, c.y_m))
            ),
            now_s=inputs.now_s,
            want_zone=True,
        )
        if bypass is not None:
            return bypass

        if abs(err_rad) > self._cfg.deliver_align_tol_rad:
            return self._emit(
                pure_turn(err_rad, DEFAULT_DELIVER_TURN_RADPS),
                inputs.now_s,
                want_zone=True,
            )

        if self._is_in_doorway_throat(own):
            return self._emit_throat_entry_cmd(own, inputs, guide_slot=guide_slot)

        if cube is not None:
            res = compute_cube_guided_push(
                own,
                (cube.x_m, cube.y_m),
                guide_slot,
                line_start_xy=self._push_line_start,
                config=self._cfg.motion,
            )
            if not res.should_abort:
                return self._emit(res.cmd, inputs.now_s, want_zone=True)

        return self._emit(
            pure_straight(self._cfg.motion.push_speed_mps),
            inputs.now_s,
            want_zone=True,
        )

    def _step_deliver_protected_motion(
        self,
        world: WorldModel,
        own: Pose2D,
        inputs: CycleInputs,
        *,
        cube: CubeObservation | None,
        guide_slot: Point2D,
        err_rad: float,
    ) -> CycleOutput:
        heading_err_rad = abs(wrap_angle(own.theta_rad))
        is_outside_corridor_y = not (ZONE_MIN_Y_M <= own.y_m <= ZONE_MAX_Y_M)
        is_severely_misaligned = heading_err_rad > DELIVER_ABORT_HEADING_ERR_RAD or (
            is_outside_corridor_y and abs(err_rad) > DELIVER_ABORT_HEADING_ERR_RAD
        )
        if is_severely_misaligned:
            self._deliver_cube_confirmed = False
            return self._enter_leave(
                own,
                inputs,
                world=world,
                cube=cube,
                reason="heading_abort",
            )
        return self._emit_doorway_glide(own, inputs, guide_slot=guide_slot, allow_turn=False)

    def _emit_doorway_glide(
        self,
        own: Pose2D,
        inputs: CycleInputs,
        *,
        guide_slot: Point2D,
        allow_turn: bool,
    ) -> CycleOutput:
        arena = self._cfg.mission.planner.arena
        cmd = self._doorway_glide_cmd(own, allow_turn=allow_turn)
        if guard_arena_footprint(cmd, own, config=arena) == ZERO_VELOCITY_CMD:
            recenter_cmd = self._deliver_entry_recenter_cmd(own, guide_slot)
            if recenter_cmd is not None:
                return self._emit(recenter_cmd, inputs.now_s, want_zone=True)
        return self._emit(cmd, inputs.now_s, want_zone=True)

    def _safe_strafe_toward_y(
        self,
        own: Pose2D,
        target_y_m: float,
        *,
        hold_vx_mps: float = DELIVER_CORNER_STRAFE_HOLD_VX_MPS,
    ) -> VelocityCmd | None:
        """Returns a footprint-safe lateral strafe command centering toward target_y_m."""
        arena = self._cfg.mission.planner.arena
        vy_dir = 1.0 if target_y_m >= own.y_m else -1.0
        hold_strafe = VelocityCmd(
            hold_vx_mps,
            vy_dir * self._cfg.cube_strafe_speed_mps,
            0.0,
        )
        guarded_hold = guard_arena_footprint(hold_strafe, own, config=arena)
        if guarded_hold != ZERO_VELOCITY_CMD:
            return guarded_hold

        bare_strafe = VelocityCmd(0.0, vy_dir * self._cfg.cube_strafe_speed_mps, 0.0)
        guarded_bare = guard_arena_footprint(bare_strafe, own, config=arena)
        if guarded_bare != ZERO_VELOCITY_CMD:
            return guarded_bare
        return None

    def _emit_throat_entry_cmd(
        self,
        own: Pose2D,
        inputs: CycleInputs,
        *,
        guide_slot: Point2D,
    ) -> CycleOutput:
        """Squares up before the no-rotate threshold, then glides through the doorway."""
        arena = self._cfg.mission.planner.arena
        heading_err_rad = wrap_angle(-own.theta_rad)
        front_x_m = own.x_m + arena.geometry.scoop_tip_x_m * math.cos(own.theta_rad)
        hard_stop_x_m = (
            arena.zone_green_line_x_m - ZONE_NO_ROTATE_MARGIN_M - DELIVER_DOORWAY_HARD_STOP_SPAN_M
        )
        if (
            front_x_m >= hard_stop_x_m
            and not is_scoop_in_protected_zone(own, config=arena)
            and abs(heading_err_rad) > DELIVER_DOORWAY_HARD_ALIGN_RAD
        ):
            return self._emit(
                pure_turn(heading_err_rad, DEFAULT_DELIVER_TURN_RADPS),
                inputs.now_s,
                want_zone=True,
            )
        return self._emit_doorway_glide(own, inputs, guide_slot=guide_slot, allow_turn=True)

    def _is_doorway_handoff_cube(self, cube_xy: Point2D) -> bool:
        """Returns True when a cube is already at/inside the flared doorway funnel."""
        arena = self._cfg.mission.planner.arena
        handoff_x_m = arena.width_m - arena.safe_margin_m - arena.border_stop_m
        min_y_m, max_y_m = doorway_y_bounds_at_x(cube_xy[0], arena)
        return cube_xy[0] >= handoff_x_m and min_y_m <= cube_xy[1] <= max_y_m

    def _effective_deliver_max_robot_x_m(self, slot: Point2D) -> float:
        """Returns the geometry-aware x limit that still pushes the cube to ``slot``."""
        arena = self._cfg.mission.planner.arena
        needed_x_m = slot[0] - arena.geometry.contact_x_m + DELIVER_PUSH_OVERTRAVEL_M
        lookahead_push_m = self._cfg.motion.push_speed_mps * (
            FOOTPRINT_LOOKAHEAD_S + CAMERA_PIPELINE_LATENCY_S
        )
        backstop_limit_m = (
            ZONE_NOTCH_BACKSTOP_X_M
            - arena.geometry.scoop_tip_x_m
            - arena.border_stop_m
            - lookahead_push_m
            - DELIVER_BACKSTOP_CLEARANCE_M
        )
        return min(
            backstop_limit_m,
            max(self._cfg.deliver_max_robot_x_m, needed_x_m),
        )

    def _is_in_doorway_throat(self, own: Pose2D) -> bool:
        """Returns True once the scoop tip enters the pre-alignment window before the zone."""
        arena = self._cfg.mission.planner.arena
        front_x_m = own.x_m + arena.geometry.scoop_tip_x_m * math.cos(own.theta_rad)
        no_rotate_x_m = arena.zone_green_line_x_m - ZONE_NO_ROTATE_MARGIN_M
        border_approach_x_m = (
            arena.width_m
            - arena.border_stop_m
            - self._cfg.motion.push_speed_mps * FOOTPRINT_LOOKAHEAD_S
        )
        prealign_x_m = min(no_rotate_x_m, border_approach_x_m) - DELIVER_DOORWAY_PREALIGN_SPAN_M
        return front_x_m >= prealign_x_m

    def _doorway_glide_cmd(self, own: Pose2D, *, allow_turn: bool) -> VelocityCmd:
        """Pushes forward while smoothly aligning heading and center y to the notch."""
        arena = self._cfg.mission.planner.arena
        doorway_center_y_m = (arena.zone_min_y_m + arena.zone_max_y_m) / 2.0
        dy_err_m = doorway_center_y_m - own.y_m
        vy_mps = (
            clamp(
                dy_err_m * DELIVER_DOORWAY_VY_GAIN_PER_S,
                -self._cfg.cube_strafe_speed_mps,
                self._cfg.cube_strafe_speed_mps,
            )
            if abs(dy_err_m) > DELIVER_DOORWAY_Y_DEADBAND_M
            else 0.0
        )
        wz_radps = 0.0
        if allow_turn and not is_scoop_in_protected_zone(own, config=arena):
            heading_err_rad = wrap_angle(-own.theta_rad)
            if abs(heading_err_rad) > DELIVER_DOORWAY_YAW_DEADBAND_RAD:
                wz_radps = clamp(
                    heading_err_rad * DELIVER_DOORWAY_YAW_KP_PER_S,
                    -DEFAULT_DELIVER_TURN_RADPS,
                    DEFAULT_DELIVER_TURN_RADPS,
                )
        return VelocityCmd(self._cfg.motion.push_speed_mps, vy_mps, wz_radps)

    def _deliver_entry_recenter_cmd(
        self,
        own: Pose2D,
        slot: Point2D,
    ) -> VelocityCmd | None:
        """Aligns heading and centers robot inside [zone_min_y_m, zone_max_y_m]."""
        if not self._is_in_doorway_throat(own):
            return None

        arena = self._cfg.mission.planner.arena
        heading_err_rad = wrap_angle(-own.theta_rad)
        is_turn_needed = abs(
            heading_err_rad
        ) > DELIVER_DOORWAY_ALIGN_TOL_RAD and not is_scoop_in_protected_zone(own, config=arena)
        if is_turn_needed:
            turn_cmd = pure_turn(heading_err_rad, DEFAULT_DELIVER_TURN_RADPS)
            guarded_turn = guard_arena_footprint(turn_cmd, own, config=arena)
            if abs(guarded_turn.wz_radps) > POINT_EPSILON_M:
                return guarded_turn

        cos_t = math.cos(own.theta_rad)
        sin_t = math.sin(own.theta_rad)
        pts = robot_footprint_points(own, geometry=arena.geometry)
        front_ys = [py for px, py in pts if (px - own.x_m) * cos_t + (py - own.y_m) * sin_t >= 0.0]
        doorway_center_y_m = (arena.zone_min_y_m + arena.zone_max_y_m) / 2.0
        front_mid_y_m = (min(front_ys) + max(front_ys)) / 2.0
        desired_robot_y_m = own.y_m + (doorway_center_y_m - front_mid_y_m)
        return self._safe_strafe_toward_y(own, desired_robot_y_m)

    def _enter_leave(
        self,
        own: Pose2D,
        inputs: CycleInputs,
        *,
        world: WorldModel,
        cube: CubeObservation | None,
        reason: str,
    ) -> CycleOutput:
        cube_label = f"{cube.x_m:.3f}m" if cube is not None else "none"
        LOGGER.info(
            "DELIVER -> LEAVE (%s): own_x=%.3fm cube_x=%s",
            reason,
            own.x_m,
            cube_label,
        )
        self.state = PlannerState.LEAVE
        self._leave_started_s = inputs.now_s
        self._deliver_phase = DeliverPhase.ALIGN_AND_APPROACH
        self._deliver_commit_started_s = None
        self._deliver_commit_best_x_m = None
        self._deliver_commit_progress_s = None
        self._deliver_blind_push_until_s = None
        return self._step_leave(world, own, inputs)

    def _step_leave(self, world: WorldModel, own: Pose2D, inputs: CycleInputs) -> CycleOutput:
        if self._leave_started_s is None:
            self._leave_started_s = inputs.now_s
        is_clear = own.x_m <= self._cfg.leave_clear_x_m and not world.is_own_in_zone(inputs.now_s)
        is_timed_out = (inputs.now_s - self._leave_started_s) >= self._cfg.leave_max_s
        if is_clear or is_timed_out:
            delivered = self._verify_delivery(world, own, inputs.now_s)
            color = self._cfg.mission.target_color if delivered else None
            if delivered:
                self.delivered_count += 1
            self._recover_retries.pop(self.target_cube_id, None)
            self._line_escape_counts.pop(self.target_cube_id, None)
            self._last_target_release_reason = "delivered" if delivered else "leave_unconfirmed"
            self.reset()
            return self._emit(
                ZERO_VELOCITY_CMD,
                inputs.now_s,
                release_zone=True,
                delivered_color=color,
            )

        if inputs.now_s - self._leave_started_s < self._cfg.leave_settle_s:
            return self._emit(ZERO_VELOCITY_CMD, inputs.now_s, want_zone=True)

        red_xy = tuple(
            (c.x_m, c.y_m)
            for c in world.cubes_by_color(CubeColor.RED, inputs.now_s)
            if not is_cube_in_delivery_zone((c.x_m, c.y_m))
        )
        return self._emit(
            self._leave_cmd(own, red_xy),
            inputs.now_s,
            want_zone=True,
        )

    def _leave_cmd(self, own: Pose2D, red_xy: tuple[Point2D, ...]) -> VelocityCmd:
        """Backs out of the zone, sliding sideways if the body would hit a red cube.

        LEAVE skips the obstacle guard so that nothing can hold the robot inside the zone, hence
        the red check here only applies once the scoop is out and never stops the robot.
        """
        arena_cfg = self._cfg.mission.planner.arena
        reverse_cmd = pure_straight(-self._cfg.leave_speed_mps)
        if not red_xy or is_scoop_in_protected_zone(own, config=arena_cfg):
            return reverse_cmd
        guarded_cmd = guard_red_footprint(
            reverse_cmd,
            own,
            red_cubes_xy=red_xy,
            geometry=arena_cfg.geometry,
        )
        if guarded_cmd == reverse_cmd:
            return reverse_cmd
        side_cmd = red_retreat_cmd(
            own,
            red_cubes_xy=red_xy,
            speed_mps=self._cfg.cube_strafe_speed_mps,
            config=arena_cfg,
        )
        return side_cmd if side_cmd.vy_mps != 0.0 else reverse_cmd

    def _step_recover(
        self,
        world: WorldModel,
        own: Pose2D,
        inputs: CycleInputs,
    ) -> CycleOutput:
        if self._recover_start_xy is None:
            self._recover_start_xy = (own.x_m, own.y_m)
        if self._recover_started_s is None:
            self._recover_started_s = inputs.now_s
        backed_m = math.hypot(
            own.x_m - self._recover_start_xy[0],
            own.y_m - self._recover_start_xy[1],
        )
        is_timed_out = (inputs.now_s - self._recover_started_s) >= self._cfg.recover_timeout_s
        arena = self._cfg.mission.planner.arena
        is_outside_safe = not is_point_in_safe_arena(
            (own.x_m, own.y_m),
            allow_zone_notch=own.x_m > arena.width_m - arena.safe_margin_m,
            config=arena,
        )
        is_done = backed_m >= self._cfg.recover_backup_m or is_timed_out or is_outside_safe
        if is_done:
            self._recover_start_xy = None
            self._recover_started_s = None
            # A failed capture next to the border fails again the same way: drag the cube off it.
            if self._start_border_drag(world, self.target_cube_id, now_s=inputs.now_s):
                return self._step_border_drag(world, own, inputs)
            retries = self._recover_retries.get(self.target_cube_id, 0) + 1
            self._recover_retries[self.target_cube_id] = retries
            if retries >= self._cfg.max_recover_retries:
                self._exclude_target(
                    inputs.now_s,
                    reason="recover_exhausted",
                    is_retryable=True,
                )
            else:
                self._just_recovered = True
                self._cube_occluded_since_s = None
                self._approach_pose = None
                self._approach_plan_cube_xy = None
                self._path = ()
                self._reset_approach_tracking()
                self.state = PlannerState.GO_TO_APPROACH
            return self._emit(ZERO_VELOCITY_CMD, inputs.now_s)

        return self._emit(pure_straight(-self._cfg.recover_speed_mps), inputs.now_s)

    def _start_line_escape(self, own: Pose2D | None, inputs: CycleInputs) -> None:
        self._line_started_s = inputs.now_s
        self._line_backup_started_s = None
        self._line_white_since_s = None
        self._line_turn_started_s = None
        reference_cmd = self._last_drive_cmd
        if inputs.last_applied_cmd is not None:
            # Filters may have reversed the planner command; trust what the HAL applied.
            reference_cmd = inputs.last_applied_cmd
        self._line_escape_cmd = self._compute_line_escape_cmd(own, reference_cmd)
        if own is not None:
            to_center = math.atan2(
                ARENA_CENTER_Y_M - own.y_m,
                ARENA_CENTER_X_M - own.x_m,
            )
            self._line_turn_dir = 1.0 if wrap_angle(to_center - own.theta_rad) >= 0.0 else -1.0
        self._motion.reset()

    def _resume_same_target_approach(self) -> None:
        """Clears transient path/carry state while retaining target_cube_id."""
        self._just_recovered = True
        self._cube_occluded_since_s = None
        self._front_occluded_since_s = None
        self._approach_pose = None
        self._approach_plan_cube_xy = None
        self._path = ()
        self._seat_started_s = None
        self._strafe_started_s = None
        self._pivot_started_s = None
        self._carry_phase = CarryPhase.PUSH
        self._approach_blocked_since_s = None
        self._reset_approach_tracking()
        self.state = PlannerState.GO_TO_APPROACH

    def _finish_line_escape(self, own: Pose2D | None, inputs: CycleInputs) -> CycleOutput:
        self._line_started_s = None
        self._line_backup_started_s = None
        self._line_white_since_s = None
        self._line_turn_started_s = None
        if self.state == PlannerState.LEAVE:
            if own is None:
                self.state = PlannerState.STOPPED
            return self._emit(ZERO_VELOCITY_CMD, inputs.now_s)

        is_close_approach = (
            own is not None
            and self._approach_pose is not None
            and math.hypot(
                self._approach_pose.x_m - own.x_m,
                self._approach_pose.y_m - own.y_m,
            )
            <= APPROACH_CLOSE_CAPTURE_DIST_M
        )
        is_committed_target = self.target_cube_id > 0 and (
            self.state
            in (
                PlannerState.PUSH,
                PlannerState.STRAFE_ALIGN,
                PlannerState.PIVOT_ALIGN,
                PlannerState.RECOVER,
            )
            or is_close_approach
        )
        if own is not None and is_committed_target:
            escapes = self._line_escape_counts.get(self.target_cube_id, 0) + 1
            self._line_escape_counts[self.target_cube_id] = escapes
            if escapes < MAX_LINE_ESCAPES_PER_TARGET:
                self._resume_same_target_approach()
                return self._emit(ZERO_VELOCITY_CMD, inputs.now_s)
            self._exclude_target(inputs.now_s, reason="line_escape_limit")
            return self._emit(ZERO_VELOCITY_CMD, inputs.now_s)

        if self.target_cube_id > 0:
            self._last_target_release_reason = "line_escape"
        self.reset()
        if own is None:
            self.state = PlannerState.STOPPED
        return self._emit(ZERO_VELOCITY_CMD, inputs.now_s)

    def _step_line_escape(self, own: Pose2D | None, inputs: CycleInputs) -> CycleOutput:
        if self._line_started_s is None:
            self._start_line_escape(own, inputs)

        assert self._line_started_s is not None
        stop_elapsed_s = inputs.now_s - self._line_started_s
        if stop_elapsed_s < self._cfg.line_stop_s:
            return self._emit(
                ZERO_VELOCITY_CMD,
                inputs.now_s,
                override_state=PlannerState.RECOVER,
            )

        if self._line_turn_started_s is not None and inputs.line_detected:
            # Re-hitting black tape during the recovery turn must brake and retreat immediately.
            self._start_line_escape(own, inputs)
            return self._emit(
                ZERO_VELOCITY_CMD,
                inputs.now_s,
                override_state=PlannerState.RECOVER,
            )

        if self._line_turn_started_s is None:
            backup_out = self._step_line_backup(inputs)
            if backup_out is not None:
                return backup_out
            if self._line_escape_fault:
                return self._emit(ZERO_VELOCITY_CMD, inputs.now_s)
            self._line_turn_started_s = inputs.now_s

        if inputs.now_s - self._line_turn_started_s < self._cfg.line_turn_s:
            return self._emit(
                pure_turn(self._line_turn_dir, DEFAULT_STAR_TURN_RADPS),
                inputs.now_s,
                override_state=PlannerState.RECOVER,
                allow_line_escape=False,
            )

        return self._finish_line_escape(own, inputs)

    def _step_line_backup(self, inputs: CycleInputs) -> CycleOutput | None:
        if self._line_backup_started_s is None:
            self._line_backup_started_s = inputs.now_s
        if inputs.line_detected:
            self._line_white_since_s = None
        elif self._line_white_since_s is None:
            self._line_white_since_s = inputs.now_s

        has_cleared_white = (
            self._line_white_since_s is not None
            and (inputs.now_s - self._line_white_since_s) >= self._cfg.line_backup_s
        )
        has_hit_backup_cap = (
            inputs.now_s - self._line_backup_started_s
        ) >= self._cfg.line_backup_max_s
        if has_hit_backup_cap and inputs.line_detected:
            LOGGER.error("Line escape backup timed out still on black tape; stopping.")
            self._line_started_s = None
            self._line_backup_started_s = None
            self._line_white_since_s = None
            self._line_turn_started_s = None
            self._line_escape_fault = True
            self.state = PlannerState.STOPPED
            return None

        if not (has_cleared_white or has_hit_backup_cap):
            return self._emit(
                self._line_escape_cmd,
                inputs.now_s,
                override_state=PlannerState.RECOVER,
                allow_line_escape=True,
            )
        return None

    def _compute_line_escape_cmd(
        self,
        own: Pose2D | None,
        reference_cmd: VelocityCmd,
    ) -> VelocityCmd:
        """Selects a linear escape vector away from the black border tape."""
        spd = self._cfg.line_escape_speed_mps
        if own is None:
            return self._opposite_escape_cmd(reference_cmd)

        arena = self._cfg.mission.planner.arena
        ix, iy = _inward_escape_body_dir(own, arena)
        inward_cmd = VelocityCmd(ix * spd, iy * spd, 0.0)
        ref_norm = math.hypot(reference_cmd.vx_mps, reference_cmd.vy_mps)
        if ref_norm <= POINT_EPSILON_M:
            return inward_cmd

        ux = -reference_cmd.vx_mps / ref_norm
        uy = -reference_cmd.vy_mps / ref_norm
        undo_cmd = VelocityCmd(ux * spd, uy * spd, 0.0)
        undo_gap = min_border_gap_m(
            predict_pose_after(own, undo_cmd, HAL_LINE_ESCAPE_LOOKAHEAD_S),
            config=arena,
        )
        curr_gap = min_border_gap_m(own, config=arena)
        if undo_gap < 0.0 and undo_gap < curr_gap:
            return inward_cmd

        if (ux * ix + uy * iy) >= 0.0:
            bx = ux + LINE_INWARD_BLEND_WEIGHT * ix
            by = uy + LINE_INWARD_BLEND_WEIGHT * iy
            b_norm = math.hypot(bx, by)
            if b_norm > POINT_EPSILON_M:
                return VelocityCmd((bx / b_norm) * spd, (by / b_norm) * spd, 0.0)
        return undo_cmd

    def _opposite_escape_cmd(self, reference_cmd: VelocityCmd) -> VelocityCmd:
        """Returns a single-axis command opposite to the motion that reached the line."""
        spd = self._cfg.line_escape_speed_mps
        if abs(reference_cmd.vy_mps) > abs(reference_cmd.vx_mps):
            return VelocityCmd(0.0, -math.copysign(spd, reference_cmd.vy_mps), 0.0)
        if reference_cmd.vx_mps < 0.0:
            return pure_straight(spd)
        return pure_straight(-spd)

    def _follow_path(
        self,
        own: Pose2D,
        path: tuple[Point2D, ...],
        *,
        final_heading: float | None = None,
        allow_strafe: bool = False,
    ) -> VelocityCmd:
        if not path:
            return ZERO_VELOCITY_CMD
        target_xy = path[-1]
        for idx in range(1, len(path)):
            pt = path[idx]
            if math.hypot(pt[0] - own.x_m, pt[1] - own.y_m) > WAYPOINT_REACH_M:
                target_xy = pt
                break
        is_final = target_xy == path[-1]
        return self._motion.step(
            own,
            target_xy,
            allow_strafe_align=allow_strafe and is_final,
            final_heading_rad=final_heading if is_final else None,
        )

    def _find_delivered_zone_cube(
        self,
        cubes: tuple[CubeObservation, ...],
        *,
        slot: Point2D,
        commit_x_m: float,
    ) -> CubeObservation | None:
        ref_xy = self._last_cube_xy or slot
        for cube in cubes:
            if cube.color != self._cfg.mission.target_color:
                continue
            is_committed = is_cube_in_delivery_zone((cube.x_m, cube.y_m)) and cube.x_m >= commit_x_m
            if not is_committed:
                continue
            dist_slot_m = math.hypot(cube.x_m - slot[0], cube.y_m - slot[1])
            dist_last_m = math.hypot(cube.x_m - ref_xy[0], cube.y_m - ref_xy[1])
            is_near_target = (
                dist_slot_m <= DEFAULT_RECOVER_REID_RADIUS_M
                or dist_last_m <= DEFAULT_RECOVER_REID_RADIUS_M
            )
            if is_near_target:
                return cube
        return None

    def _verify_delivery(self, world: WorldModel, own: Pose2D, now_s: float) -> bool:
        cubes = world.all_cubes(now_s)
        cube = find_tracked_cube(
            cubes,
            target_id=self.target_cube_id,
            target_color=self._cfg.mission.target_color,
            last_xy=self._last_cube_xy,
            allow_in_zone=True,
        )
        if cube is not None:
            if is_cube_in_delivery_zone((cube.x_m, cube.y_m)):
                return True
            if is_cube_in_scoop(
                own,
                (cube.x_m, cube.y_m),
                max_ahead_m=ZONE_VERIFY_MAX_AHEAD_M,
            ):
                return False
        zone_cube = self._find_delivered_zone_cube(
            cubes,
            slot=self._delivery_slot,
            commit_x_m=ZONE_GREEN_LINE_X_M,
        )
        if zone_cube is not None:
            return True
        return self._deliver_cube_confirmed

    def _handle_blocked_approach(
        self,
        cube: CubeObservation,
        *,
        push_goal_xy: Point2D,
        red_xy: tuple[Point2D, ...],
        now_s: float,
    ) -> CycleOutput:
        if self._approach_blocked_since_s is None:
            self._approach_blocked_since_s = now_s
        blocked_s = now_s - self._approach_blocked_since_s
        if blocked_s < APPROACH_BLOCKED_DEBOUNCE_S:
            return self._emit(ZERO_VELOCITY_CMD, now_s)

        cube_xy = (cube.x_m, cube.y_m)
        is_static_ok = (
            select_omni_approach_pose(
                cube_xy,
                push_goal_xy,
                red_cubes_xy=red_xy,
                config=self._cfg.mission.planner.arena,
            )
            is not None
        )
        if is_static_ok:
            LOGGER.info(
                "Releasing cube #%d after blocked approach (%.2fs).",
                cube.cube_id,
                blocked_s,
            )
            self._last_target_release_reason = "blocked_timeout"
            self.reset()
        else:
            self._exclude_target(now_s, reason="blocked_static", is_retryable=True)
        return self._emit(ZERO_VELOCITY_CMD, now_s)

    def _reset_approach_tracking(self) -> None:
        self._approach_started_s = None
        self._approach_best_dist_m = None
        self._approach_ref_theta_rad = None
        self._approach_no_progress_s = 0.0
        self._last_approach_tick_s = None
        self._approach_blocked_since_s = None

    def _check_approach_stalled(
        self,
        dist_m: float,
        theta_rad: float,
        *,
        now_s: float,
        dt_s: float,
    ) -> bool:
        step_s = (
            dt_s
            if self._last_approach_tick_s is None
            else max(dt_s, now_s - self._last_approach_tick_s)
        )
        self._last_approach_tick_s = now_s
        has_linear_progress = (
            self._approach_best_dist_m is None
            or dist_m <= self._approach_best_dist_m - APPROACH_PROGRESS_MIN_M
        )
        has_angular_progress = (
            self._approach_ref_theta_rad is None
            or abs(wrap_angle(theta_rad - self._approach_ref_theta_rad))
            >= APPROACH_PROGRESS_MIN_RAD
        )
        if has_linear_progress or has_angular_progress:
            if has_linear_progress:
                self._approach_best_dist_m = dist_m
            if has_angular_progress:
                self._approach_ref_theta_rad = theta_rad
            self._approach_no_progress_s = 0.0
        else:
            self._approach_no_progress_s += step_s

        is_close_stalled = (
            self._approach_started_s is not None
            and now_s - self._approach_started_s >= DEFAULT_APPROACH_STALL_TIMEOUT_S
            and self._approach_no_progress_s >= DEFAULT_APPROACH_STALL_TIMEOUT_S / 2.0
            and dist_m <= 2.0 * self._cfg.motion.pos_tolerance_m
        )
        return is_close_stalled or self._approach_no_progress_s >= DEFAULT_APPROACH_STALL_TIMEOUT_S

    def _start_recover(
        self,
        own: Pose2D,
        now_s: float,
        *,
        reason: str = "recover",
    ) -> CycleOutput:
        LOGGER.info("Entering RECOVER (%s): target_cube=%d", reason, self.target_cube_id)
        self.state = PlannerState.RECOVER
        self._recover_start_xy = (own.x_m, own.y_m)
        self._recover_started_s = now_s
        self._just_recovered = False
        self._cube_occluded_since_s = None
        self._front_occluded_since_s = None
        self._motion.reset()
        return self._emit(pure_straight(-self._cfg.recover_speed_mps), now_s)

    def _exclude_target(
        self,
        now_s: float,
        *,
        reason: str = "excluded",
        is_retryable: bool = False,
    ) -> None:
        """Bans the target cube; only retryable capture failures use the short backoff."""
        if self.target_cube_id > 0:
            self._exclusions[self.target_cube_id] = CubeExclusion(
                until_s=now_s + self._next_exclusion_s(is_retryable=is_retryable),
                cube_xy=self._seen_cubes_xy.get(self.target_cube_id),
            )
            self._recover_retries.pop(self.target_cube_id, None)
            self._line_escape_counts.pop(self.target_cube_id, None)
            self._last_target_release_reason = reason
        self.reset()

    def _next_exclusion_s(self, *, is_retryable: bool) -> float:
        # Losing the camera pose or hitting the tape repeatedly is a hazard: keep the full ban.
        if not is_retryable:
            return self._cfg.exclusion_ttl_s
        count = self._exclusion_counts.get(self.target_cube_id, 0)
        self._exclusion_counts[self.target_cube_id] = count + 1
        backoff_s = self._cfg.exclusion_backoff_s
        return backoff_s[min(count, len(backoff_s) - 1)]

    def _refresh_exclusions(self, world: WorldModel, now_s: float) -> None:
        for cube in world.all_cubes(now_s):
            self._seen_cubes_xy[cube.cube_id] = (cube.x_m, cube.y_m)
        for cube_id, exclusion in tuple(self._exclusions.items()):
            if self._has_cube_moved(cube_id, exclusion):
                del self._exclusions[cube_id]
                self._exclusion_counts.pop(cube_id, None)
            elif now_s >= exclusion.until_s:
                del self._exclusions[cube_id]

    def _has_cube_moved(self, cube_id: int, exclusion: CubeExclusion) -> bool:
        seen_xy = self._seen_cubes_xy.get(cube_id)
        if seen_xy is None or exclusion.cube_xy is None:
            return False
        return math.dist(seen_xy, exclusion.cube_xy) > EXCLUSION_MOVED_M

    def _holds_intent(self) -> bool:
        return self.state in (PlannerState.REQUEST_ZONE, PlannerState.DELIVER, PlannerState.LEAVE)

    def _emit(
        self,
        cmd: VelocityCmd,
        now_s: float,
        *,
        override_state: PlannerState | None = None,
        want_zone: bool = False,
        release_zone: bool = False,
        delivered_color: CubeColor | None = None,
        allow_line_escape: bool = False,
    ) -> CycleOutput:
        if not allow_line_escape:
            if math.hypot(cmd.vx_mps, cmd.vy_mps) > POINT_EPSILON_M:
                self._last_drive_cmd = cmd
                self._turn_since_linear_rad = 0.0
            elif abs(cmd.wz_radps) > POINT_EPSILON_M:
                self._turn_since_linear_rad += cmd.wz_radps * self._last_dt_s
                if abs(self._turn_since_linear_rad) >= HAL_LINE_MAX_TURN_SINCE_LINEAR_RAD:
                    self._last_drive_cmd = ZERO_VELOCITY_CMD
        active_state = override_state or self.state
        plan = PlanSnapshot(
            name=self._cfg.mission.robot_name,
            state=active_state,
            target_cube_id=self.target_cube_id,
            target_pose=self._approach_pose,
            path=self._path,
            received_at_s=now_s,
        )
        return CycleOutput(
            state=active_state,
            cmd=cmd,
            plan=plan,
            want_zone=want_zone,
            release_zone=release_zone,
            delivered_color=delivered_color,
            allow_line_escape=allow_line_escape,
        )


def _inward_escape_body_dir(own: Pose2D, arena: ArenaMapConfig) -> Point2D:
    """Returns a unit body-frame vector pointing away from the closest physical borders."""
    borders: list[tuple[float, float, float]] = [
        (own.x_m, 1.0, 0.0),
        (own.y_m, 0.0, 1.0),
        (arena.height_m - own.y_m, 0.0, -1.0),
    ]
    is_in_entry_y = arena.zone_min_y_m <= own.y_m <= arena.zone_max_y_m
    if not is_in_entry_y:
        borders.append((arena.width_m - own.x_m, -1.0, 0.0))

    wx = 0.0
    wy = 0.0
    for gap_m, nx, ny in borders:
        if gap_m <= LINE_INWARD_BORDER_RANGE_M:
            weight = 1.0 / max(gap_m, LINE_INWARD_MIN_GAP_M)
            wx += nx * weight
            wy += ny * weight
    if math.hypot(wx, wy) <= POINT_EPSILON_M:
        wx = ARENA_CENTER_X_M - own.x_m
        wy = ARENA_CENTER_Y_M - own.y_m

    cos_t = math.cos(own.theta_rad)
    sin_t = math.sin(own.theta_rad)
    bx = cos_t * wx + sin_t * wy
    by = -sin_t * wx + cos_t * wy
    norm = math.hypot(bx, by)
    if norm <= POINT_EPSILON_M:
        return (1.0, 0.0)
    return (bx / norm, by / norm)


def _notch_safe_y_bounds(arena: ArenaMapConfig) -> tuple[float, float]:
    """Returns center-y bounds keeping all body and scoop corners inside the notch opening."""
    half_width_m = max(arena.geometry.body_width_m, arena.geometry.scoop_width_m) / 2.0
    min_y_m = arena.zone_min_y_m + half_width_m
    max_y_m = arena.zone_max_y_m - half_width_m
    if min_y_m > max_y_m:
        mid_y_m = (arena.zone_min_y_m + arena.zone_max_y_m) / 2.0
        return (mid_y_m, mid_y_m)
    return (min_y_m, max_y_m)
