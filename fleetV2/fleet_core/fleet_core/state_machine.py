"""Unified autonomous state machine running onboard Phineas and Ferb at ~20 Hz."""

import logging
import math
from dataclasses import dataclass, field

from fleet_core.constants import (
    ARENA_CENTER_X_M,
    ARENA_CENTER_Y_M,
    ARENA_HEIGHT_M,
    DEFAULT_APPROACH_FINAL_DIST_M,
    DEFAULT_APPROACH_MAX_S,
    DEFAULT_APPROACH_STALL_TIMEOUT_S,
    DEFAULT_CUBE_DRIFT_REPLAN_M,
    DEFAULT_CUBE_REID_RADIUS_M,
    DEFAULT_DELIVER_CUBE_DEPTH_M,
    DEFAULT_DELIVER_CURVE_MAX_RAD,
    DEFAULT_DELIVER_MAX_ANGULAR_RADPS,
    DEFAULT_DELIVER_MAX_PUSH_HEADING_RAD,
    DEFAULT_DELIVER_MAX_ROBOT_X_M,
    DEFAULT_DELIVER_MAX_ZONE_ANGLE_RAD,
    DEFAULT_DELIVER_OCCLUSION_TIMEOUT_S,
    DEFAULT_DELIVER_PUSH_SPEED_MPS,
    DEFAULT_DELIVER_REALIGN_RAD,
    DEFAULT_DELIVER_SCOOP_MAX_AHEAD_M,
    DEFAULT_DELIVER_SCOOP_MAX_LATERAL_M,
    DEFAULT_DELIVER_SCOOP_REACH_M,
    DEFAULT_DELIVER_SIDE_WALL_MARGIN_M,
    DEFAULT_DELIVER_SLOT_X_M,
    DEFAULT_DELIVER_SLOT_Y_M,
    DEFAULT_DELIVER_STALL_TIMEOUT_S,
    DEFAULT_DELIVER_STRAIGHT_TOL_RAD,
    DEFAULT_EXCLUSION_TTL_S,
    DEFAULT_EXTRACT_PIVOT_RADPS,
    DEFAULT_EXTRACT_STRAFE_SPEED_MPS,
    DEFAULT_EXTRACT_TIMEOUT_S,
    DEFAULT_LEAVE_CLEAR_X_M,
    DEFAULT_LEAVE_SPEED_MPS,
    DEFAULT_LINE_ESCAPE_ANGULAR_RADPS,
    DEFAULT_LINE_ESCAPE_MARGIN_S,
    DEFAULT_LINE_ESCAPE_MAX_S,
    DEFAULT_LINE_ESCAPE_SPEED_MPS,
    DEFAULT_MAX_BLIND_NAV_S,
    DEFAULT_MAX_RECOVER_RETRIES,
    DEFAULT_OBSTACLE_RETREAT_SPEED_MPS,
    DEFAULT_OBSTACLE_SLOW_SCALE,
    DEFAULT_OBSTACLE_STOP_TIMEOUT_S,
    DEFAULT_PARKED_RECHECK_S,
    DEFAULT_PIVOT_CONTACT_AHEAD_MAX_M,
    DEFAULT_PIVOT_CONTACT_LATERAL_MAX_M,
    DEFAULT_PIVOT_ENTRY_HEADING_TOL_RAD,
    DEFAULT_PIVOT_HEADING_TOL_RAD,
    DEFAULT_PRE_ZONE_TOLERANCE_M,
    DEFAULT_PUSH_CTE_GAIN_RAD_PER_M,
    DEFAULT_PUSH_MAX_ANGULAR_RADPS,
    DEFAULT_PUSH_MAX_CROSS_TRACK_M,
    DEFAULT_PUSH_MAX_CTE_CORR_RAD,
    DEFAULT_PUSH_SPEED_MPS,
    DEFAULT_RECOVER_BACKUP_M,
    DEFAULT_RETURN_TO_FOV_TIMEOUT_S,
    DEFAULT_RIGHT_SAFE_CROSSING_X_M,
    DEFAULT_SCOOP_LOST_TIMEOUT_S,
    DEFAULT_SCOOP_MAX_AHEAD_M,
    DEFAULT_SCOOP_MAX_LATERAL_M,
    DEFAULT_SCOOP_MIN_AHEAD_M,
    DEFAULT_SIDESTEP_SPEED_MPS,
    DEFAULT_STAGE_ARRIVAL_M,
    DEFAULT_TRAFFIC_WAIT_COOLDOWN_S,
    DEFAULT_TRAFFIC_WAIT_MAX_S,
    DELIVER_FINAL_PUSH_MARGIN_M,
    DELIVER_REALIGN_MARGIN_M,
    LINE_ESCAPE_FALLBACK_SPEED_RATIO,
    LINE_ESCAPE_FOV_BACKUP_STEP_M,
    LINE_ESCAPE_MAX_ATTEMPTS,
    MIN_PLAN_PATH_POINTS,
    OBSTACLE_HAZARD_CONE_RAD,
    POINT_EPSILON_M,
    POSE_LOST_REPORT_S,
    PRE_ZONE_X_M,
    PREMATURE_SCOOP_RETREAT_MPS,
    PUSH_TURN_SLOW_MIN_SCALE,
    QUARTER_TURN_RAD,
    RED_FORWARD_STOP_RADIUS_M,
    RED_MOTION_STOP_RADIUS_M,
    RED_PUSH_CORRIDOR_CHECK_M,
    ROBOT_SAFETY_RADIUS_M,
    SCOOP_FORWARD_HAZARD_HALF_WIDTH_M,
    TARGET_CUBE_AVOID_MARGIN_M,
    TARGET_CUBE_AVOID_RADIUS_M,
    TRANSIENT_EXCLUSION_REASONS,
    UNREACHABLE_EXCLUDE_THRESHOLD,
    ZONE_EXIT_CORRIDOR_MARGIN_M,
    ZONE_EXIT_YIELD_S,
    ZONE_GREEN_LINE_X_M,
    ZONE_MAX_X_M,
    ZONE_MAX_Y_M,
    ZONE_MIN_Y_M,
    CubeColor,
    DeliverPhase,
    ExclusionReason,
    ExtractMotion,
    ObstacleKind,
    ObstacleLevel,
    PlannerLogEventKind,
    PlannerState,
    PlanResultKind,
    PoseSource,
    PushMode,
    StallReason,
)
from fleet_core.contact_pivot import (
    best_safe_pivot_delta,
    find_stage_pivot,
    plan_contact_and_pivot,
)
from fleet_core.controller import (
    ControllerConfig,
    PoseController,
    is_at_pose,
    ramp_velocity,
)
from fleet_core.math_utils import (
    clamp,
    wrap_angle,
)
from fleet_core.mental_model import (
    EstimatedState,
    MentalModel,
    MentalModelConfig,
)
from fleet_core.mission import (
    MissionConfig,
    default_mission_config,
    is_cube_in_delivery_zone,
    push_goal_for_cube,
    select_target_cube,
)
from fleet_core.navigation import (
    CircularObstacle,
    NavigationConfig,
    Point2D,
    PushPlan,
    compute_approach_pose,
    distance_point_to_segment,
    is_inside_virtual_margin,
    is_rear_clear_for_camera,
    plan_push,
    plan_transit_waypoints,
)
from fleet_core.types import (
    ZERO_VELOCITY_CMD,
    CubeObservation,
    PlannerEvent,
    PlanResultRecord,
    PlanSnapshot,
    Pose2D,
    RobotObstacles,
    VelocityCmd,
)
from fleet_core.world_model import WorldModel

LOGGER = logging.getLogger(__name__)


@dataclass(frozen=True)
class StateMachineConfig:
    """Configuration for the unified autonomous collector state machine."""

    mission: MissionConfig
    controller: ControllerConfig = field(default_factory=ControllerConfig)
    navigation: NavigationConfig = field(default_factory=NavigationConfig)
    mental_model: MentalModelConfig | None = None
    use_mental_model: bool = True
    allow_border_crossing: bool = False
    right_safe_crossing_x_m: float = DEFAULT_RIGHT_SAFE_CROSSING_X_M
    return_to_fov_timeout_s: float = DEFAULT_RETURN_TO_FOV_TIMEOUT_S
    scoop_max_lateral_m: float = DEFAULT_SCOOP_MAX_LATERAL_M
    deliver_scoop_max_lateral_m: float = DEFAULT_DELIVER_SCOOP_MAX_LATERAL_M
    scoop_max_ahead_m: float = DEFAULT_SCOOP_MAX_AHEAD_M
    deliver_scoop_max_ahead_m: float = DEFAULT_DELIVER_SCOOP_MAX_AHEAD_M
    scoop_min_ahead_m: float = DEFAULT_SCOOP_MIN_AHEAD_M
    scoop_lost_timeout_s: float = DEFAULT_SCOOP_LOST_TIMEOUT_S
    deliver_occlusion_timeout_s: float = DEFAULT_DELIVER_OCCLUSION_TIMEOUT_S
    deliver_scoop_reach_m: float = DEFAULT_DELIVER_SCOOP_REACH_M
    deliver_max_robot_x_m: float = DEFAULT_DELIVER_MAX_ROBOT_X_M
    deliver_cube_depth_m: float = DEFAULT_DELIVER_CUBE_DEPTH_M
    cube_reid_radius_m: float = DEFAULT_CUBE_REID_RADIUS_M
    push_max_cross_track_m: float = DEFAULT_PUSH_MAX_CROSS_TRACK_M
    push_cte_gain_rad_per_m: float = DEFAULT_PUSH_CTE_GAIN_RAD_PER_M
    push_max_cte_corr_rad: float = DEFAULT_PUSH_MAX_CTE_CORR_RAD
    obstacle_slow_scale: float = DEFAULT_OBSTACLE_SLOW_SCALE
    obstacle_stop_timeout_s: float = DEFAULT_OBSTACLE_STOP_TIMEOUT_S
    obstacle_retreat_speed_mps: float = DEFAULT_OBSTACLE_RETREAT_SPEED_MPS
    pose_lost_report_s: float = POSE_LOST_REPORT_S
    deliver_realign_rad: float = DEFAULT_DELIVER_REALIGN_RAD
    deliver_realign_margin_m: float = DELIVER_REALIGN_MARGIN_M
    deliver_side_wall_margin_m: float = DEFAULT_DELIVER_SIDE_WALL_MARGIN_M
    deliver_curve_max_rad: float = DEFAULT_DELIVER_CURVE_MAX_RAD
    deliver_straight_tol_rad: float = DEFAULT_DELIVER_STRAIGHT_TOL_RAD
    deliver_push_speed_mps: float = DEFAULT_DELIVER_PUSH_SPEED_MPS
    deliver_max_angular_radps: float = DEFAULT_DELIVER_MAX_ANGULAR_RADPS
    deliver_max_push_heading_rad: float = DEFAULT_DELIVER_MAX_PUSH_HEADING_RAD
    deliver_max_zone_angle_rad: float = DEFAULT_DELIVER_MAX_ZONE_ANGLE_RAD
    push_speed_mps: float = DEFAULT_PUSH_SPEED_MPS
    push_max_angular_radps: float = DEFAULT_PUSH_MAX_ANGULAR_RADPS
    recover_backup_m: float = DEFAULT_RECOVER_BACKUP_M
    max_recover_retries: int = DEFAULT_MAX_RECOVER_RETRIES
    approach_stall_timeout_s: float = DEFAULT_APPROACH_STALL_TIMEOUT_S
    approach_max_s: float = DEFAULT_APPROACH_MAX_S
    cube_drift_replan_m: float = DEFAULT_CUBE_DRIFT_REPLAN_M
    traffic_wait_max_s: float = DEFAULT_TRAFFIC_WAIT_MAX_S
    traffic_wait_cooldown_s: float = DEFAULT_TRAFFIC_WAIT_COOLDOWN_S
    exclusion_ttl_s: float = DEFAULT_EXCLUSION_TTL_S
    parked_recheck_s: float = DEFAULT_PARKED_RECHECK_S
    stage_arrival_m: float = DEFAULT_STAGE_ARRIVAL_M
    pre_zone_tolerance_m: float = DEFAULT_PRE_ZONE_TOLERANCE_M
    line_escape_speed_mps: float = DEFAULT_LINE_ESCAPE_SPEED_MPS
    line_escape_max_s: float = DEFAULT_LINE_ESCAPE_MAX_S
    line_escape_margin_s: float = DEFAULT_LINE_ESCAPE_MARGIN_S
    leave_speed_mps: float = DEFAULT_LEAVE_SPEED_MPS
    leave_clear_x_m: float = DEFAULT_LEAVE_CLEAR_X_M
    extract_strafe_speed_mps: float = DEFAULT_EXTRACT_STRAFE_SPEED_MPS
    extract_pivot_radps: float = DEFAULT_EXTRACT_PIVOT_RADPS
    extract_timeout_s: float = DEFAULT_EXTRACT_TIMEOUT_S
    default_delivery_slot: Point2D = (
        DEFAULT_DELIVER_SLOT_X_M,
        DEFAULT_DELIVER_SLOT_Y_M,
    )


def default_state_machine_config(robot_name: str) -> StateMachineConfig:
    """Builds the default StateMachineConfig for Phineas or Ferb."""
    return StateMachineConfig(mission=default_mission_config(robot_name))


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
    cmd_raw: VelocityCmd = ZERO_VELOCITY_CMD
    stall_reason: StallReason = StallReason.NONE
    allow_border_crossing: bool = False
    pose_source: PoseSource = PoseSource.CAMERA
    blind_s: float = 0.0


@dataclass
class _LineEscapeTracker:
    """Mutable state tracking multi-attempt black-line escape without requiring a pose."""

    active: bool = False
    attempt: int = 0
    started_s: float | None = None
    clear_since_s: float | None = None
    cmd: VelocityCmd = ZERO_VELOCITY_CMD
    from_state: PlannerState = PlannerState.IDLE
    exhausted: bool = False


@dataclass
class _MissionRuntime:
    """Mutable approach/wait timers and repeated-unreachable counters."""

    extract_started_s: float | None = None
    approach_elapsed_s: float = 0.0
    approach_last_tick_s: float | None = None
    wait_started_s: float | None = None
    wait_cooldown_until_s: float | None = None
    plan_cube_xy: Point2D | None = None
    unreachable_counts: dict[int, int] = field(default_factory=dict)
    excluded_at_s: dict[int, float] = field(default_factory=dict)
    excluded_xy: dict[int, Point2D] = field(default_factory=dict)
    parked_recheck_at_s: float | None = None
    pivot_done: bool = False
    pivot_target_theta_rad: float | None = None
    pivot_direction: int = 0
    pivot_started_s: float | None = None
    zone_yield_until_s: float | None = None
    deliver_stall_since_s: float | None = None


def is_cube_in_scoop(
    robot_pose: Pose2D,
    cube: CubeObservation,
    *,
    config: StateMachineConfig,
    max_lateral_m: float | None = None,
    max_ahead_m: float | None = None,
) -> bool:
    """Returns True when the target cube stays aligned ahead of the robot scoop.

    Args:
        robot_pose: Current robot pose in arena coordinates.
        cube: Observed position of the pursued cube.
        config: Scoop tracking envelope thresholds.
        max_lateral_m: Optional lateral bound override in meters.
        max_ahead_m: Optional maximum forward bound override in meters.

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
    ahead_limit_m = config.scoop_max_ahead_m if max_ahead_m is None else max_ahead_m

    is_ahead_ok = config.scoop_min_ahead_m <= ahead_m <= ahead_limit_m
    is_lateral_ok = abs(lateral_m) <= lateral_limit_m
    return is_ahead_ok and is_lateral_ok


def is_cube_missing_or_behind_scoop(
    robot_pose: Pose2D,
    cube: CubeObservation | None,
    *,
    config: StateMachineConfig,
) -> bool:
    """Returns True when a pushed cube vanished or froze directly behind the scoop."""
    if cube is None:
        return True

    dx = cube.x_m - robot_pose.x_m
    dy = cube.y_m - robot_pose.y_m
    cos_theta = math.cos(robot_pose.theta_rad)
    sin_theta = math.sin(robot_pose.theta_rad)
    ahead_m = cos_theta * dx + sin_theta * dy
    lateral_m = -sin_theta * dx + cos_theta * dy
    return ahead_m < config.scoop_min_ahead_m and abs(lateral_m) <= (
        config.deliver_scoop_max_lateral_m
    )


def compute_cross_track_error_m(
    point_xy: Point2D,
    line_start_xy: Point2D,
    line_end_xy: Point2D,
) -> float:
    """Returns signed perpendicular offset of point_xy to line_start_xy -> line_end_xy."""
    dx = line_end_xy[0] - line_start_xy[0]
    dy = line_end_xy[1] - line_start_xy[1]
    seg_len = math.hypot(
        dx,
        dy,
    )
    if seg_len <= POINT_EPSILON_M:
        return 0.0

    ux = dx / seg_len
    uy = dy / seg_len
    px = point_xy[0] - line_start_xy[0]
    py = point_xy[1] - line_start_xy[1]
    return -uy * px + ux * py


def compute_obstacle_retreat_cmd(
    nearest_bearing_rad: float,
    *,
    retreat_speed_mps: float = DEFAULT_OBSTACLE_RETREAT_SPEED_MPS,
) -> VelocityCmd:
    """Returns a slow linear velocity strictly opposite to nearest_bearing_rad."""
    escape_dir_rad = wrap_angle(nearest_bearing_rad + math.pi)
    return VelocityCmd(
        vx_mps=retreat_speed_mps * math.cos(escape_dir_rad),
        vy_mps=retreat_speed_mps * math.sin(escape_dir_rad),
        wz_radps=0.0,
    )


def apply_obstacle_guard(
    cmd: VelocityCmd,
    obstacles: RobotObstacles | None,
    *,
    slow_scale: float = DEFAULT_OBSTACLE_SLOW_SCALE,
) -> VelocityCmd:
    """Applies overhead per_robot_obstacles SLOW/STOP warnings to hazardous motion.

    Allows rotations and lateral/diagonal/retreat motion that does not head
    into a RED_CUBE or ROBOT hazard within OBSTACLE_HAZARD_CONE_RAD.

    Args:
        cmd: Desired body-frame VelocityCmd.
        obstacles: Fresh overhead RobotObstacles radar for own robot, or None.
        slow_scale: Multiplier applied to linear velocity under SLOW warning.

    Returns:
        Guarded VelocityCmd respecting overhead STOP/SLOW hazard levels.
    """
    if obstacles is None or obstacles.level == ObstacleLevel.CLEAR:
        return cmd

    is_hazard = obstacles.nearest_kind in (
        ObstacleKind.RED_CUBE.value,
        ObstacleKind.ROBOT.value,
    )
    if not is_hazard:
        return cmd

    linear_speed_mps = math.hypot(
        cmd.vx_mps,
        cmd.vy_mps,
    )
    if linear_speed_mps <= POINT_EPSILON_M:
        return cmd

    move_dir_rad = math.atan2(
        cmd.vy_mps,
        cmd.vx_mps,
    )
    is_toward_hazard = (
        abs(wrap_angle(move_dir_rad - obstacles.nearest_bearing_rad)) < OBSTACLE_HAZARD_CONE_RAD
    )
    if not is_toward_hazard:
        return cmd

    result = cmd
    if obstacles.level == ObstacleLevel.STOP:
        result = ZERO_VELOCITY_CMD
    elif obstacles.level == ObstacleLevel.SLOW:
        result = VelocityCmd(
            vx_mps=cmd.vx_mps * slow_scale,
            vy_mps=cmd.vy_mps * slow_scale,
            wz_radps=cmd.wz_radps,
        )

    return result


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


def compute_undo_line_escape_cmd(
    last_cmd: VelocityCmd,
    *,
    escape_speed_mps: float = DEFAULT_LINE_ESCAPE_SPEED_MPS,
    max_angular_radps: float = DEFAULT_LINE_ESCAPE_ANGULAR_RADPS,
) -> VelocityCmd:
    """Computes a pose-free escape velocity by reversing the last non-zero motion."""
    inv_vx = -last_cmd.vx_mps
    inv_vy = -last_cmd.vy_mps
    linear_norm = math.hypot(
        inv_vx,
        inv_vy,
    )
    if linear_norm > POINT_EPSILON_M:
        vx_mps = escape_speed_mps * (inv_vx / linear_norm)
        vy_mps = escape_speed_mps * (inv_vy / linear_norm)
    elif abs(last_cmd.wz_radps) <= POINT_EPSILON_M:
        vx_mps = -escape_speed_mps
        vy_mps = 0.0
    else:
        vx_mps = 0.0
        vy_mps = 0.0

    wz_radps = clamp(
        -last_cmd.wz_radps,
        -max_angular_radps,
        max_angular_radps,
    )
    return VelocityCmd(
        vx_mps=vx_mps,
        vy_mps=vy_mps,
        wz_radps=wz_radps,
    )


class CollectorStateMachine:
    """Deterministic 20 Hz state machine implementing the 6-pillar strategy."""

    def __init__(self, config: StateMachineConfig) -> None:
        """Initializes the collector FSM in IDLE with no assigned cube."""
        self._config = config
        self._controller = PoseController(config.controller)
        self._mental_model, self._return_to_fov_after_s = self._build_mental_model(config)
        self._last_world_rx_s: float | None = None
        self._last_camera_seen_s: float | None = None
        self._last_estimated_state = EstimatedState(
            pose=None,
            source=PoseSource.STALE,
            blind_s=0.0,
            uncertainty_m=0.0,
        )
        self._state: PlannerState = PlannerState.IDLE
        self._resume_state: PlannerState = PlannerState.IDLE
        self._target_cube_id: int | None = None
        self._last_cube_xy: Point2D | None = None
        self._push_plan: PushPlan | None = None
        self._push_stage_start_xy: Point2D | None = None
        self._stage_idx: int = 0
        self._deliver_phase: DeliverPhase = DeliverPhase.STRAIGHT_PUSH
        self._deliver_backoff_start: Pose2D | None = None
        self._deliver_had_cube_in_scoop: bool = False
        self._deliver_occlusion_since_s: float | None = None
        self._scoop_lost_since_s: float | None = None
        self._runtime = _MissionRuntime()
        self._pose_lost_since_s: float | None = None
        self._obstacle_stop_since_s: float | None = None
        self._last_guard_log: tuple[str, str] | None = None
        self._recover_start_pose: Pose2D | None = None
        self._recover_retries: int = 0
        self._approach_stall_since_s: float | None = None
        self._approach_stall_count: int = 0
        self._excluded_reasons: dict[int, str] = {}
        self._delivered_ok: bool = False
        self._last_cmd: VelocityCmd = ZERO_VELOCITY_CMD
        self._last_nonzero_cmd: VelocityCmd = ZERO_VELOCITY_CMD
        self._escape = _LineEscapeTracker()
        self._last_target_pose: Pose2D | None = None
        self._last_path: tuple[Point2D, ...] = ()
        self._last_plan_result = PlanResultRecord(status=PlanResultKind.NONE, t_s=0.0)
        self._last_stall_reason: StallReason = StallReason.NONE
        self._last_logged_stall_reason: StallReason = StallReason.NONE
        self._last_logged_state: PlannerState = PlannerState.IDLE
        self._pending_events: list[PlannerEvent] = []

    @staticmethod
    def _build_mental_model(
        config: StateMachineConfig,
    ) -> tuple[MentalModel, float]:
        """Builds the onboard MentalModel estimator and return-to-FOV threshold."""
        mental_cfg = config.mental_model or MentalModelConfig(
            robot_name=config.mission.robot_name,
            max_blind_nav_s=DEFAULT_MAX_BLIND_NAV_S + config.return_to_fov_timeout_s,
        )
        return_after_s = max(
            0.0,
            mental_cfg.max_blind_nav_s - config.return_to_fov_timeout_s,
        )
        return MentalModel(mental_cfg), return_after_s

    @property
    def state(self) -> PlannerState:
        """Returns the current autonomous PlannerState."""
        return self._state

    @property
    def mission_config(self) -> MissionConfig:
        """Returns the mission configuration backing target selection and reachability."""
        return self._config.mission

    @property
    def target_cube_id(self) -> int | None:
        """Returns the currently pursued cube ID, or None."""
        return self._target_cube_id

    @property
    def deliver_phase(self) -> DeliverPhase:
        """Returns the active sub-phase inside PlannerState.DELIVER."""
        return self._deliver_phase

    @property
    def last_guard_event(self) -> tuple[str, str] | None:
        """Returns the active (level, nearest_kind) when obstacle guard acts, else None."""
        return self._last_guard_log

    @property
    def plan_result(self) -> PlanResultRecord:
        """Returns the outcome and local timestamp of the last planning call."""
        return self._last_plan_result

    @property
    def excluded_reasons(self) -> dict[int, str]:
        """Returns a mapping from excluded cube ID to exclusion reason."""
        return dict(self._excluded_reasons)

    @property
    def stall_reason(self) -> StallReason:
        """Returns the reason for the last zero command, or StallReason.NONE."""
        return self._last_stall_reason

    @property
    def last_estimated_state(self) -> EstimatedState:
        """Returns the latest MentalModel pose estimate evaluated by step()."""
        return self._last_estimated_state

    def drain_events(self) -> list[PlannerEvent]:
        """Returns and clears buffered planner telemetry events."""
        events = list(self._pending_events)
        self._pending_events.clear()
        return events

    def pose_lost_duration_s(self, now_s: float) -> float:
        """Returns continuous seconds spent without own overhead pose."""
        if self._pose_lost_since_s is None:
            return 0.0

        return max(
            0.0,
            now_s - self._pose_lost_since_s,
        )

    def is_pose_lost(self, now_s: float) -> bool:
        """Returns True once overhead pose has been missing >= pose_lost_report_s."""
        return self.pose_lost_duration_s(now_s) >= self._config.pose_lost_report_s

    def step(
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
        est = self._resolve_estimated_pose(
            world_model,
            inputs,
        )
        self._last_estimated_state = est
        own_pose = est.pose

        is_crossing_allowed = self._should_allow_border_crossing(est)
        if self._escape.active or (inputs.line_detected and not is_crossing_allowed):
            line_output = self._step_line_escape(
                own_pose,
                est_source=est.source,
                line_detected=inputs.line_detected,
                now_s=inputs.now_s,
            )
            if line_output is not None:
                return self._finalize_output(
                    line_output,
                    now_s=inputs.now_s,
                )

        if own_pose is None:
            return self._finalize_output(
                self._handle_camera_loss(inputs.now_s),
                now_s=inputs.now_s,
            )

        self._pose_lost_since_s = None
        if self._state == PlannerState.STOPPED:
            self._state = PlannerState.IDLE

        if est.source == PoseSource.PREDICTED and est.blind_s >= self._return_to_fov_after_s:
            return self._finalize_output(
                self._step_return_to_fov(
                    own_pose,
                    inputs,
                ),
                now_s=inputs.now_s,
            )

        traffic_output = self._handle_traffic_interrupt(
            own_pose,
            inputs,
        )
        if traffic_output is not None:
            guarded = self._guard_output_with_obstacles(
                traffic_output,
                world_model,
                inputs.now_s,
            )
            return self._finalize_output(
                guarded,
                now_s=inputs.now_s,
            )

        output = self._dispatch_state(
            own_pose,
            world_model,
            inputs,
        )
        guarded = self._guard_output_with_obstacles(
            output,
            world_model,
            inputs.now_s,
        )
        return self._finalize_output(
            guarded,
            now_s=inputs.now_s,
        )

    def _guard_output_with_obstacles(
        self,
        output: CycleOutput,
        world_model: WorldModel,
        now_s: float,
    ) -> CycleOutput:
        """Filters commanded velocity using fresh overhead obstacle radar warnings."""
        if output.allow_line_escape:
            self._obstacle_stop_since_s = None
            self._last_guard_log = None
            return output

        obstacles = world_model.own_obstacles(now_s)
        if output.state == PlannerState.DELIVER and obstacles is not None:
            if obstacles.level == ObstacleLevel.STOP:
                obstacles = RobotObstacles(
                    name=obstacles.name,
                    sectors_m=obstacles.sectors_m,
                    level=ObstacleLevel.SLOW,
                    time_to_collision_s=obstacles.time_to_collision_s,
                    nearest_kind=obstacles.nearest_kind,
                    nearest_dist_m=obstacles.nearest_dist_m,
                    nearest_bearing_rad=obstacles.nearest_bearing_rad,
                )

        guarded_cmd = apply_obstacle_guard(
            output.cmd,
            obstacles,
            slow_scale=self._config.obstacle_slow_scale,
        )
        red_blocked_out = self._guard_motion_against_red_cubes(
            output,
            cmd=guarded_cmd,
            world_model=world_model,
            now_s=now_s,
        )
        if red_blocked_out is not None:
            return red_blocked_out

        if guarded_cmd == output.cmd or obstacles is None:
            self._obstacle_stop_since_s = None
            self._last_guard_log = None
            return output

        guarded_cmd = self._apply_stop_retreat_timeout(
            guarded_cmd,
            obstacles=obstacles,
            now_s=now_s,
        )
        self._log_guard_event(obstacles)
        self._last_cmd = guarded_cmd
        stall_reason = (
            StallReason.OBSTACLE_STOP
            if guarded_cmd == ZERO_VELOCITY_CMD
            else output.stall_reason
        )
        return CycleOutput(
            state=output.state,
            cmd=guarded_cmd,
            allow_line_escape=output.allow_line_escape,
            want_zone=output.want_zone,
            release_zone=output.release_zone,
            delivered_color=output.delivered_color,
            plan=output.plan,
            cmd_raw=output.cmd_raw,
            stall_reason=stall_reason,
        )

    def _guard_motion_against_red_cubes(
        self,
        output: CycleOutput,
        *,
        cmd: VelocityCmd,
        world_model: WorldModel,
        now_s: float,
    ) -> CycleOutput | None:
        """Stops reverse/lateral collisions and aborts cube drags into visible red areas."""
        if output.state == PlannerState.DELIVER or cmd == ZERO_VELOCITY_CMD:
            return None

        own_pose = world_model.own_pose(now_s)
        lin_speed = math.hypot(
            cmd.vx_mps,
            cmd.vy_mps,
        )
        if own_pose is None or lin_speed <= POINT_EPSILON_M:
            return None

        cos_theta = math.cos(own_pose.theta_rad)
        sin_theta = math.sin(own_pose.theta_rad)
        vx_w = cos_theta * cmd.vx_mps - sin_theta * cmd.vy_mps
        vy_w = sin_theta * cmd.vx_mps + cos_theta * cmd.vy_mps
        red_cubes = world_model.cubes_by_color(
            CubeColor.RED,
            now_s,
        )
        if self._is_push_dragging_into_red(
            output.state,
            dir_xy=(vx_w / lin_speed, vy_w / lin_speed),
            red_cubes=red_cubes,
            world_model=world_model,
            now_s=now_s,
        ):
            self._push_plan = None
            self._push_stage_start_xy = None
            self._controller.reset()
            self._state = PlannerState.GO_TO_APPROACH
            self._last_cmd = ZERO_VELOCITY_CMD
            self._record_event(
                PlannerLogEventKind.STALL,
                "push_blocked_by_red replan",
                now_s=now_s,
            )
            return CycleOutput(
                state=PlannerState.GO_TO_APPROACH,
                cmd=ZERO_VELOCITY_CMD,
                allow_line_escape=False,
                want_zone=False,
                release_zone=False,
                delivered_color=None,
                plan=output.plan,
                cmd_raw=output.cmd_raw,
                stall_reason=StallReason.OBSTACLE_STOP,
                allow_border_crossing=output.allow_border_crossing,
                pose_source=output.pose_source,
                blind_s=output.blind_s,
            )

        stop_radius_m = (
            RED_FORWARD_STOP_RADIUS_M
            if cmd.vx_mps > POINT_EPSILON_M
            else RED_MOTION_STOP_RADIUS_M
        )
        if self._has_red_in_motion_cone(
            own_pose,
            move_dir_rad=math.atan2(vy_w, vx_w),
            red_cubes=red_cubes,
            stop_radius_m=stop_radius_m,
        ):
            self._last_cmd = ZERO_VELOCITY_CMD
            return CycleOutput(
                state=output.state,
                cmd=ZERO_VELOCITY_CMD,
                allow_line_escape=False,
                want_zone=output.want_zone,
                release_zone=output.release_zone,
                delivered_color=None,
                plan=output.plan,
                cmd_raw=output.cmd_raw,
                stall_reason=StallReason.OBSTACLE_STOP,
                allow_border_crossing=output.allow_border_crossing,
                pose_source=output.pose_source,
                blind_s=output.blind_s,
            )

        return None

    def _has_red_in_motion_cone(
        self,
        own_pose: Pose2D,
        *,
        move_dir_rad: float,
        red_cubes: tuple[CubeObservation, ...],
        stop_radius_m: float = RED_MOTION_STOP_RADIUS_M,
    ) -> bool:
        """Returns True when a red cube blocks the active motion sweep."""
        cos_dir = math.cos(move_dir_rad)
        sin_dir = math.sin(move_dir_rad)
        is_forward_corridor = stop_radius_m > RED_MOTION_STOP_RADIUS_M
        for red in red_cubes:
            dx = red.x_m - own_pose.x_m
            dy = red.y_m - own_pose.y_m
            if is_forward_corridor:
                along_m = cos_dir * dx + sin_dir * dy
                perp_m = abs(-sin_dir * dx + cos_dir * dy)
                if 0.0 < along_m <= stop_radius_m and perp_m <= SCOOP_FORWARD_HAZARD_HALF_WIDTH_M:
                    return True
                continue

            if math.hypot(dx, dy) > stop_radius_m:
                continue

            if abs(wrap_angle(math.atan2(dy, dx) - move_dir_rad)) < OBSTACLE_HAZARD_CONE_RAD:
                return True

        return False

    def _is_push_dragging_into_red(
        self,
        state: PlannerState,
        *,
        dir_xy: Point2D,
        red_cubes: tuple[CubeObservation, ...],
        world_model: WorldModel,
        now_s: float,
    ) -> bool:
        """Returns True when an active PUSH/extract drags the target cube into a red cube."""
        if state != PlannerState.PUSH or not red_cubes:
            return False

        cube = self._current_cube(
            world_model,
            now_s,
        )
        if cube is None:
            return False

        cube_start = (
            cube.x_m,
            cube.y_m,
        )
        cube_proj = (
            cube.x_m + RED_PUSH_CORRIDOR_CHECK_M * dir_xy[0],
            cube.y_m + RED_PUSH_CORRIDOR_CHECK_M * dir_xy[1],
        )
        corridor_r = self._config.navigation.corridor_half_width_m
        return any(
            distance_point_to_segment(
                (red.x_m, red.y_m),
                cube_start,
                cube_proj,
            )
            < corridor_r
            for red in red_cubes
        )

    def _apply_stop_retreat_timeout(
        self,
        guarded_cmd: VelocityCmd,
        *,
        obstacles: RobotObstacles,
        now_s: float,
    ) -> VelocityCmd:
        """Breaks prolonged STOP freezes by retreating slowly away from nearest hazard."""
        is_stopped_by_guard = (
            obstacles.level == ObstacleLevel.STOP and guarded_cmd == ZERO_VELOCITY_CMD
        )
        if not is_stopped_by_guard:
            self._obstacle_stop_since_s = None
            return guarded_cmd

        if self._obstacle_stop_since_s is None:
            self._obstacle_stop_since_s = now_s
            return guarded_cmd

        elapsed_s = now_s - self._obstacle_stop_since_s
        if elapsed_s < self._config.obstacle_stop_timeout_s:
            return guarded_cmd

        return compute_obstacle_retreat_cmd(
            obstacles.nearest_bearing_rad,
            retreat_speed_mps=self._config.obstacle_retreat_speed_mps,
        )

    def _log_guard_event(self, obstacles: RobotObstacles) -> None:
        """Logs obstacle guard interventions without flooding identical ticks."""
        event = (
            obstacles.level.value,
            obstacles.nearest_kind,
        )
        if self._last_guard_log == event:
            return

        self._last_guard_log = event
        LOGGER.warning(
            "Obstacle guard active: level=%s kind=%s dist=%.3fm",
            obstacles.level.value,
            obstacles.nearest_kind,
            obstacles.nearest_dist_m,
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
        if self._pose_lost_since_s is None:
            self._pose_lost_since_s = (
                self._last_camera_seen_s if self._last_camera_seen_s is not None else now_s
            )
        self._obstacle_stop_since_s = None
        self._approach_stall_since_s = None
        self._last_guard_log = None
        self._last_target_pose = None
        self._last_path = ()
        self._controller.reset()
        self._state = PlannerState.STOPPED
        return self._make_output(
            cmd=ZERO_VELOCITY_CMD,
            now_s=now_s,
            stall_reason=StallReason.POSE_LOST,
        )

    def _step_line_escape(
        self,
        own_pose: Pose2D | None,
        *,
        est_source: PoseSource,
        line_detected: bool,
        now_s: float,
    ) -> CycleOutput | None:
        """Escapes black tape with multi-strategy retries before reporting exhaustion."""
        if not self._escape.active:
            self._escape = _LineEscapeTracker(
                active=True,
                attempt=0,
                started_s=now_s,
                clear_since_s=None,
                cmd=self._select_line_escape_cmd(
                    own_pose,
                    est_source=est_source,
                ),
                from_state=self._state,
                exhausted=False,
            )

        self._controller.reset()
        self._state = PlannerState.STOPPED
        if line_detected:
            self._escape.clear_since_s = None
            started_s = now_s if self._escape.started_s is None else self._escape.started_s
            if (now_s - started_s) >= self._config.line_escape_max_s:
                self._advance_line_escape_strategy(
                    own_pose,
                    est_source=est_source,
                    now_s=now_s,
                )

            if self._escape.exhausted:
                return self._make_output(
                    cmd=ZERO_VELOCITY_CMD,
                    now_s=now_s,
                    stall_reason=StallReason.LINE_ESCAPE_EXHAUSTED,
                )

            self._set_line_escape_telemetry(own_pose)
            return self._make_output(
                cmd=self._escape.cmd,
                now_s=now_s,
                allow_line_escape=True,
            )

        if self._escape.clear_since_s is None:
            self._escape.clear_since_s = now_s

        if (now_s - self._escape.clear_since_s) < self._config.line_escape_margin_s:
            self._set_line_escape_telemetry(own_pose)
            return self._make_output(
                cmd=self._escape.cmd,
                now_s=now_s,
                allow_line_escape=True,
            )

        self._finish_line_escape(now_s=now_s)
        return None

    def _advance_line_escape_strategy(
        self,
        own_pose: Pose2D | None,
        *,
        est_source: PoseSource,
        now_s: float,
    ) -> None:
        """Cycles escape direction/turn after line_escape_max_s before stopping."""
        if self._escape.attempt >= LINE_ESCAPE_MAX_ATTEMPTS:
            if not self._escape.exhausted:
                self._escape.exhausted = True
                self._record_event(
                    PlannerLogEventKind.STALL,
                    StallReason.LINE_ESCAPE_EXHAUSTED.value,
                    now_s=now_s,
                )
            return

        self._escape.attempt += 1
        self._escape.started_s = now_s
        self._escape.cmd = self._fallback_line_escape_cmd(
            own_pose,
            est_source=est_source,
        )
        self._record_event(
            PlannerLogEventKind.STALL,
            f"line_escape_retry attempt={self._escape.attempt}",
            now_s=now_s,
        )

    def _fallback_line_escape_cmd(
        self,
        own_pose: Pose2D | None,
        *,
        est_source: PoseSource,
    ) -> VelocityCmd:
        """Chooses the next escape velocity without repeating the arrival direction."""
        speed = self._config.line_escape_speed_mps
        is_attempt_one = self._escape.attempt == 1
        has_camera = own_pose is not None and est_source == PoseSource.CAMERA
        if is_attempt_one and has_camera:
            center_cmd = compute_line_escape_cmd(
                own_pose,
                escape_speed_mps=speed,
            )
            if center_cmd != self._escape.cmd:
                return center_cmd

        was_reversing = self._last_nonzero_cmd.vx_mps < -POINT_EPSILON_M
        vx_sign = 1.0 if was_reversing else -1.0
        turn_sign = 1.0
        if not is_attempt_one:
            turn_sign = -1.0 if self._escape.cmd.wz_radps >= 0.0 else 1.0

        return VelocityCmd(
            vx_mps=vx_sign * LINE_ESCAPE_FALLBACK_SPEED_RATIO * speed,
            vy_mps=0.0,
            wz_radps=turn_sign * DEFAULT_LINE_ESCAPE_ANGULAR_RADPS,
        )

    def _is_reverse_pose_fov_safe(
        self,
        pose: Pose2D,
        *,
        distance_m: float,
    ) -> bool:
        """Returns True when reversing by distance_m keeps rear corners in camera FOV."""
        if self._config.navigation.outer_excursion_m > 0.0:
            return True

        projected = Pose2D(
            x_m=pose.x_m - distance_m * math.cos(pose.theta_rad),
            y_m=pose.y_m - distance_m * math.sin(pose.theta_rad),
            theta_rad=pose.theta_rad,
        )
        return is_rear_clear_for_camera(pose) and is_rear_clear_for_camera(projected)

    def _select_line_escape_cmd(
        self,
        own_pose: Pose2D | None,
        *,
        est_source: PoseSource,
    ) -> VelocityCmd:
        """Uses center-directed escape when pose faces border, else undoes last motion."""
        if own_pose is not None and est_source == PoseSource.CAMERA:
            dx = ARENA_CENTER_X_M - own_pose.x_m
            dy = ARENA_CENTER_Y_M - own_pose.y_m
            cos_theta = math.cos(own_pose.theta_rad)
            sin_theta = math.sin(own_pose.theta_rad)
            forward_to_center = cos_theta * dx + sin_theta * dy
            if forward_to_center <= 0.0:
                center_cmd = compute_line_escape_cmd(
                    own_pose,
                    escape_speed_mps=self._config.line_escape_speed_mps,
                )
                is_reverse_unsafe = (
                    center_cmd.vx_mps < -POINT_EPSILON_M
                    and not self._is_reverse_pose_fov_safe(
                        own_pose,
                        distance_m=LINE_ESCAPE_FOV_BACKUP_STEP_M,
                    )
                )
                if not is_reverse_unsafe:
                    return center_cmd

                vy_body = -sin_theta * dx + cos_theta * dy
                if abs(vy_body) > POINT_EPSILON_M:
                    return VelocityCmd(
                        vx_mps=0.0,
                        vy_mps=math.copysign(self._config.line_escape_speed_mps, vy_body),
                        wz_radps=DEFAULT_LINE_ESCAPE_ANGULAR_RADPS,
                    )

                return VelocityCmd(
                    vx_mps=0.0,
                    vy_mps=0.0,
                    wz_radps=DEFAULT_LINE_ESCAPE_ANGULAR_RADPS,
                )

        undo_cmd = compute_undo_line_escape_cmd(
            self._last_nonzero_cmd,
            escape_speed_mps=self._config.line_escape_speed_mps,
        )
        if own_pose is not None and est_source == PoseSource.CAMERA:
            is_undo_reverse_unsafe = (
                undo_cmd.vx_mps < -POINT_EPSILON_M
                and not self._is_reverse_pose_fov_safe(
                    own_pose,
                    distance_m=LINE_ESCAPE_FOV_BACKUP_STEP_M,
                )
            )
            if is_undo_reverse_unsafe:
                return VelocityCmd(
                    vx_mps=0.0,
                    vy_mps=undo_cmd.vy_mps,
                    wz_radps=undo_cmd.wz_radps or DEFAULT_LINE_ESCAPE_ANGULAR_RADPS,
                )

        return undo_cmd

    def _set_line_escape_telemetry(self, own_pose: Pose2D | None) -> None:
        """Updates target_pose and path during an active line escape."""
        if own_pose is None:
            self._last_target_pose = None
            self._last_path = ()
            return

        self._last_target_pose = Pose2D(
            x_m=ARENA_CENTER_X_M,
            y_m=ARENA_CENTER_Y_M,
            theta_rad=own_pose.theta_rad,
        )
        self._last_path = (
            (own_pose.x_m, own_pose.y_m),
            (ARENA_CENTER_X_M, ARENA_CENTER_Y_M),
        )

    def _finish_line_escape(self, *, now_s: float) -> None:
        """Clears escape state and excludes failed border approach so it will not loop."""
        was_approach = self._escape.from_state == PlannerState.GO_TO_APPROACH
        self._escape = _LineEscapeTracker()
        if was_approach and self._target_cube_id is not None:
            self._exclude_cube(
                self._target_cube_id,
                ExclusionReason.LINE_ESCAPE,
                now_s=now_s,
            )
            self._reset_to_idle(now_s)

    def _handle_traffic_interrupt(
        self,
        own_pose: Pose2D,
        inputs: CycleInputs,
    ) -> CycleOutput | None:
        """Applies WAIT or validated evasion override from the P2P traffic layer."""
        is_zone_critical = self._state in (
            PlannerState.DELIVER,
            PlannerState.LEAVE,
            PlannerState.RECOVER,
        )
        if is_zone_critical:
            return None

        is_yielding_after_leave = (
            self._state in (PlannerState.IDLE, PlannerState.PARKED, PlannerState.GO_TO_APPROACH)
            and self._runtime.zone_yield_until_s is not None
            and inputs.now_s < self._runtime.zone_yield_until_s
            and own_pose.x_m > self._config.leave_clear_x_m
        )
        in_cooldown = (
            self._runtime.wait_cooldown_until_s is not None
            and inputs.now_s < self._runtime.wait_cooldown_until_s
        )
        if inputs.traffic_must_wait and not in_cooldown and not is_yielding_after_leave:
            if self._state != PlannerState.WAIT:
                self._resume_state = self._state
                self._state = PlannerState.WAIT
                self._runtime.wait_started_s = inputs.now_s
            elif self._runtime.wait_started_s is None:
                self._runtime.wait_started_s = inputs.now_s

            if self._runtime.approach_last_tick_s is not None:
                self._runtime.approach_last_tick_s = inputs.now_s

            waited_s = inputs.now_s - self._runtime.wait_started_s
            if waited_s >= self._config.traffic_wait_max_s:
                self._runtime.wait_started_s = None
                self._runtime.wait_cooldown_until_s = (
                    inputs.now_s + self._config.traffic_wait_cooldown_s
                )
                self._state = self._resume_state
                self._push_plan = None
                self._runtime.plan_cube_xy = None
                self._controller.reset()
                self._record_event(
                    PlannerLogEventKind.PLAN,
                    "traffic_wait_timeout replan",
                    now_s=inputs.now_s,
                )
                return None

            self._controller.reset()
            return self._make_output(
                cmd=ZERO_VELOCITY_CMD,
                now_s=inputs.now_s,
                stall_reason=StallReason.TRAFFIC_WAIT,
            )

        self._runtime.wait_started_s = None
        if self._state == PlannerState.WAIT:
            self._state = self._resume_state

        if inputs.traffic_evasion_cmd is not None:
            if self._state == PlannerState.REQUEST_ZONE:
                return None

            self._last_target_pose = own_pose
            return self._make_output(
                cmd=inputs.traffic_evasion_cmd,
                now_s=inputs.now_s,
            )

        return None

    def _step_idle(
        self,
        own_pose: Pose2D,
        world_model: WorldModel,
        inputs: CycleInputs,
    ) -> CycleOutput:
        """Selects the lowest-cost cube of own color or transitions to PARKED."""
        self._prune_expired_exclusions(
            world_model,
            now_s=inputs.now_s,
        )
        cubes = self._available_cubes(
            world_model,
            inputs.now_s,
        )
        decision = select_target_cube(
            own_pose,
            cubes,
            inputs.now_s,
            config=self._config.mission,
            current_target_id=self._target_cube_id,
            peer_plan=inputs.peer_plan,
            excluded_ids=frozenset(self._excluded_reasons),
        )
        if decision.should_park or decision.target_cube is None or decision.push_plan is None:
            self._target_cube_id = None
            self._push_plan = None
            self._set_plan_result(
                PlanResultKind.TARGET_UNREACHABLE,
                now_s=inputs.now_s,
                detail="no_reachable_cube",
            )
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
        red_positions = tuple(
            (red.x_m, red.y_m)
            for red in world_model.cubes_by_color(CubeColor.RED, inputs.now_s)
        )
        goal_xy = push_goal_for_cube(
            self._last_cube_xy,
            self._config.mission,
        )
        contact_plan = plan_contact_and_pivot(
            (own_pose.x_m, own_pose.y_m),
            self._last_cube_xy,
            goal_xy,
            red_positions=red_positions,
            config=self._config.navigation,
        )
        chosen_plan = (
            contact_plan
            if contact_plan.mode != PushMode.UNREACHABLE
            else decision.push_plan
        )
        self._push_plan = chosen_plan
        self._runtime.pivot_target_theta_rad = chosen_plan.pivot_target_theta_rad
        self._runtime.pivot_direction = chosen_plan.pivot_direction
        self._runtime.pivot_done = chosen_plan.pivot_target_theta_rad is None
        self._runtime.pivot_started_s = None
        self._stage_idx = 0
        self._scoop_lost_since_s = None
        self._runtime.plan_cube_xy = self._last_cube_xy
        self._runtime.approach_elapsed_s = 0.0
        self._runtime.approach_last_tick_s = inputs.now_s
        self._runtime.parked_recheck_at_s = None
        self._approach_stall_since_s = None
        self._approach_stall_count = 0
        self._recover_retries = 0
        self._delivered_ok = False
        self._set_plan_result(
            PlanResultKind.OK,
            now_s=inputs.now_s,
            detail=f"target={self._target_cube_id} mode={chosen_plan.mode.value}",
        )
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
        self._prune_expired_exclusions(
            world_model,
            now_s=inputs.now_s,
        )
        cubes = self._available_cubes(
            world_model,
            inputs.now_s,
        )
        decision = select_target_cube(
            own_pose,
            cubes,
            inputs.now_s,
            config=self._config.mission,
            peer_plan=inputs.peer_plan,
            excluded_ids=frozenset(self._excluded_reasons),
        )
        if not decision.should_park and decision.target_cube is not None:
            self._state = PlannerState.IDLE
            return self._step_idle(
                own_pose,
                world_model,
                inputs,
            )

        if self._recheck_parked_exclusions(cubes, now_s=inputs.now_s):
            self._state = PlannerState.IDLE
            return self._step_idle(
                own_pose,
                world_model,
                inputs,
            )

        raw_park = self._config.mission.park_pose
        safe_theta = self._safe_transit_theta(
            own_pose,
            (raw_park.x_m, raw_park.y_m),
            desired_theta=raw_park.theta_rad,
        )
        park_pose = Pose2D(
            x_m=raw_park.x_m,
            y_m=raw_park.y_m,
            theta_rad=safe_theta,
        )
        cmd = self._drive_transit(
            own_pose,
            park_pose,
            world_model=world_model,
            inputs=inputs,
        )
        return self._make_output(
            cmd=cmd,
            now_s=inputs.now_s,
            stall_reason=StallReason.NO_CUBE if cmd == ZERO_VELOCITY_CMD else StallReason.NONE,
        )

    def _refresh_approach_progress(
        self,
        cube: CubeObservation,
        *,
        now_s: float,
    ) -> CycleOutput | None:
        """Tracks active approach duration (excluding WAIT) and invalidates drifted plans."""
        if self._runtime.approach_last_tick_s is None:
            self._runtime.approach_last_tick_s = now_s
        else:
            self._runtime.approach_elapsed_s += max(
                0.0,
                now_s - self._runtime.approach_last_tick_s,
            )
            self._runtime.approach_last_tick_s = now_s

        if self._runtime.approach_elapsed_s >= self._config.approach_max_s:
            self._exclude_cube(
                cube.cube_id,
                ExclusionReason.APPROACH_STALL,
                now_s=now_s,
            )
            return self._reset_to_idle(now_s)

        if self._runtime.plan_cube_xy is not None:
            cube_shift_m = math.hypot(
                cube.x_m - self._runtime.plan_cube_xy[0],
                cube.y_m - self._runtime.plan_cube_xy[1],
            )
            if cube_shift_m > self._config.cube_drift_replan_m:
                self._push_plan = None
                self._clear_pivot_state()
                self._stage_idx = 0
                self._approach_stall_since_s = None
                self._controller.reset()
                self._runtime.plan_cube_xy = (
                    cube.x_m,
                    cube.y_m,
                )
                self._record_event(
                    PlannerLogEventKind.PLAN,
                    f"replan_moved cube={cube.cube_id} shift={cube_shift_m:.3f}m",
                    now_s=now_s,
                )

        return None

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

        refresh_out = self._refresh_approach_progress(
            cube,
            now_s=inputs.now_s,
        )
        if refresh_out is not None:
            return refresh_out

        approach_pose = self._resolve_approach_pose(
            cube,
            world_model=world_model,
            now_s=inputs.now_s,
        )
        if approach_pose is None:
            self._exclude_cube(
                cube.cube_id,
                ExclusionReason.APPROACH_UNREACHABLE,
                now_s=inputs.now_s,
            )
            return self._reset_to_idle(inputs.now_s)

        is_aligned_with_cube = self._is_ready_for_push(
            own_pose,
            cube=cube,
            approach_pose=approach_pose,
        )
        if is_aligned_with_cube:
            self._scoop_lost_since_s = None
            self._approach_stall_since_s = None
            self._runtime.approach_elapsed_s = 0.0
            self._runtime.approach_last_tick_s = None
            self._approach_stall_count = 0
            self._runtime.pivot_started_s = inputs.now_s if self._is_pivot_pending() else None
            self._push_stage_start_xy = (
                cube.x_m,
                cube.y_m,
            )
            self._state = PlannerState.PUSH
            return self._step_push(
                own_pose,
                world_model,
                inputs,
            )

        dist_to_approach_m = math.hypot(
            approach_pose.x_m - own_pose.x_m,
            approach_pose.y_m - own_pose.y_m,
        )
        entry_heading_err_rad = abs(wrap_angle(approach_pose.theta_rad - own_pose.theta_rad))
        entry_dist_limit_m = self._config.navigation.approach_offset_m
        is_premature_scoop_contact = is_cube_in_scoop(
            own_pose,
            cube,
            config=self._config,
            max_ahead_m=self._config.navigation.border_approach_offset_m,
        ) and (
            dist_to_approach_m > entry_dist_limit_m
            or entry_heading_err_rad > self._config.deliver_max_push_heading_rad
        )
        if is_premature_scoop_contact:
            return self._retreat_from_premature_cube(
                own_pose,
                cube=cube,
                now_s=inputs.now_s,
            )

        cmd = self._drive_transit(
            own_pose,
            approach_pose,
            world_model=world_model,
            inputs=inputs,
            extra_obstacles=self._target_cube_obstacles(
                cube,
                approach_pose,
            ),
            staging_pose=self._approach_staging_pose(
                own_pose,
                cube=cube,
                approach_pose=approach_pose,
            ),
        )
        stall_output = self._handle_approach_stall(
            own_pose,
            cube,
            cmd=cmd,
            world_model=world_model,
            inputs=inputs,
        )
        if stall_output is None:
            stall_reason = (
                self._last_stall_reason if cmd == ZERO_VELOCITY_CMD else StallReason.NONE
            )
            stall_output = self._make_output(
                cmd=cmd,
                now_s=inputs.now_s,
                stall_reason=stall_reason,
            )

        return stall_output

    def _step_push(
        self,
        own_pose: Pose2D,
        world_model: WorldModel,
        inputs: CycleInputs,
    ) -> CycleOutput:
        """Executes in-place pivot when needed, then pushes straight toward stage goal."""
        cube = self._current_cube(
            world_model,
            inputs.now_s,
        )
        is_pivoting = self._is_pivot_pending()
        lateral_limit_m = (
            self._config.deliver_scoop_max_lateral_m
            if (is_pivoting or self._is_scoop_extract_stage0())
            else self._config.scoop_max_lateral_m
        )
        is_lost = cube is None or not is_cube_in_scoop(
            own_pose,
            cube,
            config=self._config,
            max_lateral_m=lateral_limit_m,
        )
        if is_lost or cube is None:
            return self._handle_scoop_loss(
                own_pose,
                inputs.now_s,
                want_zone=False,
            )

        self._scoop_lost_since_s = None
        if is_pivoting:
            pivot_out = self._step_pivot_in_place(
                own_pose,
                cube=cube,
                inputs=inputs,
            )
            if pivot_out is not None:
                return pivot_out

        if self._is_scoop_extract_stage0():
            return self._step_scoop_extract(
                own_pose,
                cube=cube,
                inputs=inputs,
            )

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
        if not is_final_stage and dist_to_stage <= self._config.stage_arrival_m:
            next_out = self._advance_push_stage(
                own_pose,
                cube=cube,
                world_model=world_model,
                inputs=inputs,
            )
        else:
            next_out = self._continue_straight_push(
                own_pose,
                cube=cube,
                stage_goal=stage_goal,
                world_model=world_model,
                inputs=inputs,
            )

        return next_out

    def _is_pivot_pending(self) -> bool:
        """Returns True when the current stage requires an in-place pivot first."""
        return (
            self._runtime.pivot_target_theta_rad is not None
            and not self._runtime.pivot_done
        )

    def _clear_pivot_state(self) -> None:
        """Resets pending in-place pivot metadata."""
        self._runtime.pivot_done = False
        self._runtime.pivot_target_theta_rad = None
        self._runtime.pivot_direction = 0
        self._runtime.pivot_started_s = None

    def _is_ready_for_push(
        self,
        own_pose: Pose2D,
        *,
        cube: CubeObservation,
        approach_pose: Pose2D,
    ) -> bool:
        """Returns True once aligned behind cube (or in contact prior to pivoting)."""
        is_standard_ready = is_at_pose(
            own_pose,
            approach_pose,
            self._config.controller,
        ) and is_cube_in_scoop(
            own_pose,
            cube,
            config=self._config,
        )
        if is_standard_ready or not self._is_pivot_pending():
            return is_standard_ready

        pos_err_m = math.hypot(
            approach_pose.x_m - own_pose.x_m,
            approach_pose.y_m - own_pose.y_m,
        )
        heading_err_rad = abs(wrap_angle(approach_pose.theta_rad - own_pose.theta_rad))
        return (
            pos_err_m <= self._config.controller.pos_deadband_m
            and heading_err_rad <= DEFAULT_PIVOT_ENTRY_HEADING_TOL_RAD
            and is_cube_in_scoop(
                own_pose,
                cube,
                config=self._config,
                max_ahead_m=DEFAULT_PIVOT_CONTACT_AHEAD_MAX_M,
                max_lateral_m=DEFAULT_PIVOT_CONTACT_LATERAL_MAX_M,
            )
        )

    def _step_pivot_in_place(
        self,
        own_pose: Pose2D,
        *,
        cube: CubeObservation,
        inputs: CycleInputs,
    ) -> CycleOutput | None:
        """Rotates purely on the robot axis until facing the next push direction."""
        target_theta = self._runtime.pivot_target_theta_rad
        if target_theta is None or self._runtime.pivot_done:
            return None

        if self._runtime.pivot_started_s is None:
            self._runtime.pivot_started_s = inputs.now_s

        if (inputs.now_s - self._runtime.pivot_started_s) >= self._config.extract_timeout_s:
            self._exclude_cube(
                cube.cube_id,
                ExclusionReason.EXTRACT_TIMEOUT,
                now_s=inputs.now_s,
            )
            return self._reset_to_idle(inputs.now_s)

        err_rad = wrap_angle(target_theta - own_pose.theta_rad)
        if abs(err_rad) <= DEFAULT_PIVOT_HEADING_TOL_RAD:
            self._runtime.pivot_done = True
            self._runtime.pivot_started_s = None
            self._push_stage_start_xy = (
                cube.x_m,
                cube.y_m,
            )
            self._runtime.plan_cube_xy = (
                cube.x_m,
                cube.y_m,
            )
            self._controller.reset()
            return None

        pivot_dir = self._runtime.pivot_direction
        sign = (
            float(pivot_dir)
            if (pivot_dir != 0 and abs(err_rad) > QUARTER_TURN_RAD)
            else (1.0 if err_rad >= 0.0 else -1.0)
        )
        min_wz = min(
            self._config.controller.min_angular_radps,
            self._config.extract_pivot_radps,
        )
        wz_mag = clamp(
            self._config.controller.kp_angular * abs(err_rad),
            min_wz,
            self._config.extract_pivot_radps,
        )
        cmd = ramp_velocity(
            self._last_cmd,
            VelocityCmd(
                vx_mps=0.0,
                vy_mps=0.0,
                wz_radps=sign * wz_mag,
            ),
            dt_s=inputs.dt_s,
            config=self._config.controller,
        )
        target_pose = Pose2D(
            x_m=own_pose.x_m,
            y_m=own_pose.y_m,
            theta_rad=target_theta,
        )
        self._last_target_pose = target_pose
        self._last_path = ((own_pose.x_m, own_pose.y_m),)
        return self._make_output(
            cmd=cmd,
            now_s=inputs.now_s,
        )

    def _advance_push_stage(
        self,
        own_pose: Pose2D,
        *,
        cube: CubeObservation,
        world_model: WorldModel,
        inputs: CycleInputs,
    ) -> CycleOutput:
        """Transitions between multi-stage push segments, pivoting in place when safe."""
        self._stage_idx += 1
        self._push_stage_start_xy = None
        self._runtime.plan_cube_xy = (
            cube.x_m,
            cube.y_m,
        )
        self._controller.reset()
        if self._push_plan is not None and self._stage_idx < len(self._push_plan.waypoints):
            next_goal_xy = self._push_plan.waypoints[self._stage_idx]
            red_positions = tuple(
                (red.x_m, red.y_m)
                for red in world_model.cubes_by_color(CubeColor.RED, inputs.now_s)
            )
            stage_pivot = find_stage_pivot(
                own_pose,
                next_goal_xy,
                red_positions,
                config=self._config.navigation,
            )
            if stage_pivot is not None:
                target_theta, pivot_dir = stage_pivot
                self._runtime.pivot_target_theta_rad = target_theta
                self._runtime.pivot_direction = pivot_dir
                self._runtime.pivot_done = False
                self._runtime.pivot_started_s = inputs.now_s
                pivot_out = self._step_pivot_in_place(
                    own_pose,
                    cube=cube,
                    inputs=inputs,
                )
                if pivot_out is not None:
                    return pivot_out

                return self._continue_straight_push(
                    own_pose,
                    cube=cube,
                    stage_goal=next_goal_xy,
                    world_model=world_model,
                    inputs=inputs,
                )

        self._clear_pivot_state()
        self._runtime.pivot_done = True
        self._state = PlannerState.GO_TO_APPROACH
        return self._make_output(
            cmd=ZERO_VELOCITY_CMD,
            now_s=inputs.now_s,
            stall_reason=StallReason.STAGE_TRANSITION,
        )

    def _continue_straight_push(
        self,
        own_pose: Pose2D,
        *,
        cube: CubeObservation,
        stage_goal: Point2D,
        world_model: WorldModel,
        inputs: CycleInputs,
    ) -> CycleOutput:
        """Steers non-holonomic forward push toward stage_goal without lateral slip."""
        if self._push_stage_start_xy is None:
            self._push_stage_start_xy = (
                cube.x_m,
                cube.y_m,
            )

        cte_m = compute_cross_track_error_m(
            (cube.x_m, cube.y_m),
            self._push_stage_start_xy,
            stage_goal,
        )
        if abs(cte_m) > self._config.push_max_cross_track_m:
            self._push_plan = None
            self._push_stage_start_xy = None
            self._controller.reset()
            self._state = PlannerState.GO_TO_APPROACH
            return self._step_go_to_approach(
                own_pose,
                world_model,
                inputs,
            )

        target_pose = self._compute_cube_steered_pose(
            cube,
            stage_goal,
            cte_m=cte_m,
        )
        heading_err_rad = wrap_angle(target_pose.theta_rad - own_pose.theta_rad)
        wz_radps = clamp(
            self._config.controller.kp_angular * heading_err_rad,
            -self._config.push_max_angular_radps,
            self._config.push_max_angular_radps,
        )
        turn_ratio = abs(wz_radps) / max(
            POINT_EPSILON_M,
            self._config.push_max_angular_radps,
        )
        turn_scale = max(
            PUSH_TURN_SLOW_MIN_SCALE,
            1.0 - (1.0 - PUSH_TURN_SLOW_MIN_SCALE) * turn_ratio,
        )
        desired_cmd = VelocityCmd(
            vx_mps=self._config.push_speed_mps * turn_scale,
            vy_mps=0.0,
            wz_radps=wz_radps,
        )
        cmd = ramp_velocity(
            self._last_cmd,
            desired_cmd,
            dt_s=inputs.dt_s,
            config=self._config.controller,
        )
        self._last_target_pose = target_pose
        self._last_path = (
            (own_pose.x_m, own_pose.y_m),
            stage_goal,
        )
        return self._make_output(
            cmd=cmd,
            now_s=inputs.now_s,
        )

    def _compute_cube_steered_pose(
        self,
        cube: CubeObservation,
        stage_goal: Point2D,
        *,
        cte_m: float,
    ) -> Pose2D:
        """Steers PUSH from cube -> stage_goal, correcting cross-track cube drift."""
        cube_heading = wrap_angle(
            math.atan2(
                stage_goal[1] - cube.y_m,
                stage_goal[0] - cube.x_m,
            )
        )
        cte_corr_rad = clamp(
            self._config.push_cte_gain_rad_per_m * cte_m,
            -self._config.push_max_cte_corr_rad,
            self._config.push_max_cte_corr_rad,
        )
        steer_heading = wrap_angle(cube_heading - cte_corr_rad)
        return Pose2D(
            x_m=stage_goal[0],
            y_m=stage_goal[1],
            theta_rad=steer_heading,
        )

    def _step_request_zone(
        self,
        own_pose: Pose2D,
        world_model: WorldModel,
        inputs: CycleInputs,
    ) -> CycleOutput:
        """Aligns before requesting Perry's lease, then waits for grant at pre-zone."""
        cube = self._current_cube(
            world_model,
            inputs.now_s,
        )
        if cube is None:
            return self._reset_to_idle(inputs.now_s)

        self._last_target_pose = own_pose
        self._last_path = ((own_pose.x_m, own_pose.y_m),)

        has_camera_pose = self._last_estimated_state.source == PoseSource.CAMERA
        if has_camera_pose and inputs.zone_ready and inputs.zone_granted:
            self._enter_deliver(
                own_pose,
                cube,
                inputs=inputs,
            )
            return self._dispatch_state(
                own_pose,
                world_model,
                inputs,
            )

        slot_xy = self._resolve_delivery_slot(inputs)
        slot_heading = wrap_angle(
            math.atan2(
                slot_xy[1] - cube.y_m,
                slot_xy[0] - cube.x_m,
            )
        )
        in_scoop = is_cube_in_scoop(
            own_pose,
            cube,
            config=self._config,
            max_lateral_m=self._config.deliver_scoop_max_lateral_m,
        )
        is_aligned = (
            abs(wrap_angle(slot_heading - own_pose.theta_rad)) <= self._config.deliver_realign_rad
            and abs(wrap_angle(own_pose.theta_rad)) <= self._config.deliver_max_zone_angle_rad
        )
        if not inputs.zone_granted and not (in_scoop and is_aligned):
            return self._align_before_zone_request(
                own_pose,
                in_scoop=in_scoop,
                slot_heading=slot_heading,
                world_model=world_model,
                inputs=inputs,
            )

        self._controller.reset()
        return self._make_output(
            cmd=ZERO_VELOCITY_CMD,
            now_s=inputs.now_s,
            want_zone=inputs.zone_ready,
            stall_reason=StallReason.ZONE_DENIED,
        )

    def _align_before_zone_request(
        self,
        own_pose: Pose2D,
        *,
        in_scoop: bool,
        slot_heading: float,
        world_model: WorldModel,
        inputs: CycleInputs,
    ) -> CycleOutput:
        """Pivots in place toward the delivery slot before asking for a zone lease."""
        red_obs = tuple(
            (red.x_m, red.y_m, self._config.navigation.red_transit_radius_m)
            for red in world_model.cubes_by_color(CubeColor.RED, inputs.now_s)
        )
        can_slot_pivot = (
            in_scoop
            and abs(wrap_angle(slot_heading)) <= self._config.deliver_max_zone_angle_rad
        )
        pivot = (
            best_safe_pivot_delta(
                own_pose,
                slot_heading,
                red_obs=red_obs,
                config=self._config.navigation,
            )
            if can_slot_pivot
            else None
        )
        if pivot is None:
            self._push_plan = None
            self._clear_pivot_state()
            self._controller.reset()
            self._state = PlannerState.GO_TO_APPROACH
            return self._make_output(
                cmd=ZERO_VELOCITY_CMD,
                now_s=inputs.now_s,
                want_zone=False,
                stall_reason=StallReason.STAGE_TRANSITION,
            )

        err_rad, pivot_dir = pivot
        sign = float(pivot_dir) if (pivot_dir != 0 and abs(err_rad) > QUARTER_TURN_RAD) else (
            1.0 if err_rad >= 0.0 else -1.0
        )
        min_wz = min(
            self._config.controller.min_angular_radps,
            self._config.extract_pivot_radps,
        )
        wz_mag = clamp(
            self._config.controller.kp_angular * abs(err_rad),
            min_wz,
            self._config.extract_pivot_radps,
        )
        cmd = ramp_velocity(
            self._last_cmd,
            VelocityCmd(
                vx_mps=0.0,
                vy_mps=0.0,
                wz_radps=sign * wz_mag,
            ),
            dt_s=inputs.dt_s,
            config=self._config.controller,
        )
        return self._make_output(
            cmd=cmd,
            now_s=inputs.now_s,
            want_zone=False,
        )

    def _is_deliver_point_safe(self, point_xy: Point2D) -> bool:
        """Returns True when point_xy stays inside realignment border margin or zone."""
        return is_inside_virtual_margin(
            point_xy,
            margin_m=self._config.deliver_realign_margin_m,
            allow_zone_entry=True,
        )

    def _is_deliver_corridor_safe(self, own_pose: Pose2D) -> bool:
        """Returns True while pushing toward the open delivery slot without wall collision."""
        min_y = self._config.deliver_side_wall_margin_m
        max_y = ARENA_HEIGHT_M - self._config.deliver_side_wall_margin_m
        return own_pose.x_m < ZONE_MAX_X_M and min_y <= own_pose.y_m <= max_y

    def _is_cube_deep_in_zone(self, cube: CubeObservation) -> bool:
        """Returns True when the observed cube sits past the green line, not on the border."""
        is_deep_x = cube.x_m >= ZONE_GREEN_LINE_X_M + self._config.deliver_cube_depth_m
        is_within_y = ZONE_MIN_Y_M <= cube.y_m <= ZONE_MAX_Y_M
        return is_deep_x and is_within_y

    def _can_realign_safely(
        self,
        own_pose: Pose2D,
        cube: CubeObservation,
        slot_xy: Point2D,
    ) -> bool:
        """Returns True when DELIVER backoff and approach keep border and rear FOV margins."""
        backoff_xy = (
            own_pose.x_m - self._config.recover_backup_m * math.cos(own_pose.theta_rad),
            own_pose.y_m - self._config.recover_backup_m * math.sin(own_pose.theta_rad),
        )
        approach_pose = compute_approach_pose(
            (cube.x_m, cube.y_m),
            slot_xy,
            offset_m=self._config.navigation.approach_offset_m,
        )
        return (
            self._is_deliver_point_safe(backoff_xy)
            and self._is_deliver_point_safe((approach_pose.x_m, approach_pose.y_m))
            and self._is_reverse_pose_fov_safe(
                own_pose,
                distance_m=self._config.recover_backup_m,
            )
        )

    def _abort_deliver_to_leave(
        self,
        own_pose: Pose2D,
        world_model: WorldModel,
        inputs: CycleInputs,
        *,
        delivered_ok: bool = False,
    ) -> CycleOutput:
        """Ends DELIVER cleanly into LEAVE, releasing immediately when outside."""
        self._delivered_ok = delivered_ok
        self._runtime.deliver_stall_since_s = None
        self._controller.reset()
        self._state = PlannerState.LEAVE
        return self._step_leave(
            own_pose,
            world_model,
            inputs,
        )

    def _enter_deliver(
        self,
        own_pose: Pose2D,
        cube: CubeObservation,
        *,
        inputs: CycleInputs,
    ) -> None:
        """Enters DELIVER, enforcing front-facing alignment toward the delivery slot."""
        slot_xy = self._resolve_delivery_slot(inputs)
        slot_heading = wrap_angle(
            math.atan2(
                slot_xy[1] - cube.y_m,
                slot_xy[0] - cube.x_m,
            )
        )
        heading_err_rad = abs(wrap_angle(slot_heading - own_pose.theta_rad))
        zone_angle_rad = abs(wrap_angle(own_pose.theta_rad))
        self._scoop_lost_since_s = None
        self._deliver_occlusion_since_s = None
        self._runtime.deliver_stall_since_s = None
        self._controller.reset()
        self._last_cmd = ZERO_VELOCITY_CMD
        in_scoop = is_cube_in_scoop(
            own_pose,
            cube,
            config=self._config,
            max_lateral_m=self._config.deliver_scoop_max_lateral_m,
        )
        needs_realign = (
            heading_err_rad > self._config.deliver_realign_rad
            or zone_angle_rad > self._config.deliver_max_zone_angle_rad
        )
        if needs_realign:
            can_realign_direction = zone_angle_rad <= self._config.deliver_curve_max_rad
            if can_realign_direction and self._can_realign_safely(own_pose, cube, slot_xy):
                self._deliver_phase = DeliverPhase.ALIGN_BACKOFF
                self._deliver_backoff_start = own_pose
                self._deliver_had_cube_in_scoop = False
                self._state = PlannerState.DELIVER
                return

            can_straight_entry = (
                in_scoop
                and heading_err_rad <= self._config.deliver_curve_max_rad
                and zone_angle_rad <= self._config.deliver_max_zone_angle_rad
            )
            if can_straight_entry:
                self._deliver_phase = DeliverPhase.STRAIGHT_PUSH
                self._deliver_backoff_start = None
                self._deliver_had_cube_in_scoop = True
                self._state = PlannerState.DELIVER
                return

            self._delivered_ok = False
            self._deliver_phase = DeliverPhase.STRAIGHT_PUSH
            self._deliver_backoff_start = None
            self._deliver_had_cube_in_scoop = False
            self._state = PlannerState.LEAVE
            return

        self._deliver_phase = DeliverPhase.STRAIGHT_PUSH
        self._deliver_backoff_start = None
        self._deliver_had_cube_in_scoop = in_scoop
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

    def _deliver_push_end_x(self, slot_xy: Point2D) -> float:
        """Returns the robot-center x limit where the pushed cube is inside the zone."""
        return min(
            slot_xy[0] - self._config.deliver_scoop_reach_m,
            self._config.deliver_max_robot_x_m,
        )

    def _step_deliver(
        self,
        own_pose: Pose2D,
        world_model: WorldModel,
        inputs: CycleInputs,
    ) -> CycleOutput:
        """Aligns within safe margin if needed, then pushes cube into the slot."""
        cube = self._current_cube(
            world_model,
            inputs.now_s,
        )
        if cube is not None and self._is_cube_deep_in_zone(cube):
            return self._abort_deliver_to_leave(
                own_pose,
                world_model,
                inputs,
                delivered_ok=True,
            )

        slot_xy = self._resolve_delivery_slot(inputs)
        if cube is None:
            can_finish_occluded = (
                self._deliver_phase == DeliverPhase.STRAIGHT_PUSH
                and self._deliver_had_cube_in_scoop
            )
            if can_finish_occluded:
                return self._step_deliver_straight_push(
                    own_pose,
                    None,
                    slot_xy=slot_xy,
                    world_model=world_model,
                    inputs=inputs,
                )

            return self._abort_deliver_to_leave(
                own_pose,
                world_model,
                inputs,
                delivered_ok=False,
            )

        if self._deliver_phase == DeliverPhase.ALIGN_BACKOFF:
            return self._step_deliver_backoff(
                own_pose,
                cube,
                slot_xy=slot_xy,
                world_model=world_model,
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

    def _step_deliver_backoff(
        self,
        own_pose: Pose2D,
        cube: CubeObservation,
        *,
        slot_xy: Point2D,
        world_model: WorldModel,
        inputs: CycleInputs,
    ) -> CycleOutput:
        """Backs straight away from the cube while staying inside border_margin_m."""
        if self._deliver_backoff_start is None:
            self._deliver_backoff_start = own_pose

        if not self._is_deliver_corridor_safe(own_pose):
            return self._abort_deliver_to_leave(
                own_pose,
                world_model,
                inputs,
                delivered_ok=False,
            )

        backed_m = math.hypot(
            own_pose.x_m - self._deliver_backoff_start.x_m,
            own_pose.y_m - self._deliver_backoff_start.y_m,
        )
        if backed_m >= self._config.recover_backup_m:
            approach_pose = compute_approach_pose(
                (cube.x_m, cube.y_m),
                slot_xy,
                offset_m=self._config.navigation.approach_offset_m,
            )
            if not self._is_deliver_point_safe((approach_pose.x_m, approach_pose.y_m)):
                return self._abort_deliver_to_leave(
                    own_pose,
                    world_model,
                    inputs,
                    delivered_ok=False,
                )

            self._deliver_backoff_start = None
            self._controller.reset()
            self._deliver_phase = DeliverPhase.ALIGN_APPROACH
            return self._make_output(
                cmd=ZERO_VELOCITY_CMD,
                now_s=inputs.now_s,
                want_zone=True,
            )

        red_cubes = world_model.cubes_by_color(
            CubeColor.RED,
            inputs.now_s,
        )
        is_reverse_blocked = not self._is_reverse_pose_fov_safe(
            own_pose,
            distance_m=LINE_ESCAPE_FOV_BACKUP_STEP_M,
        ) or self._has_red_in_motion_cone(
            own_pose,
            move_dir_rad=wrap_angle(own_pose.theta_rad + math.pi),
            red_cubes=red_cubes,
        )
        if is_reverse_blocked:
            return self._abort_deliver_to_leave(
                own_pose,
                world_model,
                inputs,
                delivered_ok=False,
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
        """Moves behind the cube along the slot heading without leaving border_margin_m."""
        approach_pose = compute_approach_pose(
            (cube.x_m, cube.y_m),
            slot_xy,
            offset_m=self._config.navigation.approach_offset_m,
        )
        if not self._is_deliver_point_safe((approach_pose.x_m, approach_pose.y_m)):
            return self._abort_deliver_to_leave(
                own_pose,
                world_model,
                inputs,
                delivered_ok=False,
            )

        is_aligned = is_at_pose(
            own_pose,
            approach_pose,
            self._config.controller,
        ) and is_cube_in_scoop(
            own_pose,
            cube,
            config=self._config,
            max_lateral_m=self._config.deliver_scoop_max_lateral_m,
        )
        if is_aligned:
            self._scoop_lost_since_s = None
            self._deliver_occlusion_since_s = None
            self._deliver_had_cube_in_scoop = True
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
            extra_obstacles=self._target_cube_obstacles(
                cube,
                approach_pose,
            ),
        )
        if self._last_plan_result.status == PlanResultKind.NO_PATH:
            return self._abort_deliver_to_leave(
                own_pose,
                world_model,
                inputs,
                delivered_ok=False,
            )

        if cmd == ZERO_VELOCITY_CMD:
            if self._runtime.deliver_stall_since_s is None:
                self._runtime.deliver_stall_since_s = inputs.now_s
            else:
                stalled_s = inputs.now_s - self._runtime.deliver_stall_since_s
                if stalled_s >= DEFAULT_DELIVER_STALL_TIMEOUT_S:
                    return self._abort_deliver_to_leave(
                        own_pose,
                        world_model,
                        inputs,
                        delivered_ok=False,
                    )
        else:
            self._runtime.deliver_stall_since_s = None

        stall_reason = (
            self._last_stall_reason if cmd == ZERO_VELOCITY_CMD else StallReason.NONE
        )
        return self._make_output(
            cmd=cmd,
            now_s=inputs.now_s,
            want_zone=True,
            stall_reason=stall_reason,
        )

    def _step_deliver_straight_push(
        self,
        own_pose: Pose2D,
        cube: CubeObservation | None,
        *,
        slot_xy: Point2D,
        world_model: WorldModel,
        inputs: CycleInputs,
    ) -> CycleOutput:
        """Pushes the cube straight to push_end_x, tolerating overhead occlusion."""
        has_visibly_outside_cube = (
            cube is not None
            and cube.x_m < ZONE_GREEN_LINE_X_M + self._config.deliver_cube_depth_m
        )
        push_limit_x = (
            min(
                max(slot_xy[0], self._deliver_push_end_x(slot_xy)),
                ZONE_MAX_X_M - DELIVER_FINAL_PUSH_MARGIN_M,
            )
            if has_visibly_outside_cube
            else self._deliver_push_end_x(slot_xy)
        )
        if own_pose.x_m >= push_limit_x:
            is_delivered = (
                cube is None and self._deliver_had_cube_in_scoop
            ) or (cube is not None and is_cube_in_delivery_zone(cube))
            return self._abort_deliver_to_leave(
                own_pose,
                world_model,
                inputs,
                delivered_ok=is_delivered,
            )

        if not self._is_deliver_corridor_safe(own_pose):
            return self._abort_deliver_to_leave(
                own_pose,
                world_model,
                inputs,
                delivered_ok=False,
            )

        red_cubes = world_model.cubes_by_color(
            CubeColor.RED,
            inputs.now_s,
        )
        is_reverse_blocked = not self._is_reverse_pose_fov_safe(
            own_pose,
            distance_m=LINE_ESCAPE_FOV_BACKUP_STEP_M,
        ) or self._has_red_in_motion_cone(
            own_pose,
            move_dir_rad=wrap_angle(own_pose.theta_rad + math.pi),
            red_cubes=red_cubes,
        )
        if is_reverse_blocked:
            return self._abort_deliver_to_leave(
                own_pose,
                world_model,
                inputs,
                delivered_ok=False,
            )

        early_out = self._check_deliver_scoop_status(
            own_pose,
            cube,
            world_model=world_model,
            inputs=inputs,
        )
        if early_out is not None:
            return early_out

        slot_heading = wrap_angle(
            math.atan2(
                slot_xy[1] - own_pose.y_m,
                slot_xy[0] - own_pose.x_m,
            )
        )
        heading_err_rad = wrap_angle(slot_heading - own_pose.theta_rad)
        is_facing_away = (
            abs(wrap_angle(own_pose.theta_rad)) > self._config.deliver_max_zone_angle_rad
            or abs(heading_err_rad) > self._config.deliver_curve_max_rad
        )
        if is_facing_away:
            return self._abort_deliver_to_leave(
                own_pose,
                world_model,
                inputs,
                delivered_ok=False,
            )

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

    def _check_deliver_scoop_status(
        self,
        own_pose: Pose2D,
        cube: CubeObservation | None,
        *,
        world_model: WorldModel,
        inputs: CycleInputs,
    ) -> CycleOutput | None:
        """Distinguishes overhead cube occlusion from visible sideways scoop slip."""
        in_scoop = cube is not None and is_cube_in_scoop(
            own_pose,
            cube,
            config=self._config,
            max_lateral_m=self._config.deliver_scoop_max_lateral_m,
            max_ahead_m=self._config.deliver_scoop_max_ahead_m,
        )
        if in_scoop:
            self._deliver_had_cube_in_scoop = True
            self._scoop_lost_since_s = None
            self._deliver_occlusion_since_s = None
            return None

        is_occluded = self._deliver_had_cube_in_scoop and is_cube_missing_or_behind_scoop(
            own_pose,
            cube,
            config=self._config,
        )
        if is_occluded:
            if self._deliver_occlusion_since_s is None:
                self._deliver_occlusion_since_s = inputs.now_s

            occluded_s = inputs.now_s - self._deliver_occlusion_since_s
            if occluded_s >= self._config.deliver_occlusion_timeout_s:
                return self._abort_deliver_to_leave(
                    own_pose,
                    world_model,
                    inputs,
                    delivered_ok=False,
                )

            return None

        if cube is not None:
            self._deliver_had_cube_in_scoop = False

        return self._handle_scoop_loss(
            own_pose,
            inputs.now_s,
            want_zone=True,
        )

    def _step_leave(
        self,
        own_pose: Pose2D,
        world_model: WorldModel,
        inputs: CycleInputs,
    ) -> CycleOutput:
        """Clears the zone entrance before exiting, releasing aborted leases at once."""
        in_zone = world_model.is_own_in_zone(inputs.now_s)
        is_outside_funnel = (
            own_pose.y_m < ZONE_MIN_Y_M - ZONE_EXIT_CORRIDOR_MARGIN_M
            or own_pose.y_m > ZONE_MAX_Y_M + ZONE_EXIT_CORRIDOR_MARGIN_M
        )
        is_physically_clear = not in_zone and (
            own_pose.x_m <= self._config.leave_clear_x_m
            or (is_outside_funnel and own_pose.x_m <= PRE_ZONE_X_M + DEFAULT_PRE_ZONE_TOLERANCE_M)
        )
        if is_physically_clear:
            delivered_color = (
                self._config.mission.target_color if self._delivered_ok else None
            )
            self._target_cube_id = None
            self._last_cube_xy = None
            self._push_plan = None
            self._clear_pivot_state()
            self._push_stage_start_xy = None
            self._deliver_phase = DeliverPhase.STRAIGHT_PUSH
            self._deliver_backoff_start = None
            self._deliver_had_cube_in_scoop = False
            self._deliver_occlusion_since_s = None
            self._scoop_lost_since_s = None
            self._delivered_ok = False
            self._runtime.zone_yield_until_s = inputs.now_s + ZONE_EXIT_YIELD_S
            self._last_target_pose = None
            self._last_path = ()
            self._controller.reset()
            self._state = PlannerState.IDLE
            return self._make_output(
                cmd=ZERO_VELOCITY_CMD,
                now_s=inputs.now_s,
                release_zone=True,
                delivered_color=delivered_color,
                stall_reason=StallReason.NO_CUBE,
            )

        exit_cmd, target_pose = self._leave_exit_cmd(
            own_pose,
            world_model=world_model,
            inputs=inputs,
        )
        self._last_target_pose = target_pose
        self._last_path = (
            (own_pose.x_m, own_pose.y_m),
            (target_pose.x_m, target_pose.y_m),
        )
        release_aborted = not self._delivered_ok and not in_zone
        return self._make_output(
            cmd=exit_cmd,
            now_s=inputs.now_s,
            want_zone=not release_aborted,
            release_zone=release_aborted,
        )

    def _leave_exit_cmd(
        self,
        own_pose: Pose2D,
        *,
        world_model: WorldModel,
        inputs: CycleInputs,
    ) -> tuple[VelocityCmd, Pose2D]:
        """Computes reverse exit velocity, sidestepping clear of the funnel if blocked."""
        red_cubes = world_model.cubes_by_color(
            CubeColor.RED,
            inputs.now_s,
        )
        rev_theta = wrap_angle(own_pose.theta_rad + math.pi)
        peer_pose = world_model.peer_pose(inputs.now_s)
        is_peer_behind = (
            peer_pose is not None
            and peer_pose.x_m < own_pose.x_m
            and math.hypot(peer_pose.x_m - own_pose.x_m, peer_pose.y_m - own_pose.y_m)
            < ROBOT_SAFETY_RADIUS_M + self._config.navigation.approach_offset_m
        )
        can_reverse = (
            self._is_reverse_pose_fov_safe(own_pose, distance_m=LINE_ESCAPE_FOV_BACKUP_STEP_M)
            and not self._has_red_in_motion_cone(
                own_pose,
                move_dir_rad=rev_theta,
                red_cubes=red_cubes,
            )
            and not is_peer_behind
        )
        if can_reverse:
            return (
                VelocityCmd(
                    vx_mps=-self._config.leave_speed_mps,
                    vy_mps=0.0,
                    wz_radps=0.0,
                ),
                Pose2D(
                    x_m=self._config.leave_clear_x_m,
                    y_m=own_pose.y_m,
                    theta_rad=own_pose.theta_rad,
                ),
            )

        y_dir = -1.0 if own_pose.y_m <= ARENA_CENTER_Y_M else 1.0
        target_y = (
            ZONE_MIN_Y_M - ZONE_EXIT_CORRIDOR_MARGIN_M
            if y_dir < 0.0
            else ZONE_MAX_Y_M + ZONE_EXIT_CORRIDOR_MARGIN_M
        )
        world_vy = y_dir * DEFAULT_SIDESTEP_SPEED_MPS
        cos_theta = math.cos(own_pose.theta_rad)
        sin_theta = math.sin(own_pose.theta_rad)
        return (
            VelocityCmd(
                vx_mps=sin_theta * world_vy,
                vy_mps=cos_theta * world_vy,
                wz_radps=0.0,
            ),
            Pose2D(
                x_m=own_pose.x_m,
                y_m=target_y,
                theta_rad=own_pose.theta_rad,
            ),
        )

    def _step_recover(
        self,
        own_pose: Pose2D,
        world_model: WorldModel,
        inputs: CycleInputs,
    ) -> CycleOutput:
        """Backs up straight when rear corners stay in FOV, else re-approaches or excludes."""
        if self._recover_start_pose is None:
            self._recover_start_pose = own_pose

        backed_m = math.hypot(
            own_pose.x_m - self._recover_start_pose.x_m,
            own_pose.y_m - self._recover_start_pose.y_m,
        )
        next_step_xy = (
            own_pose.x_m - LINE_ESCAPE_FOV_BACKUP_STEP_M * math.cos(own_pose.theta_rad),
            own_pose.y_m - LINE_ESCAPE_FOV_BACKUP_STEP_M * math.sin(own_pose.theta_rad),
        )
        is_step_fov_ok = self._is_reverse_pose_fov_safe(
            own_pose,
            distance_m=LINE_ESCAPE_FOV_BACKUP_STEP_M,
        )
        is_step_border_ok = (
            self._config.navigation.outer_excursion_m > 0.0
            or is_inside_virtual_margin(
                next_step_xy,
                margin_m=self._config.navigation.border_margin_m,
            )
        )
        is_step_red_ok = not self._has_red_in_motion_cone(
            own_pose,
            move_dir_rad=wrap_angle(own_pose.theta_rad + math.pi),
            red_cubes=world_model.cubes_by_color(
                CubeColor.RED,
                inputs.now_s,
            ),
        )
        should_finish_recover = backed_m >= self._config.recover_backup_m or not (
            is_step_fov_ok and is_step_border_ok and is_step_red_ok
        )
        if should_finish_recover:
            self._recover_start_pose = None
            self._controller.reset()
            if self._recover_retries > self._config.max_recover_retries:
                if self._target_cube_id is not None:
                    self._exclude_cube(
                        self._target_cube_id,
                        ExclusionReason.RECOVER_LIMIT,
                        now_s=inputs.now_s,
                    )
                return self._reset_to_idle(inputs.now_s)

            self._state = PlannerState.GO_TO_APPROACH
            return self._make_output(
                cmd=ZERO_VELOCITY_CMD,
                now_s=inputs.now_s,
                stall_reason=StallReason.STAGE_TRANSITION,
            )

        reverse_cmd = VelocityCmd(
            vx_mps=-self._config.leave_speed_mps,
            vy_mps=0.0,
            wz_radps=0.0,
        )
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
            stall_reason=StallReason.SCOOP_LOSS_WAIT,
        )

    def _enter_recover(
        self,
        own_pose: Pose2D,
        now_s: float,
    ) -> CycleOutput:
        """Starts a recovery backup after a cube slips off the scoop."""
        self._controller.reset()
        self._push_stage_start_xy = None
        self._deliver_phase = DeliverPhase.STRAIGHT_PUSH
        self._deliver_backoff_start = None
        self._deliver_had_cube_in_scoop = False
        self._deliver_occlusion_since_s = None
        self._scoop_lost_since_s = None
        self._runtime.extract_started_s = None
        self._clear_pivot_state()
        self._runtime.approach_elapsed_s = 0.0
        self._runtime.approach_last_tick_s = None
        self._recover_start_pose = own_pose
        self._recover_retries += 1
        self._state = PlannerState.RECOVER
        return self._make_output(
            cmd=ZERO_VELOCITY_CMD,
            now_s=now_s,
        )

    def _reset_to_idle(self, now_s: float) -> CycleOutput:
        """Clears the current target cube and returns to IDLE."""
        self._target_cube_id = None
        self._last_cube_xy = None
        self._push_plan = None
        self._push_stage_start_xy = None
        self._stage_idx = 0
        self._deliver_phase = DeliverPhase.STRAIGHT_PUSH
        self._deliver_backoff_start = None
        self._deliver_had_cube_in_scoop = False
        self._deliver_occlusion_since_s = None
        self._scoop_lost_since_s = None
        self._runtime.extract_started_s = None
        self._clear_pivot_state()
        self._runtime.approach_elapsed_s = 0.0
        self._runtime.approach_last_tick_s = None
        self._runtime.wait_started_s = None
        self._runtime.wait_cooldown_until_s = None
        self._runtime.plan_cube_xy = None
        self._approach_stall_since_s = None
        self._approach_stall_count = 0
        self._recover_start_pose = None
        self._last_target_pose = None
        self._last_path = ()
        self._controller.reset()
        self._state = PlannerState.IDLE
        return self._make_output(
            cmd=ZERO_VELOCITY_CMD,
            now_s=now_s,
            stall_reason=StallReason.NO_CUBE,
        )

    def _current_cube(
        self,
        world_model: WorldModel,
        now_s: float,
    ) -> CubeObservation | None:
        """Looks up the pursued cube ID, falling back to nearest same-color re-ID."""
        if self._target_cube_id is None:
            return None

        cube = self._lookup_cube_by_id(
            self._target_cube_id,
            world_model=world_model,
            now_s=now_s,
        )
        if cube is not None:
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
        candidates = self._available_cubes_by_color(
            self._config.mission.target_color,
            world_model=world_model,
            now_s=now_s,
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
                for red in world_model.cubes_by_color(CubeColor.RED, now_s)
            )
            goal_xy = push_goal_for_cube(
                (cube.x_m, cube.y_m),
                self._config.mission,
            )
            own_pose = world_model.own_pose(now_s)
            plan = (
                plan_contact_and_pivot(
                    (own_pose.x_m, own_pose.y_m),
                    (cube.x_m, cube.y_m),
                    goal_xy,
                    red_positions=red_positions,
                    config=self._config.navigation,
                )
                if own_pose is not None
                else PushPlan(
                    mode=PushMode.UNREACHABLE,
                    approach_pose=None,
                    waypoints=(),
                )
            )
            if plan.mode == PushMode.UNREACHABLE:
                plan = plan_push(
                    (cube.x_m, cube.y_m),
                    goal_xy,
                    red_positions,
                    config=self._config.navigation,
                )
            self._push_plan = plan
            self._runtime.pivot_target_theta_rad = plan.pivot_target_theta_rad
            self._runtime.pivot_direction = plan.pivot_direction
            self._runtime.pivot_done = plan.pivot_target_theta_rad is None
            self._runtime.pivot_started_s = None
            self._runtime.plan_cube_xy = (
                cube.x_m,
                cube.y_m,
            )
            self._stage_idx = 0

        if self._push_plan.mode == PushMode.UNREACHABLE or not self._push_plan.waypoints:
            fail_count = self._runtime.unreachable_counts.get(cube.cube_id, 0) + 1
            self._runtime.unreachable_counts[cube.cube_id] = fail_count
            self._set_plan_result(
                PlanResultKind.TARGET_UNREACHABLE,
                now_s=now_s,
                detail=f"cube={cube.cube_id} count={fail_count}",
            )
            if fail_count >= UNREACHABLE_EXCLUDE_THRESHOLD:
                self._exclude_cube(
                    cube.cube_id,
                    ExclusionReason.APPROACH_UNREACHABLE,
                    now_s=now_s,
                )
            return None

        clamped_idx = min(
            self._stage_idx,
            len(self._push_plan.waypoints) - 1,
        )
        return self._push_plan.waypoints[clamped_idx]

    def _resolve_approach_pose(
        self,
        cube: CubeObservation,
        *,
        world_model: WorldModel,
        now_s: float,
    ) -> Pose2D | None:
        """Resolves a border-safe approach pose, replanning once if stage drift invalidates it."""
        stage_goal = self._active_stage_goal(
            cube,
            world_model,
            now_s,
        )
        if stage_goal is None:
            return None

        approach_pose = self._active_approach_pose(
            cube,
            stage_goal,
        )
        is_pickup_stage = (
            self._is_border_sweep_stage0()
            or self._is_pivot_pending()
            or self._is_scoop_extract_stage0()
        )
        approach_margin = (
            self._config.navigation.border_pickup_margin_m
            if is_pickup_stage
            else self._config.navigation.border_margin_m
        )
        if self._is_approach_in_bounds(approach_pose, margin_m=approach_margin):
            return approach_pose

        self._push_plan = None
        self._clear_pivot_state()
        stage_goal = self._active_stage_goal(
            cube,
            world_model,
            now_s,
        )
        if stage_goal is None:
            return None

        retry_pose = self._active_approach_pose(
            cube,
            stage_goal,
        )
        retry_pickup_stage = (
            self._is_border_sweep_stage0()
            or self._is_pivot_pending()
            or self._is_scoop_extract_stage0()
        )
        retry_margin = (
            self._config.navigation.border_pickup_margin_m
            if retry_pickup_stage
            else self._config.navigation.border_margin_m
        )
        if not self._is_approach_in_bounds(retry_pose, margin_m=retry_margin):
            return None

        return retry_pose

    def _is_approach_in_bounds(
        self,
        pose: Pose2D,
        *,
        margin_m: float,
    ) -> bool:
        """Returns True when approach stays inside bounds and keeps rear visible in camera."""
        point_xy = (pose.x_m, pose.y_m)
        if self._config.navigation.outer_excursion_m > 0.0:
            return is_inside_virtual_margin(
                point_xy,
                bounds=self._config.navigation.outer_bounds(),
            )

        return is_inside_virtual_margin(point_xy, margin_m=margin_m) and (
            is_rear_clear_for_camera(pose)
        )

    def _approach_staging_pose(
        self,
        own_pose: Pose2D,
        *,
        cube: CubeObservation,
        approach_pose: Pose2D,
    ) -> Pose2D | None:
        """Returns a wider staging pose behind approach_pose if orbiting around the cube."""
        approach_dist_m = math.hypot(
            own_pose.x_m - approach_pose.x_m,
            own_pose.y_m - approach_pose.y_m,
        )
        if approach_dist_m <= DEFAULT_APPROACH_FINAL_DIST_M:
            return None

        seg_dx = approach_pose.x_m - own_pose.x_m
        seg_dy = approach_pose.y_m - own_pose.y_m
        seg_len_sq = seg_dx * seg_dx + seg_dy * seg_dy
        if seg_len_sq <= POINT_EPSILON_M * POINT_EPSILON_M:
            return None

        proj = (
            (cube.x_m - own_pose.x_m) * seg_dx + (cube.y_m - own_pose.y_m) * seg_dy
        ) / seg_len_sq
        if not (0.0 < proj < 1.0):
            return None

        seg_dist_m = distance_point_to_segment(
            (cube.x_m, cube.y_m),
            (own_pose.x_m, own_pose.y_m),
            (approach_pose.x_m, approach_pose.y_m),
        )
        if seg_dist_m >= ROBOT_SAFETY_RADIUS_M:
            return None

        standoff_m = ROBOT_SAFETY_RADIUS_M + TARGET_CUBE_AVOID_MARGIN_M
        stage_x = cube.x_m - standoff_m * math.cos(approach_pose.theta_rad)
        stage_y = cube.y_m - standoff_m * math.sin(approach_pose.theta_rad)
        stage_pose = Pose2D(
            x_m=stage_x,
            y_m=stage_y,
            theta_rad=approach_pose.theta_rad,
        )
        if not self._is_approach_in_bounds(
            stage_pose,
            margin_m=self._config.navigation.border_margin_m,
        ):
            return None

        return stage_pose

    def _target_cube_obstacles(
        self,
        cube: CubeObservation,
        approach_pose: Pose2D,
    ) -> tuple[CircularObstacle, ...]:
        """Returns a collision circle around the target cube strictly outside approach_pose."""
        dist_m = math.hypot(
            approach_pose.x_m - cube.x_m,
            approach_pose.y_m - cube.y_m,
        )
        max_safe_m = dist_m - TARGET_CUBE_AVOID_MARGIN_M - self._config.navigation.detour_margin_m
        safe_radius_m = min(
            TARGET_CUBE_AVOID_RADIUS_M,
            max(
                0.0,
                max_safe_m,
            ),
        )
        if safe_radius_m <= POINT_EPSILON_M:
            return ()

        return (
            (
                cube.x_m,
                cube.y_m,
                safe_radius_m,
            ),
        )

    def _retreat_from_premature_cube(
        self,
        own_pose: Pose2D,
        *,
        cube: CubeObservation,
        now_s: float,
    ) -> CycleOutput:
        """Backs or strafes clear before replanning if the cube entered the scoop early."""
        self._push_plan = None
        self._runtime.plan_cube_xy = (
            cube.x_m,
            cube.y_m,
        )
        self._controller.reset()
        self._record_event(
            PlannerLogEventKind.PLAN,
            f"retreat_premature_scoop cube={cube.cube_id}",
            now_s=now_s,
        )
        is_reverse_safe = self._is_reverse_pose_fov_safe(
            own_pose,
            distance_m=LINE_ESCAPE_FOV_BACKUP_STEP_M,
        )
        if is_reverse_safe:
            cmd = VelocityCmd(
                vx_mps=-PREMATURE_SCOOP_RETREAT_MPS,
                vy_mps=0.0,
                wz_radps=0.0,
            )
        else:
            dy_center = ARENA_CENTER_Y_M - own_pose.y_m
            dx_center = ARENA_CENTER_X_M - own_pose.x_m
            vy_body = -math.sin(own_pose.theta_rad) * dx_center + (
                math.cos(own_pose.theta_rad) * dy_center
            )
            cmd = VelocityCmd(
                vx_mps=0.0,
                vy_mps=math.copysign(PREMATURE_SCOOP_RETREAT_MPS, vy_body or 1.0),
                wz_radps=0.0,
            )

        return self._make_output(
            cmd=cmd,
            now_s=now_s,
        )

    def _handle_approach_stall(
        self,
        own_pose: Pose2D,
        cube: CubeObservation,
        *,
        cmd: VelocityCmd,
        world_model: WorldModel,
        inputs: CycleInputs,
    ) -> CycleOutput | None:
        """Breaks prolonged no_path or zero-velocity stalls in GO_TO_APPROACH."""
        is_stalled = cmd == ZERO_VELOCITY_CMD or len(self._last_path) < MIN_PLAN_PATH_POINTS
        if not is_stalled:
            self._approach_stall_since_s = None
            return None

        if self._approach_stall_since_s is None:
            self._approach_stall_since_s = inputs.now_s
            return None

        elapsed_s = inputs.now_s - self._approach_stall_since_s
        if elapsed_s < self._config.approach_stall_timeout_s:
            return None

        if self._approach_stall_count == 0:
            self._approach_stall_count = 1
            self._approach_stall_since_s = inputs.now_s
            self._push_plan = None
            self._controller.reset()
            self._record_event(
                PlannerLogEventKind.PLAN,
                f"replan_stall cube={cube.cube_id} reason={self._last_stall_reason.value}",
                now_s=inputs.now_s,
            )
            stage_goal = self._active_stage_goal(
                cube,
                world_model,
                inputs.now_s,
            )
            if stage_goal is not None:
                return None

        reason = (
            ExclusionReason.NO_PATH
            if self._last_plan_result.status == PlanResultKind.NO_PATH
            else ExclusionReason.APPROACH_STALL
        )
        self._exclude_cube(
            cube.cube_id,
            reason,
            now_s=inputs.now_s,
        )
        return self._reset_to_idle(inputs.now_s)

    def _is_border_sweep_stage0(self) -> bool:
        """Returns True during the initial inward sweep stage of a border pickup."""
        return (
            self._push_plan is not None
            and self._push_plan.mode == PushMode.BORDER_SWEEP
            and self._stage_idx == 0
            and self._push_plan.approach_pose is not None
        )

    def _is_scoop_extract_stage0(self) -> bool:
        """Returns True during stage 0 of holonomic strafe/pivot cube extraction."""
        return (
            self._push_plan is not None
            and self._push_plan.mode == PushMode.SCOOP_EXTRACT
            and self._stage_idx == 0
            and self._push_plan.extract_end_pose is not None
        )

    def _step_scoop_extract(
        self,
        own_pose: Pose2D,
        *,
        cube: CubeObservation,
        inputs: CycleInputs,
    ) -> CycleOutput:
        """Executes lateral strafe or in-place pivot drag to pull blocked cubes inward."""
        assert self._push_plan is not None
        assert self._push_plan.extract_end_pose is not None
        if self._runtime.extract_started_s is None:
            self._runtime.extract_started_s = inputs.now_s

        if (inputs.now_s - self._runtime.extract_started_s) >= self._config.extract_timeout_s:
            self._exclude_cube(
                cube.cube_id,
                ExclusionReason.EXTRACT_TIMEOUT,
                now_s=inputs.now_s,
            )
            return self._reset_to_idle(inputs.now_s)

        end_pose = self._push_plan.extract_end_pose
        stage_goal = self._push_plan.waypoints[0]
        cube_dist_m = math.hypot(
            stage_goal[0] - cube.x_m,
            stage_goal[1] - cube.y_m,
        )
        is_extract_done = (
            is_at_pose(own_pose, end_pose, self._config.controller)
            or cube_dist_m <= self._config.stage_arrival_m
        )
        if is_extract_done:
            self._push_plan = None
            self._clear_pivot_state()
            self._push_stage_start_xy = None
            self._runtime.extract_started_s = None
            self._runtime.plan_cube_xy = (
                cube.x_m,
                cube.y_m,
            )
            self._stage_idx = 0
            self._controller.reset()
            self._state = PlannerState.GO_TO_APPROACH
            return self._make_output(
                cmd=ZERO_VELOCITY_CMD,
                now_s=inputs.now_s,
                stall_reason=StallReason.STAGE_TRANSITION,
            )

        raw_cmd = self._controller.step(
            own_pose,
            end_pose,
            inputs.dt_s,
        )
        cmd = self._bound_extract_cmd(
            raw_cmd,
            self._push_plan.extract_motion,
        )
        self._last_target_pose = end_pose
        self._last_path = (
            (own_pose.x_m, own_pose.y_m),
            (end_pose.x_m, end_pose.y_m),
        )
        return self._make_output(
            cmd=cmd,
            now_s=inputs.now_s,
        )

    def _bound_extract_cmd(
        self,
        raw_cmd: VelocityCmd,
        motion: ExtractMotion,
    ) -> VelocityCmd:
        """Caps linear/angular speeds gently during lateral or pivot cube extraction."""
        max_lin = self._config.extract_strafe_speed_mps
        lin_norm = math.hypot(
            raw_cmd.vx_mps,
            raw_cmd.vy_mps,
        )
        vx_mps = raw_cmd.vx_mps
        vy_mps = raw_cmd.vy_mps
        if lin_norm > max_lin and lin_norm > POINT_EPSILON_M:
            scale = max_lin / lin_norm
            vx_mps *= scale
            vy_mps *= scale

        wz_radps = raw_cmd.wz_radps
        if motion == ExtractMotion.PIVOT_ROTATE:
            wz_radps = clamp(
                wz_radps,
                -self._config.extract_pivot_radps,
                self._config.extract_pivot_radps,
            )

        return VelocityCmd(
            vx_mps=vx_mps,
            vy_mps=vy_mps,
            wz_radps=wz_radps,
        )

    def _active_approach_pose(
        self,
        cube: CubeObservation,
        stage_goal: Point2D,
    ) -> Pose2D:
        """Recomputes the cube-aligned approach pose or tracks contact-pivot pose."""
        if self._is_scoop_extract_stage0() and self._push_plan is not None:
            if self._push_plan.approach_pose is not None:
                return self._push_plan.approach_pose

        has_pivot_plan = (
            self._stage_idx == 0
            and self._push_plan is not None
            and self._push_plan.pivot_target_theta_rad is not None
            and self._push_plan.approach_pose is not None
        )
        if has_pivot_plan:
            assert self._push_plan is not None
            assert self._push_plan.approach_pose is not None
            engage_theta = self._push_plan.approach_pose.theta_rad
            offset_m = self._config.navigation.scoop_engage_offset_m
            return Pose2D(
                x_m=cube.x_m - offset_m * math.cos(engage_theta),
                y_m=cube.y_m - offset_m * math.sin(engage_theta),
                theta_rad=engage_theta,
            )

        if self._is_border_sweep_stage0() and self._push_plan is not None:
            sweep_pose = self._push_plan.approach_pose
            if sweep_pose is not None:
                direct = compute_approach_pose(
                    (cube.x_m, cube.y_m),
                    stage_goal,
                    offset_m=self._config.navigation.border_approach_offset_m,
                )
                if is_inside_virtual_margin(
                    (direct.x_m, direct.y_m),
                    margin_m=self._config.navigation.border_pickup_margin_m,
                ):
                    return direct

                return sweep_pose

        return compute_approach_pose(
            (cube.x_m, cube.y_m),
            stage_goal,
            offset_m=self._config.navigation.approach_offset_m,
        )

    def _drive_transit(
        self,
        own_pose: Pose2D,
        goal_pose: Pose2D,
        *,
        world_model: WorldModel,
        inputs: CycleInputs,
        extra_obstacles: tuple[CircularObstacle, ...] = (),
        staging_pose: Pose2D | None = None,
    ) -> VelocityCmd:
        """Plans red-, cube-, and peer-free transit waypoints and steps the controller."""
        obstacles = [
            (
                red.x_m,
                red.y_m,
                self._config.navigation.red_transit_radius_m,
            )
            for red in world_model.cubes_by_color(CubeColor.RED, inputs.now_s)
        ]
        peer_pose = world_model.peer_pose(inputs.now_s)
        if peer_pose is not None:
            obstacles.append(
                (
                    peer_pose.x_m,
                    peer_pose.y_m,
                    ROBOT_SAFETY_RADIUS_M,
                )
            )
        base_obstacles = tuple(obstacles)
        obstacles.extend(extra_obstacles)
        active_goal = staging_pose if staging_pose is not None else goal_pose
        waypoints = plan_transit_waypoints(
            (own_pose.x_m, own_pose.y_m),
            (active_goal.x_m, active_goal.y_m),
            tuple(obstacles),
            config=self._config.navigation,
        )
        if not waypoints and staging_pose is not None:
            active_goal = goal_pose
            waypoints = plan_transit_waypoints(
                (own_pose.x_m, own_pose.y_m),
                (goal_pose.x_m, goal_pose.y_m),
                tuple(obstacles),
                config=self._config.navigation,
            )
        dist_to_goal_m = math.hypot(
            goal_pose.x_m - own_pose.x_m,
            goal_pose.y_m - own_pose.y_m,
        )
        is_final_target_blocked_only = (
            not waypoints
            and extra_obstacles
            and dist_to_goal_m <= DEFAULT_APPROACH_FINAL_DIST_M
        )
        if is_final_target_blocked_only:
            waypoints = plan_transit_waypoints(
                (own_pose.x_m, own_pose.y_m),
                (goal_pose.x_m, goal_pose.y_m),
                base_obstacles,
                config=self._config.navigation,
            )
        self._last_target_pose = goal_pose
        if not waypoints:
            self._controller.reset()
            self._last_path = ((own_pose.x_m, own_pose.y_m),)
            self._last_stall_reason = StallReason.NO_PATH
            self._set_plan_result(
                PlanResultKind.NO_PATH,
                now_s=inputs.now_s,
                detail=f"goal=({goal_pose.x_m:.2f},{goal_pose.y_m:.2f})",
            )
            return ZERO_VELOCITY_CMD

        next_xy = waypoints[0]
        is_last = len(waypoints) == 1
        desired_theta = (
            goal_pose.theta_rad
            if is_last
            else wrap_angle(
                math.atan2(
                    next_xy[1] - own_pose.y_m,
                    next_xy[0] - own_pose.x_m,
                )
            )
        )
        target_theta = (
            desired_theta
            if is_last and dist_to_goal_m <= DEFAULT_APPROACH_FINAL_DIST_M
            else self._safe_transit_theta(
                own_pose,
                next_xy,
                desired_theta=desired_theta,
            )
        )
        target_pose = Pose2D(
            x_m=next_xy[0],
            y_m=next_xy[1],
            theta_rad=target_theta,
        )
        self._last_path = (
            (own_pose.x_m, own_pose.y_m),
            *waypoints,
        )
        self._set_plan_result(
            PlanResultKind.OK,
            now_s=inputs.now_s,
        )
        cmd = self._controller.step(
            own_pose,
            target_pose,
            inputs.dt_s,
        )
        self._last_stall_reason = (
            StallReason.AT_GOAL_WAITING if cmd == ZERO_VELOCITY_CMD else StallReason.NONE
        )
        return cmd

    def _safe_transit_theta(
        self,
        own_pose: Pose2D,
        next_xy: Point2D,
        *,
        desired_theta: float,
    ) -> float:
        """Keeps transit headings from pointing the rear roof arrow out of camera edges."""
        if self._config.navigation.outer_excursion_m > 0.0:
            return desired_theta

        inward_theta = math.atan2(
            ARENA_CENTER_Y_M - own_pose.y_m,
            ARENA_CENTER_X_M - own_pose.x_m,
        )
        outward_theta = wrap_angle(inward_theta + math.pi)
        candidates = (
            desired_theta,
            outward_theta,
            0.0,
            math.pi / 2.0,
            -math.pi / 2.0,
            math.pi,
            inward_theta,
        )
        best_theta = desired_theta
        best_delta = math.inf
        for cand in candidates:
            is_start_ok = is_rear_clear_for_camera(
                Pose2D(own_pose.x_m, own_pose.y_m, cand)
            )
            is_end_ok = is_rear_clear_for_camera(
                Pose2D(next_xy[0], next_xy[1], cand)
            )
            if not (is_start_ok and is_end_ok):
                continue

            delta = abs(wrap_angle(cand - desired_theta))
            if delta < best_delta:
                best_delta = delta
                best_theta = cand

        return best_theta

    def _clear_cube_exclusion(
        self,
        cube_id: int,
        *,
        now_s: float,
    ) -> None:
        """Removes a cube exclusion so it can be re-validated for collection."""
        self._excluded_reasons.pop(cube_id, None)
        self._runtime.excluded_at_s.pop(cube_id, None)
        self._runtime.excluded_xy.pop(cube_id, None)
        self._runtime.unreachable_counts.pop(cube_id, None)
        self._record_event(
            PlannerLogEventKind.PLAN,
            f"recheck_excluded cube={cube_id}",
            now_s=now_s,
        )

    def _prune_expired_exclusions(
        self,
        world_model: WorldModel,
        *,
        now_s: float,
    ) -> None:
        """Expires timed-out exclusions or cubes that visibly shifted away."""
        transient_values = frozenset(reason.value for reason in TRANSIENT_EXCLUSION_REASONS)
        for cube_id in list(self._excluded_reasons):
            excluded_t = self._runtime.excluded_at_s.get(cube_id)
            is_transient = self._excluded_reasons.get(cube_id) in transient_values
            is_expired = (
                is_transient
                and excluded_t is not None
                and (now_s - excluded_t) >= self._config.exclusion_ttl_s
            )
            cube = world_model.cube_by_id(cube_id, now_s)
            old_xy = self._runtime.excluded_xy.get(cube_id)
            has_shifted = (
                cube is not None
                and old_xy is not None
                and math.hypot(cube.x_m - old_xy[0], cube.y_m - old_xy[1])
                > self._config.cube_drift_replan_m
            )
            if is_expired or has_shifted:
                self._clear_cube_exclusion(
                    cube_id,
                    now_s=now_s,
                )

    def _recheck_parked_exclusions(
        self,
        cubes: tuple[CubeObservation, ...],
        *,
        now_s: float,
    ) -> bool:
        """Periodically re-validates excluded own cubes while parked."""
        if not self._excluded_reasons:
            return False

        if self._runtime.parked_recheck_at_s is None:
            self._runtime.parked_recheck_at_s = now_s + self._config.parked_recheck_s
            return False

        if now_s < self._runtime.parked_recheck_at_s:
            return False

        self._runtime.parked_recheck_at_s = now_s + self._config.parked_recheck_s
        red_positions = tuple(
            (cube.x_m, cube.y_m)
            for cube in cubes
            if cube.color == CubeColor.RED
        )
        restored_any = False
        for cube in cubes:
            is_excluded_own = (
                cube.cube_id in self._excluded_reasons
                and cube.color == self._config.mission.target_color
                and not is_cube_in_delivery_zone(cube)
            )
            if not is_excluded_own:
                continue

            goal_xy = push_goal_for_cube(
                (cube.x_m, cube.y_m),
                self._config.mission,
            )
            plan = plan_push(
                (cube.x_m, cube.y_m),
                goal_xy,
                red_positions,
                config=self._config.navigation,
            )
            if plan.mode != PushMode.UNREACHABLE and plan.approach_pose is not None:
                self._clear_cube_exclusion(
                    cube.cube_id,
                    now_s=now_s,
                )
                restored_any = True

        return restored_any

    def _exclude_cube(
        self,
        cube_id: int,
        reason: ExclusionReason,
        *,
        now_s: float,
    ) -> None:
        """Excludes a cube ID with reason and records a telemetry log event."""
        self._excluded_reasons[cube_id] = reason.value
        self._runtime.excluded_at_s[cube_id] = now_s
        if self._last_cube_xy is not None:
            self._runtime.excluded_xy[cube_id] = self._last_cube_xy
        self._record_event(
            PlannerLogEventKind.EXCLUDE,
            f"cube={cube_id} reason={reason.value}",
            now_s=now_s,
        )

    def _set_plan_result(
        self,
        status: PlanResultKind,
        *,
        now_s: float,
        detail: str = "",
    ) -> None:
        """Updates last plan outcome and logs failures once per status change."""
        prev_status = self._last_plan_result.status
        self._last_plan_result = PlanResultRecord(
            status=status,
            t_s=now_s,
        )
        if status not in (PlanResultKind.OK, prev_status):
            self._record_event(
                PlannerLogEventKind.PLAN,
                f"status={status.value} {detail}".strip(),
                now_s=now_s,
            )

    def _record_event(
        self,
        kind: PlannerLogEventKind,
        detail: str,
        *,
        now_s: float,
    ) -> None:
        """Buffers a pure planner event for collector_node logging and /api/log."""
        self._pending_events.append(
            PlannerEvent(
                kind=kind,
                state=self._state,
                detail=detail,
                t_s=now_s,
            )
        )

    def _finalize_output(
        self,
        output: CycleOutput,
        *,
        now_s: float,
    ) -> CycleOutput:
        """Normalizes stall_reason and emits state-change and stall telemetry events."""
        if output.state != self._last_logged_state:
            self._record_event(
                PlannerLogEventKind.STATE_CHANGE,
                (
                    f"{self._last_logged_state.value}->{output.state.value} "
                    f"cube={self._target_cube_id or 0}"
                ),
                now_s=now_s,
            )
            self._last_logged_state = output.state

        stall_reason = (
            output.stall_reason
            if output.cmd == ZERO_VELOCITY_CMD
            else StallReason.NONE
        )
        self._last_stall_reason = stall_reason
        if stall_reason == StallReason.NONE:
            self._last_logged_stall_reason = StallReason.NONE
        elif stall_reason != self._last_logged_stall_reason:
            self._last_logged_stall_reason = stall_reason
            self._record_event(
                PlannerLogEventKind.STALL,
                f"reason={stall_reason.value} cube={self._target_cube_id or 0}",
                now_s=now_s,
            )

        if output.cmd != ZERO_VELOCITY_CMD and not output.allow_line_escape:
            self._last_nonzero_cmd = output.cmd

        allow_crossing = self._should_allow_border_crossing(
            self._last_estimated_state,
            state=output.state,
        )
        return CycleOutput(
            state=output.state,
            cmd=output.cmd,
            allow_line_escape=output.allow_line_escape,
            want_zone=output.want_zone,
            release_zone=output.release_zone,
            delivered_color=output.delivered_color,
            plan=output.plan,
            cmd_raw=output.cmd_raw,
            stall_reason=stall_reason,
            allow_border_crossing=allow_crossing,
            pose_source=self._last_estimated_state.source,
            blind_s=self._last_estimated_state.blind_s,
        )

    def _resolve_estimated_pose(
        self,
        world_model: WorldModel,
        inputs: CycleInputs,
    ) -> EstimatedState:
        """Updates MentalModel on fresh camera frames and predicts through brief gaps."""
        fresh_world = world_model.latest_world_if_fresh(inputs.now_s)
        if fresh_world is not None and fresh_world.received_at_s != self._last_world_rx_s:
            self._last_world_rx_s = fresh_world.received_at_s
            est = self._mental_model.update_from_camera(fresh_world, inputs.now_s)
            if est.source == PoseSource.CAMERA and est.blind_s == 0.0:
                self._last_camera_seen_s = inputs.now_s
                return est

        raw_pose = world_model.own_pose(inputs.now_s)
        if raw_pose is not None:
            self._last_camera_seen_s = inputs.now_s
            return EstimatedState(
                pose=raw_pose,
                source=PoseSource.CAMERA,
                blind_s=0.0,
                uncertainty_m=0.0,
            )

        if not self._config.use_mental_model:
            return EstimatedState(
                pose=None,
                source=PoseSource.STALE,
                blind_s=0.0,
                uncertainty_m=0.0,
            )

        return self._mental_model.predict(
            self._last_cmd,
            inputs.dt_s,
            now_s=inputs.now_s,
        )

    def _should_allow_border_crossing(
        self,
        est: EstimatedState,
        *,
        state: PlannerState | None = None,
    ) -> bool:
        """Returns True only during authorized non-right-edge excursions with valid pose."""
        if not self._config.allow_border_crossing:
            return False

        if est.pose is None or est.source == PoseSource.STALE:
            return False

        if est.pose.x_m > self._config.right_safe_crossing_x_m:
            return False

        active_state = self._state if state is None else state
        if active_state in (
            PlannerState.REQUEST_ZONE,
            PlannerState.DELIVER,
            PlannerState.LEAVE,
            PlannerState.STOPPED,
        ):
            return False

        return (
            active_state in (PlannerState.IDLE, PlannerState.GO_TO_APPROACH)
            or self._is_border_sweep_stage0()
            or self._is_scoop_extract_stage0()
        )

    def _step_return_to_fov(
        self,
        own_pose: Pose2D,
        inputs: CycleInputs,
    ) -> CycleOutput:
        """Guides the robot back toward arena center when blind_s reaches max_blind_nav_s."""
        heading = wrap_angle(
            math.atan2(
                ARENA_CENTER_Y_M - own_pose.y_m,
                ARENA_CENTER_X_M - own_pose.x_m,
            )
        )
        target_pose = Pose2D(
            x_m=ARENA_CENTER_X_M,
            y_m=ARENA_CENTER_Y_M,
            theta_rad=heading,
        )
        self._last_target_pose = target_pose
        self._last_path = (
            (own_pose.x_m, own_pose.y_m),
            (ARENA_CENTER_X_M, ARENA_CENTER_Y_M),
        )
        cmd = self._controller.step(
            own_pose,
            target_pose,
            inputs.dt_s,
        )
        return self._make_output(
            cmd=cmd,
            now_s=inputs.now_s,
            stall_reason=(
                StallReason.RETURN_TO_FOV if cmd == ZERO_VELOCITY_CMD else StallReason.NONE
            ),
        )

    def _available_cubes(
        self,
        world_model: WorldModel,
        now_s: float,
    ) -> tuple[CubeObservation, ...]:
        """Returns fresh cubes, or remembered cubes during MentalModel prediction."""
        cubes = world_model.all_cubes(now_s)
        is_blind_prediction = (
            self._config.use_mental_model
            and self._last_estimated_state.source == PoseSource.PREDICTED
        )
        if cubes or not is_blind_prediction:
            return cubes

        return self._mental_model.remembered_cubes(now_s)

    def _available_cubes_by_color(
        self,
        color: CubeColor,
        *,
        world_model: WorldModel,
        now_s: float,
    ) -> tuple[CubeObservation, ...]:
        """Returns fresh cubes, or remembered cubes of the given color when blind."""
        cubes = world_model.cubes_by_color(color, now_s)
        is_blind_prediction = (
            self._config.use_mental_model
            and self._last_estimated_state.source == PoseSource.PREDICTED
        )
        if cubes or not is_blind_prediction:
            return cubes

        return self._mental_model.cubes_by_color(color, now_s)

    def _lookup_cube_by_id(
        self,
        cube_id: int,
        *,
        world_model: WorldModel,
        now_s: float,
    ) -> CubeObservation | None:
        """Looks up a cube ID in fresh observations, falling back to memory only when blind."""
        cube = world_model.cube_by_id(cube_id, now_s)
        is_blind_prediction = (
            self._config.use_mental_model
            and self._last_estimated_state.source == PoseSource.PREDICTED
        )
        if cube is not None or not is_blind_prediction:
            return cube

        for remembered in self._mental_model.remembered_cubes(now_s):
            if remembered.cube_id == cube_id:
                return remembered

        return None

    def _make_output(
        self,
        *,
        cmd: VelocityCmd,
        now_s: float,
        allow_line_escape: bool = False,
        want_zone: bool = False,
        release_zone: bool = False,
        delivered_color: CubeColor | None = None,
        stall_reason: StallReason = StallReason.NONE,
    ) -> CycleOutput:
        """Packages the CycleOutput and current PlanSnapshot."""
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
            cmd_raw=cmd,
            stall_reason=stall_reason,
        )
