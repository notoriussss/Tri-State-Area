"""Package constants and enums for fleet_core."""

import math
from enum import StrEnum

# Arena geometry constants (meters)
ARENA_WIDTH_M: float = 1.165
ARENA_HEIGHT_M: float = 0.70
ARENA_CENTER_X_M: float = ARENA_WIDTH_M / 2.0
ARENA_CENTER_Y_M: float = ARENA_HEIGHT_M / 2.0
# Keep-out band along the black border for robot centres. 0.15 m discarded cubes that sit up to
# 0.15 m from a wall (seen on the real arena: a cube at 0.15 m from the bottom wall and one at
# 0.12 m from the top wall were skipped, so was any cube at 0.14 m from the left wall). A robot is
# 0.161 m wide (half width 0.081 m), so 0.11 m keeps the body off the tape; the rear triangle stays
# inside the camera image down to y = -0.03 m.
VIRTUAL_BORDER_MARGIN_M: float = 0.11
BORDER_PICKUP_MARGIN_M: float = 0.09
DELIVER_REALIGN_MARGIN_M: float = 0.14
DEFAULT_OUTER_EXCURSION_M: float = 0.0
DEFAULT_ENABLED_OUTER_EXCURSION_M: float = 0.12
DEFAULT_RIGHT_BORDER_MARGIN_M: float = VIRTUAL_BORDER_MARGIN_M
OUTER_EXCURSION_COST_PENALTY_M: float = 0.10
PRE_ZONE_X_M: float = 0.85
ZONE_GREEN_LINE_X_M: float = 1.165
ZONE_MAX_X_M: float = 1.28
ZONE_MIN_Y_M: float = 0.27
ZONE_MAX_Y_M: float = 0.44
SLOT_MIN_SEPARATION_M: float = 0.015

# Robot chassis and mecanum geometry constants
ROBOT_CHASSIS_LENGTH_M: float = 0.186
ROBOT_CHASSIS_WIDTH_M: float = 0.161
SCOOP_CORRIDOR_WIDTH_M: float = 0.18
DEFAULT_SCOOP_BASE_X_M: float = ROBOT_CHASSIS_LENGTH_M / 2.0
DEFAULT_SCOOP_TIP_X_M: float = 0.145
DEFAULT_SCOOP_BASE_HALF_WIDTH_M: float = 0.075
DEFAULT_SCOOP_TIP_HALF_WIDTH_M: float = 0.085
DEFAULT_SCOOP_POCKET_DEPTH_M: float = DEFAULT_SCOOP_TIP_X_M - DEFAULT_SCOOP_BASE_X_M
DEFAULT_PEER_SCOOP_TIP_X_M: float = DEFAULT_SCOOP_TIP_X_M
DEFAULT_PEER_SCOOP_HALF_WIDTH_M: float = DEFAULT_SCOOP_TIP_HALF_WIDTH_M
DEFAULT_REAR_OVERHANG_M: float = 0.15
DEFAULT_PEER_REAR_OVERHANG_M: float = 0.15
ELLIPSE_ENCLOSING_SCALE: float = math.sqrt(2.0)
ELLIPSE_POSE_MARGIN_M: float = 0.0075
ELLIPSE_CLEARANCE_SAMPLE_COUNT: int = 24
ELLIPSE_CLEARANCE_REFINE_ITERS: int = 8
DEFAULT_MIN_ELLIPSE_CLEARANCE_M: float = 0.03
SCOOP_APPROACH_CLEARANCE_M: float = 0.025
SCOOP_BORDER_APPROACH_CLEARANCE_M: float = 0.01
SCOOP_CORRIDOR_MARGIN_M: float = 0.01
SCOOP_ENGAGE_MARGIN_M: float = 0.01
SCOOP_RED_STOP_MARGIN_M: float = 0.02
SCOOP_CAPTURE_EXTRA_AHEAD_M: float = 0.075
SCOOP_DELIVER_EXTRA_AHEAD_M: float = 0.135
SCOOP_DELIVER_EXTRA_LATERAL_M: float = 0.03
TRAFFIC_SCOOP_MARGIN_M: float = 0.05
CUBE_SIZE_M: float = 0.025
WHEEL_RADIUS_M: float = 0.0325
HALF_WHEELBASE_M: float = 0.0605
HALF_TRACK_M: float = 0.0655
DEFAULT_MAX_WHEEL_SPEED_MPS: float = 0.24

# Safety, navigation, and timing constants
ROBOT_SAFETY_RADIUS_M: float = 0.17
PEER_COLLISION_ALERT_M: float = 0.34
RED_TRANSIT_RADIUS_M: float = 0.12
RED_STRICT_RADIUS_M: float = 0.17
HAL_WATCHDOG_TIMEOUT_S: float = 0.30
CAMERA_TIMEOUT_S: float = 0.50
POSE_LOST_REPORT_S: float = 3.0
PEER_PLAN_TIMEOUT_S: float = 0.50
ZONE_HEARTBEAT_TIMEOUT_S: float = 2.0
ZONE_LEASE_RENEW_S: float = 20.0
DEADLOCK_TIMEOUT_S: float = 3.0
CONTROL_RATE_HZ: float = 20.0
PLAN_RATE_HZ: float = 5.0
STATUS_RATE_HZ: float = 5.0
MIN_OBSERVATION_CONFIDENCE: float = 0.5

# Numeric and bit-manipulation constants
FULL_TURN_RAD: float = 2.0 * math.pi
QUARTER_TURN_RAD: float = math.pi / 2.0
FULL_WHEEL_RATIO: float = 1.0
MS_PER_SECOND: float = 1000.0
DUTY_ROUND_DECIMALS: int = 3
BYTE_BITS: int = 8
BYTE_MASK: int = 0xFF
WORD_MASK: int = 0xFFFF

# SunFounder Fusion HAT+ (MCU on I2C bus 1, address 0x17) constants
FUSION_I2C_BUS: int = 1
FUSION_I2C_ADDRESS: int = 0x17
FUSION_PWM_PERIOD: int = 39999
FUSION_PWM_PRESCALER: int = 17
FUSION_REG_PERIOD: int = 0x50
FUSION_REG_PRESCALER: int = 0x40
FUSION_REG_DUTY: int = 0x60
FUSION_CHANNELS_PER_TIMER: int = 4
FUSION_MAX_POWER_PCT: float = 100.0
FUSION_CHANNEL_TO_PORT: dict[tuple[int, int], str] = {
    (11, 10): "M0",
    (9, 8): "M1",
    (6, 7): "M2",
    (4, 5): "M3",
}
LGPIO_CHIP_CANDIDATES: tuple[int, ...] = (
    0,
    4,
)

# Updated Fusion HAT+ PWM channels (M2=FL, M0=FR, M1=RL, M3=RR)
DEFAULT_FL_CHANNELS: tuple[int, int] = (
    6,
    7,
)
DEFAULT_FR_CHANNELS: tuple[int, int] = (
    11,
    10,
)
DEFAULT_RL_CHANNELS: tuple[int, int] = (
    9,
    8,
)
DEFAULT_RR_CHANNELS: tuple[int, int] = (
    4,
    5,
)

# Cokoino CKK0018 HAT (2x DRV8833) GPIO BCM fallback pins
DEFAULT_FL_PINS: tuple[int, int] = (
    24,
    25,
)
DEFAULT_FR_PINS: tuple[int, int] = (
    26,
    16,
)
DEFAULT_RL_PINS: tuple[int, int] = (
    17,
    27,
)
DEFAULT_RR_PINS: tuple[int, int] = (
    22,
    23,
)
DEFAULT_NSLEEP_PINS: tuple[int, int] = (
    12,
    13,
)

# Default wheel spin inversion matching the rewired Fusion HAT+ harness
DEFAULT_FL_INVERTED: bool = True
DEFAULT_FR_INVERTED: bool = False
DEFAULT_RL_INVERTED: bool = False
DEFAULT_RR_INVERTED: bool = True
DEFAULT_PWM_FREQUENCY_HZ: int = 200
DEFAULT_MAX_DUTY_RATIO: float = 0.9

# Bottom TCRT5000 line sensor constants (DO on GPIO 27, AO on Fusion HAT+ ADC A0)
DEFAULT_LINE_SENSOR_PIN: int = 27
DEFAULT_LINE_BLACK_VALUE: int = 1
DEFAULT_LINE_CONFIRM_READS: int = 2
DEFAULT_LINE_ADC_CHANNEL: int = 0
DEFAULT_LINE_BLACK_MV: int = 900
ADC_I2C_BUS: int = 1
ADC_I2C_ADDRESS: int = 0x17
ADC_REG_BASE: int = 0x10
ADC_REG_STRIDE: int = 2
ADC_MAX_COUNTS: int = 4095
ADC_REFERENCE_MV: int = 3300

# Telemetry defaults
DEFAULT_BATTERY_V: float = 0.0

# Holonomic controller, latency compensation, and mental-model constants
LATENCY_PREDICTION_THRESHOLD_S: float = 0.15
DEFAULT_ODOM_SCALE_VX: float = 1.0
DEFAULT_ODOM_SCALE_VY: float = 1.0
DEFAULT_ODOM_SCALE_WZ: float = 1.0
DEFAULT_MAX_BLIND_NAV_S: float = 2.0
DEFAULT_RETURN_TO_FOV_TIMEOUT_S: float = 1.0
DEFAULT_RIGHT_SAFE_CROSSING_X_M: float = 0.95
DEFAULT_CUBE_MEMORY_TTL_S: float = 3.0
DEFAULT_POSE_CORRECTION_ALPHA: float = 1.0
DEFAULT_BLIND_UNCERTAINTY_RATE_MPS: float = 0.05
DEFAULT_KP_LINEAR: float = 1.2
DEFAULT_KP_ANGULAR: float = 1.8
DEFAULT_MAX_LINEAR_MPS: float = 0.16
DEFAULT_MAX_ANGULAR_RADPS: float = 0.9
DEFAULT_MIN_LINEAR_MPS: float = 0.075
DEFAULT_MIN_ANGULAR_RADPS: float = 0.55
DEFAULT_POS_DEADBAND_M: float = 0.03
DEFAULT_ANGLE_DEADBAND_RAD: float = math.radians(8.0)
DEFAULT_LINEAR_ACCEL_MPS2: float = 0.45
DEFAULT_ANGULAR_ACCEL_RADPS2: float = 2.5

# Guided push and obstacle avoidance constants
DEFAULT_APPROACH_OFFSET_M: float = 0.14
DEFAULT_CORRIDOR_HALF_WIDTH_M: float = SCOOP_CORRIDOR_WIDTH_M / 2.0
DEFAULT_BREAK_OFFSETS_M: tuple[float, ...] = (
    0.12,
    0.14,
    0.18,
    0.22,
)
DEFAULT_BREAK_FRACTIONS: tuple[float, ...] = (
    0.25,
    0.5,
    0.75,
)
DEFAULT_BORDER_SWEEP_INWARD_M: float = 0.16
DEFAULT_BORDER_APPROACH_OFFSET_M: float = 0.10
DEFAULT_BORDER_SCOOP_LATERAL_M: float = 0.025
WALL_PUSH_GUARD_MARGIN_M: float = 0.08
BORDER_SWEEP_ANGLE_STEPS: int = 24
SCOOP_ENGAGE_OFFSET_M: float = 0.11
DEFAULT_EXTRACT_STRAFE_DIST_M: float = 0.16
DEFAULT_EXTRACT_STRAFE_SPEED_MPS: float = 0.10
DEFAULT_EXTRACT_PIVOT_RADPS: float = 0.65
DEFAULT_EXTRACT_TIMEOUT_S: float = 4.0
DEFAULT_EXTRACT_PENALTY_M: float = 0.45
SCOOP_PIVOT_ARC_SAMPLES: int = 4
SCOOP_PIVOT_ANGLES_RAD: tuple[float, ...] = (
    math.radians(60.0),
    math.radians(-60.0),
    math.radians(90.0),
    math.radians(-90.0),
    math.radians(120.0),
    math.radians(-120.0),
)
DEFAULT_LINE_SENSOR_AHEAD_M: float = 0.095
DEFAULT_LINE_SENSOR_MARGIN_M: float = 0.015
CUBE_ARENA_MARGIN_M: float = 0.015
DEFAULT_PIVOT_HEADING_TOL_RAD: float = math.radians(10.0)
DEFAULT_PIVOT_MIN_ANGLE_RAD: float = math.radians(12.0)
DEFAULT_PIVOT_STAGE_PUSH_M: float = 0.22
DEFAULT_PIVOT_COST_PER_RAD_M: float = 0.05
DEFAULT_PIVOT_PUSH_WEIGHT: float = 0.35
DEFAULT_PIVOT_ENTRY_HEADING_TOL_RAD: float = math.radians(20.0)
DEFAULT_PIVOT_CONTACT_AHEAD_MAX_M: float = 0.125
DEFAULT_PIVOT_CONTACT_LATERAL_MAX_M: float = 0.045
SCOOP_PIVOT_STEP_RAD: float = math.pi / 18.0
CONTACT_CUBE_OBSTACLE_MARGIN_M: float = 0.02
DEFAULT_TRANSIT_DETOUR_MARGIN_M: float = 0.03
TARGET_CUBE_AVOID_RADIUS_M: float = 0.115
TARGET_CUBE_AVOID_MARGIN_M: float = 0.025
MAX_TRANSIT_SEGMENTS: int = 3
MIN_PLAN_PATH_POINTS: int = 2
POINT_EPSILON_M: float = 1e-6
PLANNER_LOG_CAPACITY: int = 500

# Distributed mission cost, lane, and parking constants
DEFAULT_PRE_ZONE_UPPER_Y_M: float = 0.40
DEFAULT_PRE_ZONE_LOWER_Y_M: float = 0.31
DEFAULT_PARK_UPPER_XY: tuple[float, float] = (
    0.26,
    0.52,
)
DEFAULT_PARK_LOWER_XY: tuple[float, float] = (
    0.26,
    0.18,
)
DEFAULT_CROSS_PENALTY_M: float = 0.40
DEFAULT_BORDER_PENALTY_M: float = 0.35
DEFAULT_RED_PENALTY_M: float = 0.30
DEFAULT_HYSTERESIS_BONUS_M: float = 0.15
DEFAULT_PEER_CROSS_THRESHOLD_M: float = 0.22

# Unified state machine, scoop tracking, and recovery constants
DEFAULT_SCOOP_MAX_LATERAL_M: float = 0.08
DEFAULT_DELIVER_SCOOP_MAX_LATERAL_M: float = 0.11
DEFAULT_SCOOP_MAX_AHEAD_M: float = 0.22
DEFAULT_DELIVER_SCOOP_MAX_AHEAD_M: float = 0.28
DEFAULT_SCOOP_MIN_AHEAD_M: float = 0.02
DEFAULT_SCOOP_LOST_TIMEOUT_S: float = 0.35
DEFAULT_DELIVER_OCCLUSION_TIMEOUT_S: float = 3.0
DEFAULT_DELIVER_SCOOP_REACH_M: float = 0.045
DEFAULT_DELIVER_MAX_ROBOT_X_M: float = 1.165
DEFAULT_DELIVER_CUBE_DEPTH_M: float = 0.03
DEFAULT_DELIVER_SIDE_WALL_MARGIN_M: float = 0.06
DEFAULT_CUBE_REID_RADIUS_M: float = 0.12
DEFAULT_PUSH_MAX_CROSS_TRACK_M: float = 0.05
DEFAULT_PUSH_CTE_GAIN_RAD_PER_M: float = 3.0
DEFAULT_PUSH_MAX_CTE_CORR_RAD: float = math.radians(20.0)
DEFAULT_OBSTACLE_SLOW_SCALE: float = 0.5
DEFAULT_OBSTACLE_STOP_TIMEOUT_S: float = 2.0
DEFAULT_OBSTACLE_RETREAT_SPEED_MPS: float = 0.08
OBSTACLE_SECTOR_COUNT: int = 8
OBSTACLE_HAZARD_CONE_RAD: float = math.radians(60.0)
DEFAULT_DELIVER_REALIGN_RAD: float = math.radians(20.0)
DEFAULT_DELIVER_CURVE_MAX_RAD: float = math.pi / 2.0
DEFAULT_DELIVER_MAX_PUSH_HEADING_RAD: float = math.radians(35.0)
DEFAULT_DELIVER_MAX_ZONE_ANGLE_RAD: float = math.radians(45.0)
DEFAULT_DELIVER_STRAIGHT_TOL_RAD: float = math.radians(5.0)
DEFAULT_DELIVER_PUSH_SPEED_MPS: float = 0.12
DEFAULT_DELIVER_MAX_ANGULAR_RADPS: float = 0.50
DEFAULT_DELIVER_STALL_TIMEOUT_S: float = 1.5
DEFAULT_PUSH_SPEED_MPS: float = 0.12
DEFAULT_PUSH_MAX_ANGULAR_RADPS: float = 0.35
PUSH_TURN_SLOW_MIN_SCALE: float = 0.50
RED_MOTION_STOP_RADIUS_M: float = 0.14
RED_FORWARD_STOP_RADIUS_M: float = 0.165
SCOOP_FORWARD_HAZARD_HALF_WIDTH_M: float = ROBOT_CHASSIS_WIDTH_M / 2.0 + CUBE_SIZE_M
RED_PUSH_CORRIDOR_CHECK_M: float = 0.12
PREMATURE_SCOOP_RETREAT_MPS: float = 0.08
DELIVER_FINAL_PUSH_MARGIN_M: float = ROBOT_CHASSIS_LENGTH_M / 2.0
DEFAULT_RECOVER_BACKUP_M: float = 0.12
DEFAULT_MAX_RECOVER_RETRIES: int = 2
DEFAULT_APPROACH_STALL_TIMEOUT_S: float = 2.0
DEFAULT_APPROACH_MAX_S: float = 12.0
DEFAULT_APPROACH_FINAL_DIST_M: float = 0.22
DEFAULT_CUBE_DRIFT_REPLAN_M: float = 0.075
UNREACHABLE_EXCLUDE_THRESHOLD: int = 2
DEFAULT_EXCLUSION_TTL_S: float = 15.0
DEFAULT_PARKED_RECHECK_S: float = 5.0
DEFAULT_TRAFFIC_WAIT_MAX_S: float = 4.0
DEFAULT_TRAFFIC_WAIT_COOLDOWN_S: float = 2.0
DEFAULT_STAGE_ARRIVAL_M: float = 0.05
DEFAULT_PRE_ZONE_TOLERANCE_M: float = 0.05
DEFAULT_LINE_ESCAPE_SPEED_MPS: float = 0.10
DEFAULT_LINE_ESCAPE_MAX_S: float = 1.5
DEFAULT_LINE_ESCAPE_MARGIN_S: float = 0.5
DEFAULT_LINE_ESCAPE_ANGULAR_RADPS: float = 0.40
LINE_ESCAPE_MAX_ATTEMPTS: int = 2
LINE_ESCAPE_FALLBACK_SPEED_RATIO: float = 0.5
REAR_ARROW_EDGE_OFFSET_M: float = 0.15
REAR_ARROW_HALF_WIDTH_M: float = 0.10
CAMERA_EDGE_MARGIN_M: float = 0.01
CAMERA_RIGHT_EDGE_X_M: float = 1.265
LINE_ESCAPE_FOV_BACKUP_STEP_M: float = 0.08
DEFAULT_LEAVE_SPEED_MPS: float = 0.12
DEFAULT_LEAVE_CLEAR_X_M: float = 0.80
ZONE_EXIT_CORRIDOR_MARGIN_M: float = 0.14
ZONE_EXIT_YIELD_S: float = 4.0
DEFAULT_DELIVER_SLOT_X_M: float = 1.21
DEFAULT_DELIVER_SLOT_Y_M: float = 0.355

# P2P navigation-light traffic constants
TRAFFIC_PROJECTION_HORIZON_S: float = 0.50
TRAFFIC_HEAD_ON_CONE_RAD: float = math.radians(30.0)
TRAFFIC_HEAD_ON_HEADING_TOL_RAD: float = math.radians(45.0)
TRAFFIC_OVERTAKING_CONE_RAD: float = math.radians(45.0)
TRAFFIC_OVERTAKING_HEADING_TOL_RAD: float = math.radians(60.0)
TRAFFIC_CROSSING_MAX_BEARING_RAD: float = math.radians(135.0)
DEFAULT_SIDESTEP_DISTANCE_M: float = 0.18
DEFAULT_SIDESTEP_SPEED_MPS: float = 0.12
TRAFFIC_URGENT_CLEAR_RATIO: float = 0.85
DEFAULT_DEADLOCK_REVERSE_DISTANCE_M: float = 0.15
DEFAULT_DEADLOCK_REVERSE_SPEED_MPS: float = 0.10
PEER_STATIC_MOVE_THRESHOLD_M: float = 0.02
PEER_STATIC_TIMEOUT_S: float = 4.0

# Perry delivery zone protocol and slot-selection constants
ZONE_CALL_TIMEOUT_S: float = 3.0
ZONE_REQUEST_RETRY_S: float = 1.0
ZONE_SLOT_X_CANDIDATES_M: tuple[float, ...] = (
    1.205,
    1.245,
)
ZONE_SLOT_Y_CANDIDATES_M: tuple[float, ...] = (
    0.355,
    0.310,
    0.400,
)


class TrafficSituation(StrEnum):
    """Relative maritime encounter geometry between Phineas and Ferb."""

    CLEAR = "clear"
    HOLD_PRIORITY = "hold_priority"
    SEE_GREEN = "see_green"
    SEE_RED = "see_red"
    HEAD_ON = "head_on"
    OVERTAKING = "overtaking"


class TrafficAction(StrEnum):
    """Action selected by the P2P anti-collision module on each 20 Hz tick."""

    HOLD_COURSE = "hold_course"
    SIDESTEP_STARBOARD = "sidestep_starboard"
    WAIT = "wait"
    DEADLOCK_REVERSE = "deadlock_reverse"


class PushMode(StrEnum):
    """Guided push strategy chosen for a target cube."""

    DIRECT = "direct"
    TWO_STAGE = "two_stage"
    BORDER_SWEEP = "border_sweep"
    SCOOP_EXTRACT = "scoop_extract"
    UNREACHABLE = "unreachable"


class ExtractMotion(StrEnum):
    """Primitive motion executed during stage 0 of PushMode.SCOOP_EXTRACT."""

    NONE = "none"
    LATERAL_STRAFE = "lateral_strafe"
    PIVOT_ROTATE = "pivot_rotate"


class DeliverPhase(StrEnum):
    """Internal sub-phases of DELIVER so the robot never rotates sharply with a cube."""

    STRAIGHT_PUSH = "straight_push"
    ALIGN_BACKOFF = "align_backoff"
    ALIGN_APPROACH = "align_approach"


class ObstacleLevel(StrEnum):
    """Collision warning levels published in /world/sensors per_robot_obstacles."""

    CLEAR = "CLEAR"
    SLOW = "SLOW"
    STOP = "STOP"


class ObstacleKind(StrEnum):
    """Obstacle categories published in /world/sensors obstacles and radar."""

    RED_CUBE = "RED_CUBE"
    ROBOT = "ROBOT"
    CUBE = "CUBE"
    WALL = "WALL"
    ZONE = "ZONE"


class CubeColor(StrEnum):
    """Cube colors recognized in the arena."""

    BLUE = "blue"
    YELLOW = "yellow"
    RED = "red"


class RobotName(StrEnum):
    """Names of the collector robots."""

    PHINEAS = "phineas"
    FERB = "ferb"


class RobotMode(StrEnum):
    """Operating modes reported by the onboard HAL."""

    RUN = "run"
    STOPPED_WATCHDOG = "stopped_watchdog"
    STOPPED_LINE = "stopped_line"
    STOPPED_POSE_LOST = "stopped_pose_lost"
    MANUAL = "manual"


class PlannerState(StrEnum):
    """Autonomous state machine states executed onboard each robot."""

    IDLE = "IDLE"
    GO_TO_APPROACH = "GO_TO_APPROACH"
    PUSH = "PUSH"
    REQUEST_ZONE = "REQUEST_ZONE"
    DELIVER = "DELIVER"
    LEAVE = "LEAVE"
    PARKED = "PARKED"
    WAIT = "WAIT"
    STOPPED = "STOPPED"
    RECOVER = "RECOVER"

    def to_wire_state(self) -> str:
        """Returns the contract-compatible state string for RobotPlan messages."""
        if self == PlannerState.PARKED:
            return PlannerState.IDLE.value
        return self.value


class MotorDriverType(StrEnum):
    """Supported motor hardware backends."""

    FAKE = "fake"
    GPIO = "gpio"
    FUSION_HAT = "fusion_hat"


class WheelName(StrEnum):
    """Canonical mecanum wheel identifiers."""

    FL = "fl"
    FR = "fr"
    RL = "rl"
    RR = "rr"


WHEEL_ORDER: tuple[WheelName, ...] = (
    WheelName.FL,
    WheelName.FR,
    WheelName.RL,
    WheelName.RR,
)


class VirtualSensorEvent(StrEnum):
    """Event names emitted on /world/sensors."""

    ENTERED_ZONE = "entered:zone"
    LEFT_ZONE = "left:zone"
    NEAR_RED_PREFIX = "near:red"
    NEAR_ROBOT = "near:robot"


class PlanResultKind(StrEnum):
    """Outcome of the most recent path/push planning step."""

    NONE = "none"
    OK = "ok"
    NO_PATH = "no_path"
    TARGET_UNREACHABLE = "target_unreachable"


class StallReason(StrEnum):
    """Short machine-readable reason why autonomous velocity command is zero."""

    NONE = ""
    NO_PATH = "no_path"
    AT_GOAL_WAITING = "at_goal_waiting"
    OBSTACLE_STOP = "obstacle_stop"
    POSE_LOST = "pose_lost"
    NO_CUBE = "no_cube"
    ZONE_DENIED = "zone_denied"
    LINE_STOP = "line_stop"
    LINE_ESCAPE_EXHAUSTED = "line_escape_exhausted"
    TRAFFIC_WAIT = "traffic_wait"
    SCOOP_LOSS_WAIT = "scoop_loss_wait"
    STAGE_TRANSITION = "stage_transition"
    RETURN_TO_FOV = "return_to_fov"


class PlannerLogEventKind(StrEnum):
    """Structured event categories exposed via /api/log and file logs."""

    STATE_CHANGE = "state_change"
    PLAN = "plan"
    EXCLUDE = "exclude"
    ZONE_REQUEST = "zone_request"
    STALL = "stall"
    POSE_LOST = "pose_lost"
    MODE = "mode"


class ExclusionReason(StrEnum):
    """Reasons why a cube ID is temporarily excluded from target selection."""

    APPROACH_UNREACHABLE = "approach_unreachable"
    APPROACH_STALL = "approach_stall"
    EXTRACT_TIMEOUT = "extract_timeout"
    NO_PATH = "no_path"
    RECOVER_LIMIT = "recover_limit"
    LINE_ESCAPE = "line_escape"


TRANSIENT_EXCLUSION_REASONS: frozenset[ExclusionReason] = frozenset(
    (
        ExclusionReason.APPROACH_STALL,
        ExclusionReason.NO_PATH,
        ExclusionReason.EXTRACT_TIMEOUT,
    )
)


class PoseSource(StrEnum):
    """Source backing the robot's current mental-model pose estimate."""

    CAMERA = "camera"
    PREDICTED = "predicted"
    STALE = "stale"


class CubeReachabilityReason(StrEnum):
    """Reasons exposed in /api/status when a visible cube is not targetable."""

    NONE = ""
    UNREACHABLE = "unreachable"
    WRONG_COLOR = "wrong_color"
    RED_OBSTACLE = "red_obstacle"
    IN_ZONE = "in_zone"
