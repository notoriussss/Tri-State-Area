"""Clean package constants and enums for fleet_v4_core."""

import math
from enum import StrEnum

# Arena and delivery-zone geometry (meters)
ARENA_WIDTH_M: float = 1.165
ARENA_HEIGHT_M: float = 0.70
ARENA_CENTER_X_M: float = ARENA_WIDTH_M / 2.0
ARENA_CENTER_Y_M: float = ARENA_HEIGHT_M / 2.0
SAFE_TRANSIT_MARGIN_M: float = 0.10
HARDWARE_BORDER_MARGIN_M: float = 0.11
PRE_ZONE_X_M: float = 0.85
IN_ZONE_LANE_UPPER_Y_M: float = 0.40
IN_ZONE_LANE_LOWER_Y_M: float = 0.31
DEFAULT_PARK_UPPER_XY: tuple[float, float] = (0.26, 0.48)
DEFAULT_PARK_LOWER_XY: tuple[float, float] = (0.26, 0.22)
ZONE_GREEN_LINE_X_M: float = 1.165
ZONE_MAX_X_M: float = 1.28
ZONE_MIN_Y_M: float = 0.27
ZONE_MAX_Y_M: float = 0.44
ZONE_ENTRY_MIN_Y_M: float = 0.29
ZONE_ENTRY_MAX_Y_M: float = 0.42
DEFAULT_DELIVER_SLOT_X_M: float = 1.21
DEFAULT_DELIVER_SLOT_Y_M: float = 0.355
SLOT_MIN_SEPARATION_M: float = 0.015
ZONE_SLOT_X_CANDIDATES_M: tuple[float, ...] = (1.205, 1.245)
ZONE_SLOT_Y_CANDIDATES_M: tuple[float, ...] = (0.355, 0.310, 0.400)

# Grid planner, approach, and obstacle radii (meters)
GRID_CELL_SIZE_M: float = 0.025
DEFAULT_APPROACH_STANDOFF_M: float = 0.14
RED_PREFERRED_RADIUS_M: float = 0.14
NON_TARGET_CUBE_AVOID_RADIUS_M: float = 0.10
RED_GUARD_CUBE_DIST_M: float = 0.09
PEER_PLANNING_RADIUS_M: float = 0.24
PEER_CORRIDOR_RADIUS_M: float = 0.14
PEER_CORRIDOR_PENALTY_COST: float = 3.0
SEGMENT_SAMPLE_STEP_M: float = 0.02

# Robot chassis and mecanum geometry
ROBOT_CHASSIS_LENGTH_M: float = 0.186
ROBOT_CHASSIS_WIDTH_M: float = 0.161
# Body rear sits behind the roof-arrow centroid; measure on each robot before tuning down.
ROBOT_REAR_REACH_M: float = 0.14
# Stop gap kept between the robot rear and the inner tape edge so reversing never exits.
REVERSE_BORDER_STOP_M: float = 0.03
# Start scaling down backward speed early enough to brake smoothly before REVERSE_BORDER_STOP_M.
REVERSE_BORDER_SLOW_M: float = 0.15
CUBE_SIZE_M: float = 0.025
WHEEL_RADIUS_M: float = 0.0325
HALF_WHEELBASE_M: float = 0.0605
HALF_TRACK_M: float = 0.0655
DEFAULT_MAX_WHEEL_SPEED_MPS: float = 0.24

# Safety, timing, and loop rates
ROBOT_SAFETY_RADIUS_M: float = 0.17
PEER_COLLISION_ALERT_M: float = 0.34
# Keeps a waiting robot's scoop and cube (front at x ~0.64 m) clear of the peer reversing out of
# the notch to leave_clear_x 0.80 m (rear at ~0.71 m): the two pre-zone lanes are only 0.09 m
# apart and each chassis is 0.161 m wide. 0.55 m let them overlap by 2-3 cm in simulation.
ZONE_EXCLUSION_RADIUS_M: float = 0.65
RED_STOP_RADIUS_M: float = 0.12
RED_SLOW_RADIUS_M: float = 0.17
# Center-to-center distances to the peer robot. The overhead team measured the scoop tip 0.145 m
# ahead of the robot center (overhead_core ROBOT_SCOOP_REACH_M, 2026-12-10), so two scoops facing
# each other touch at ~0.29 m.
PEER_GUARD_STOP_RADIUS_M: float = 0.30
PEER_GUARD_SLOW_RADIUS_M: float = 0.38
APPROACH_PEER_CLEARANCE_M: float = PEER_GUARD_STOP_RADIUS_M
APPROACH_ANGLE_OFFSETS_RAD: tuple[float, ...] = (
    0.0,
    math.radians(25.0),
    -math.radians(25.0),
    math.radians(45.0),
    -math.radians(45.0),
    math.radians(60.0),
    -math.radians(60.0),
)
HAL_WATCHDOG_TIMEOUT_S: float = 0.30
HAL_WATCHDOG_PERIOD_S: float = 0.05
HAL_WATCHDOG_JOIN_TIMEOUT_S: float = 0.50
HAL_WATCHDOG_THREAD_NAME: str = "hal_watchdog"
CAMERA_TIMEOUT_S: float = 0.50
POSE_LOST_REPORT_S: float = 3.0
PEER_PLAN_TIMEOUT_S: float = 0.50
ZONE_HEARTBEAT_TIMEOUT_S: float = 2.0
ZONE_LEASE_RENEW_S: float = 20.0
ZONE_REQUEST_RETRY_S: float = 1.0
ZONE_CALL_TIMEOUT_S: float = 3.0
CONTROL_RATE_HZ: float = 20.0
PLAN_RATE_HZ: float = 5.0
STATUS_RATE_HZ: float = 5.0
MIN_OBSERVATION_CONFIDENCE: float = 0.5
LATENCY_PREDICTION_THRESHOLD_S: float = 0.15

# Star-motion primitives (Ferb-Recolector discipline in REP 103 units)
DEFAULT_STAR_FORWARD_MPS: float = 0.10
DEFAULT_STAR_MIN_LINEAR_MPS: float = 0.07
DEFAULT_STAR_STRAFE_MPS: float = 0.08
DEFAULT_STAR_TURN_RADPS: float = 0.85
DEFAULT_STAR_MIN_TURN_RADPS: float = 0.50
DEFAULT_STAR_TURN_KP: float = 1.6
DEFAULT_STAR_STRAIGHT_KP_ANGULAR: float = 0.5
DEFAULT_STAR_STRAIGHT_MAX_WZ_RADPS: float = 0.18
STRAIGHT_HEADING_DEADBAND_RAD: float = 0.04
DEFAULT_STAR_SLOW_DIST_M: float = 0.35
DEFAULT_STAR_MIN_SLOW_SPAN_M: float = 0.05
DEFAULT_POS_TOLERANCE_M: float = 0.035
DEFAULT_STAR_ALIGN_TOL_RAD: float = 0.22
DEFAULT_STAR_ALIGN_EXIT_FRACTION: float = 0.70
DEFAULT_STAR_CLOSE_ALIGN_DIST_M: float = 0.25
DEFAULT_STAR_CLOSE_ALIGN_FACTOR: float = 1.25
DEFAULT_STAR_STRAFE_ALIGN_DIST_M: float = 0.25
DEFAULT_STAR_STRAFE_TOL_M: float = 0.025

# Cube-guided push steering and obstacle guard
DEFAULT_PUSH_SPEED_MPS: float = 0.09
DEFAULT_PUSH_KP_ANGULAR: float = 1.8
DEFAULT_PUSH_MAX_ANGULAR_RADPS: float = 0.35
DEFAULT_PUSH_MAX_CROSS_TRACK_M: float = 0.05
DEFAULT_PUSH_CTE_GAIN_RAD_PER_M: float = 3.0
DEFAULT_PUSH_MAX_CTE_CORR_RAD: float = math.radians(20.0)
DEFAULT_OBSTACLE_SLOW_SCALE: float = 0.50
DEFAULT_OBSTACLE_STOP_TIMEOUT_S: float = 2.0
DEFAULT_OBSTACLE_RETREAT_SPEED_MPS: float = 0.09
OBSTACLE_HAZARD_CONE_RAD: float = math.radians(60.0)

# Mission scoring, scoop tracking, delivery, and recovery constants
DEFAULT_TARGET_HYSTERESIS_M: float = 0.20
DEFAULT_CLUTTER_RADIUS_M: float = 0.22
DEFAULT_CLUTTER_PENALTY_M: float = 0.12
DEFAULT_SCOOP_MIN_AHEAD_M: float = 0.02
DEFAULT_SCOOP_MAX_AHEAD_M: float = 0.22
DEFAULT_SCOOP_MAX_LATERAL_M: float = 0.11
DEFAULT_SCOOP_OCCLUSION_GRACE_S: float = 0.80
DEFAULT_CUBE_REID_RADIUS_M: float = 0.10
DEFAULT_PRE_ZONE_ARRIVAL_M: float = 0.06
DEFAULT_PRE_ZONE_DIRECT_SLOT_MARGIN_M: float = 0.08
DEFAULT_APPROACH_STALL_TIMEOUT_S: float = 6.0
APPROACH_PROGRESS_MIN_M: float = 0.03
APPROACH_PROGRESS_MIN_RAD: float = 0.15
DEFAULT_DELIVER_ALIGN_TOL_RAD: float = 0.14
DEFAULT_DELIVER_TURN_RADPS: float = 0.55
DEFAULT_DELIVER_OCCLUSION_TIMEOUT_S: float = 1.50
# Push past green line >= half cube (0.0125 m) + overhead pose error (~0.015 m) + margin.
DELIVER_ZONE_COMMIT_DEPTH_M: float = 0.04
# Robot center cap in DELIVER: scoop sits ~0.145 m ahead (shorter on Ferb), so allow
# reaching commit depth without cutting off early while keeping chassis inside the notch.
DEFAULT_DELIVER_MAX_ROBOT_X_M: float = 1.14
# Brief brake pause in LEAVE before reversing so the scoop does not drag the cube back.
DEFAULT_LEAVE_SETTLE_S: float = 0.20
DEFAULT_LEAVE_SPEED_MPS: float = 0.12
DEFAULT_LEAVE_CLEAR_X_M: float = 0.80
DEFAULT_RECOVER_BACKUP_M: float = 0.12
DEFAULT_RECOVER_SPEED_MPS: float = 0.10
DEFAULT_MAX_RECOVER_RETRIES: int = 2
DEFAULT_EXCLUSION_TTL_S: float = 15.0
DEFAULT_LINE_STOP_S: float = 0.20
DEFAULT_LINE_BACKUP_S: float = 0.50
# Upper bound on black-line reverse so a stuck sensor cannot back up forever.
DEFAULT_LINE_BACKUP_MAX_S: float = 2.0
DEFAULT_LINE_TURN_S: float = 0.60
DEFAULT_LINE_ESCAPE_SPEED_MPS: float = 0.10

# P2P navigation-light traffic & zone exclusion constants
ZONE_KEEPOUT_MAX_X_M: float = 0.72
ZONE_NOTCH_CLEAR_X_M: float = 0.78
ZONE_CLEAR_STEP_M: float = 0.05
TRAFFIC_HEAD_ON_CONE_RAD: float = math.radians(30.0)
TRAFFIC_HEAD_ON_HEADING_TOL_RAD: float = math.radians(45.0)
TRAFFIC_OVERTAKING_CONE_RAD: float = math.radians(45.0)
TRAFFIC_OVERTAKING_HEADING_TOL_RAD: float = math.radians(60.0)
TRAFFIC_CROSSING_MAX_BEARING_RAD: float = math.radians(95.0)
DEFAULT_SIDESTEP_DISTANCE_M: float = 0.18
DEFAULT_SIDESTEP_SPEED_MPS: float = 0.12
DEFAULT_DEADLOCK_TIMEOUT_S: float = 2.5
DEFAULT_DEADLOCK_REVERSE_DISTANCE_M: float = 0.15
DEFAULT_DEADLOCK_REVERSE_SPEED_MPS: float = 0.10

# Manual teleop limits
DEFAULT_MANUAL_MAX_LINEAR_MPS: float = 0.16
DEFAULT_MANUAL_MAX_ANGULAR_RADPS: float = 0.90
MIN_SPEED_RATIO: float = 0.10

# Numeric and bit-manipulation constants
FULL_TURN_RAD: float = 2.0 * math.pi
QUARTER_TURN_RAD: float = math.pi / 2.0
FULL_WHEEL_RATIO: float = 1.0
MS_PER_SECOND: float = 1000.0
DUTY_ROUND_DECIMALS: int = 3
POINT_EPSILON_M: float = 1e-6
BYTE_BITS: int = 8
BYTE_MASK: int = 0xFF
WORD_MASK: int = 0xFFFF

# SunFounder Fusion HAT+ (I2C bus 1, address 0x17) and Cokoino GPIO fallback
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
LGPIO_CHIP_CANDIDATES: tuple[int, ...] = (0, 4)
DEFAULT_FL_CHANNELS: tuple[int, int] = (6, 7)
DEFAULT_FR_CHANNELS: tuple[int, int] = (11, 10)
DEFAULT_RL_CHANNELS: tuple[int, int] = (9, 8)
DEFAULT_RR_CHANNELS: tuple[int, int] = (4, 5)
DEFAULT_FL_PINS: tuple[int, int] = (24, 25)
DEFAULT_FR_PINS: tuple[int, int] = (26, 16)
DEFAULT_RL_PINS: tuple[int, int] = (17, 27)
DEFAULT_RR_PINS: tuple[int, int] = (22, 23)
DEFAULT_NSLEEP_PINS: tuple[int, int] = (12, 13)
DEFAULT_FL_INVERTED: bool = True
DEFAULT_FR_INVERTED: bool = False
DEFAULT_RL_INVERTED: bool = False
DEFAULT_RR_INVERTED: bool = True
DEFAULT_PWM_FREQUENCY_HZ: int = 200
DEFAULT_MAX_DUTY_RATIO: float = 0.9

# Bottom TCRT5000 line sensor (DO on GPIO 27, AO on Fusion HAT+ ADC A0)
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
DEFAULT_BATTERY_V: float = 0.0


class StarMotionPhase(StrEnum):
    """Discrete single-axis star-motion phases for encoderless mecanum wheels."""

    STOP = "stop"
    TURN = "turn"
    STRAFE = "strafe"
    STRAIGHT = "straight"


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


class CubeTag(StrEnum):
    """Reachability and role classification of each cube on the arena map."""

    REACHABLE = "reachable"
    DELIVERED = "delivered"
    RED_OBSTACLE = "red_obstacle"
    OTHER_ROBOT = "other_robot"
    PEER_CLAIMED = "peer_claimed"
    GUARDED_BY_RED = "guarded_by_red"
    BLOCKED_BY_PEER = "blocked_by_peer"
    NEAR_BORDER = "near_border"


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
    """Autonomous state machine states matching the tsa_interfaces contract."""

    IDLE = "IDLE"
    GO_TO_APPROACH = "GO_TO_APPROACH"
    PUSH = "PUSH"
    REQUEST_ZONE = "REQUEST_ZONE"
    DELIVER = "DELIVER"
    LEAVE = "LEAVE"
    WAIT = "WAIT"
    STOPPED = "STOPPED"
    RECOVER = "RECOVER"

    def to_wire_state(self) -> str:
        """Returns the contract wire value for RobotPlan messages."""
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


class TrafficSituation(StrEnum):
    """Relative maritime encounter geometry between Phineas and Ferb."""

    CLEAR = "clear"
    HOLD_PRIORITY = "hold_priority"
    ZONE_EXCLUSION = "zone_exclusion"
    SEE_GREEN = "see_green"
    SEE_RED = "see_red"
    HEAD_ON = "head_on"
    OVERTAKING = "overtaking"


class TrafficAction(StrEnum):
    """Action selected by the P2P coordinator on each 20 Hz tick."""

    HOLD_COURSE = "hold_course"
    SIDESTEP_STARBOARD = "sidestep_starboard"
    WAIT = "wait"
    DEADLOCK_REVERSE = "deadlock_reverse"
    CLEAR_ZONE = "clear_zone"
