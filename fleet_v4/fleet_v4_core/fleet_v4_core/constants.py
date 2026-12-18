"""Clean package constants and enums for fleet_v4_core."""

import math
from enum import StrEnum

# Arena and delivery-zone geometry (meters)
ARENA_WIDTH_M: float = 1.165
ARENA_HEIGHT_M: float = 0.70
ARENA_CENTER_X_M: float = ARENA_WIDTH_M / 2.0
ARENA_CENTER_Y_M: float = ARENA_HEIGHT_M / 2.0
SAFE_TRANSIT_MARGIN_M: float = 0.06
HARDWARE_BORDER_MARGIN_M: float = 0.11
PRE_ZONE_X_M: float = 0.85
IN_ZONE_LANE_UPPER_Y_M: float = 0.40
IN_ZONE_LANE_LOWER_Y_M: float = 0.31
DEFAULT_PARK_UPPER_XY: tuple[float, float] = (0.26, 0.48)
DEFAULT_PARK_LOWER_XY: tuple[float, float] = (0.26, 0.22)
# Shifted +3 cm right of arena edge (1.165 m) so cubes clear the physical green tape cleanly.
ZONE_GREEN_LINE_X_M: float = 1.195
ZONE_MAX_X_M: float = 1.28
# Matches overhead's 1.30 m zone rect plus border_stop_m so full delivery slots remain reachable.
ZONE_NOTCH_BACKSTOP_X_M: float = 1.325
ZONE_MIN_Y_M: float = 0.27
ZONE_MAX_Y_M: float = 0.44
ZONE_ENTRY_MIN_Y_M: float = 0.29
ZONE_ENTRY_MAX_Y_M: float = 0.42
# Flared doorway funnel at x = width_m - safe_margin_m narrowing to [ZONE_MIN_Y_M, ZONE_MAX_Y_M] at width_m.
ZONE_FUNNEL_MIN_Y_M: float = 0.23
ZONE_FUNNEL_MAX_Y_M: float = 0.48
DEFAULT_DELIVER_SLOT_X_M: float = 1.21
DEFAULT_DELIVER_SLOT_Y_M: float = 0.355
SLOT_MIN_SEPARATION_M: float = 0.015
ZONE_SLOT_X_CANDIDATES_M: tuple[float, ...] = (1.205, 1.225)
ZONE_SLOT_Y_CANDIDATES_M: tuple[float, ...] = (0.355, 0.310, 0.400)

# Grid planner, approach, and obstacle radii (meters)
GRID_CELL_SIZE_M: float = 0.025
# Keeps a start on the rim of a shrunk red circle strictly outside it despite rounding.
START_RELEASE_SLACK_M: float = 0.002
DEFAULT_APPROACH_STANDOFF_M: float = 0.14
APPROACH_CONTACT_STANDOFF_M: float = 0.115
# Gap between the swept wing tips and the cube while turning at the stand-off pose. It absorbs
# most of the arrival tolerance without using more of the narrow arena.
STANDOFF_TURN_GAP_M: float = 0.015
# Ranks a close approach behind a stand-off one unless the detour is longer than this.
CLOSE_APPROACH_PENALTY_M: float = 0.15
OMNI_APPROACH_STEP_DEG: int = 30
OMNI_APPROACH_TOP_K: int = 3
TWO_STAGE_MIN_WAYPOINTS: int = 3
OMNI_ANGLE_DEDUP_RAD: float = math.radians(5.0)
STRAFE_APPROACH_MAX_HEADING_RAD: float = math.radians(15.0)
APPROACH_TURN_COST_M_PER_RAD: float = 0.25
# Red cubes while driving around: ~1.2 cm between the body side and the cube face.
RED_PREFERRED_RADIUS_M: float = 0.10
NON_TARGET_CUBE_AVOID_RADIUS_M: float = 0.10
RED_GUARD_CUBE_DIST_M: float = 0.045
PEER_PLANNING_RADIUS_M: float = 0.24
PEER_CORRIDOR_RADIUS_M: float = 0.14
PEER_CORRIDOR_PENALTY_COST: float = 3.0
SEGMENT_SAMPLE_STEP_M: float = 0.02

# Robot chassis and mecanum geometry
ROBOT_CHASSIS_LENGTH_M: float = 0.186
ROBOT_CHASSIS_WIDTH_M: float = 0.161
# Body rear sits behind the roof-arrow centroid; measure on each robot before tuning down.
ROBOT_REAR_REACH_M: float = 0.14
# Minimum clearance behind the roof-arrow tail so the overhead camera never crops it.
REAR_VISIBILITY_MARGIN_M: float = 0.03
# Front scoop tip reach ahead of the roof-arrow centroid (calibrated on Phineas: 0.088 m contact).
ROBOT_SCOOP_REACH_M: float = 0.12
# Scoop blade position the web map was drawn with before each robot was measured.
MODEL_BLADE_X_M: float = 0.075

# Ruler measurements of 2026-12-15 (docs/robot-geometry-phase-1.md), assembled per robot in
# robot_geometry.py. The ROBOT_* values above are the shared model the guards were tuned with.
ROBOT_BODY_LENGTH_M: float = 0.19
ROBOT_BODY_WIDTH_M: float = 0.15
FERB_BLADE_GAP_M: float = 0.015
FERB_SCOOP_REACH_M: float = 0.04
# Estimated from the photo scale, not measured with a ruler yet.
FERB_SCOOP_WIDTH_M: float = 0.14
PHINEAS_BLADE_GAP_M: float = 0.02
PHINEAS_SCOOP_REACH_M: float = 0.075
PHINEAS_SCOOP_WIDTH_M: float = 0.15
# Pose origin: must match overhead_core ROBOT_ARROW_LENGTH_M and
# DEFAULT_ROBOT_POSITION_OFFSETS_M; change both groups together.
ROOF_ARROW_LENGTH_M: float = 0.185
ARROW_CENTROID_FROM_BASE_RATIO: float = 1.0 / 3.0
POSE_OFFSET_FROM_ARROW_M: float = 0.08
# Full-footprint border lookahead and margins preventing any chassis/scoop exit.
FOOTPRINT_LOOKAHEAD_S: float = 0.25
FOOTPRINT_BORDER_STOP_M: float = 0.025
# With the measured outline the guard can work closer. At 0.010 m the simulated wing tips crossed
# the tape by 2-3 mm with a 12 mm pose offset error; 0.020 m matches arena validation §5.6.
MEASURED_BORDER_STOP_M: float = 0.020
FOOTPRINT_BORDER_SLOW_M: float = 0.08
FOOTPRINT_SLOW_MIN_SCALE: float = 0.65
FOOTPRINT_UNSTICK_SPEED_MPS: float = 0.06
PIVOT_CLEARANCE_RADIUS_M: float = math.hypot(
    ROBOT_SCOOP_REACH_M,
    ROBOT_CHASSIS_WIDTH_M / 2.0,
)
PIVOT_ARC_STEP_RAD: float = math.radians(15.0)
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
# Gaps between the real robot outline and a red cube face: the motion guard never goes below the
# first one, and planned poses keep the second so their arrival error does not trip the guard.
RED_FOOTPRINT_STOP_GAP_M: float = 0.005
RED_FOOTPRINT_PLAN_GAP_M: float = 0.015
# Covers overhead latency plus one control tick; longer would stop the robot far from the cube.
RED_FOOTPRINT_LOOKAHEAD_S: float = 0.15
# Free lane needed ahead of the scoop tip before a carried cube starts going around a red one.
RED_BYPASS_LOOKAHEAD_M: float = 0.12
# Heading error below which turning no longer helps to get around a red cube.
DETOUR_TURN_TOL_RAD: float = math.radians(8.0)
# Closest a path may pass a red cube when the preferred radius leaves no route: half the body, half
# the cube, and the guard gap.
RED_STOP_RADIUS_M: float = 0.0925
# Center-to-center distances to the peer robot. The overhead team measured the scoop tip 0.145 m
# ahead of the robot center (overhead_core ROBOT_SCOOP_REACH_M, 2026-12-10), so two scoops facing
# each other touch at ~0.29 m.
PEER_GUARD_STOP_RADIUS_M: float = 0.30
APPROACH_PEER_CLEARANCE_M: float = PEER_GUARD_STOP_RADIUS_M
# Gaps between both real robot outlines, scoops included. The stop gap absorbs the pose error of two
# robots seen by the same camera plus the distance the peer covers until this robot sees it move.
PEER_FOOTPRINT_STOP_GAP_M: float = 0.025
PEER_FOOTPRINT_SLOW_GAP_M: float = 0.05
PEER_FOOTPRINT_SLOW_SCALE: float = 0.5
PEER_FOOTPRINT_LOOKAHEAD_S: float = 0.25
# Smallest predicted widening that counts as separating instead of pose noise.
PEER_GAP_IMPROVEMENT_M: float = 0.0005
# Slower leftovers of a blocked command do not count as moving on, or the robot would never
# step away.
PEER_MIN_USEFUL_SPEED_MPS: float = 0.02
# A robot with a cube waits longer, so the empty one makes room first.
PEER_STEP_AWAY_DELAY_S: float = 1.0
PEER_STEP_AWAY_CARRYING_DELAY_S: float = 4.0
PEER_STEP_AWAY_SPEED_MPS: float = 0.08
PEER_STEP_AWAY_LOOKAHEAD_S: float = 0.6
PEER_STEP_AWAY_MIN_GAIN_M: float = 0.002
APPROACH_ANGLE_OFFSETS_RAD: tuple[float, ...] = (
    0.0,
    math.radians(25.0),
    -math.radians(25.0),
    math.radians(45.0),
    -math.radians(45.0),
    math.radians(60.0),
    -math.radians(60.0),
)
PIVOT_APPROACH_ANGLES_RAD: tuple[float, ...] = (
    math.radians(60.0),
    -math.radians(60.0),
    math.radians(75.0),
    -math.radians(75.0),
    math.radians(90.0),
    -math.radians(90.0),
    math.radians(105.0),
    -math.radians(105.0),
    math.radians(120.0),
    -math.radians(120.0),
)
HAL_WATCHDOG_TIMEOUT_S: float = 0.30
HAL_WATCHDOG_PERIOD_S: float = 0.05
HAL_LINE_POLL_PERIOD_S: float = 0.01
HAL_LINE_LATCH_CLEAR_S: float = 0.25
HAL_LINE_MAX_TURN_SINCE_LINEAR_RAD: float = math.radians(45.0)
HAL_LINE_ESCAPE_LOOKAHEAD_S: float = 0.20
HAL_MAX_TURN_DT_S: float = 0.20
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
LATENCY_PREDICTION_THRESHOLD_S: float = 0.05
CAMERA_PIPELINE_LATENCY_S: float = 0.08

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
DEFAULT_DIAGONAL_SPEED_MPS: float = 0.09
DEFAULT_DIAGONAL_MAX_DIST_M: float = 0.35
DEFAULT_DIAGONAL_HEADING_TOL_RAD: float = math.radians(25.0)
DEFAULT_DIAGONAL_LATERAL_MIN_M: float = 0.03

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
OBSTACLE_SWEEP_CONE_RAD: float = math.radians(65.0)

# Mission scoring, scoop tracking, delivery, and recovery constants
DEFAULT_TARGET_HYSTERESIS_M: float = 0.20
DEFAULT_CLUTTER_RADIUS_M: float = 0.22
DEFAULT_CLUTTER_PENALTY_M: float = 0.12
DEFAULT_SCOOP_MIN_AHEAD_M: float = 0.02
DEFAULT_SCOOP_MAX_AHEAD_M: float = 0.18
DEFAULT_SCOOP_MAX_LATERAL_M: float = 0.11
# Reaches a cube from the stand-off pose plus its arrival tolerance (0.177 + 0.035 m).
SEAT_ENTRY_MAX_AHEAD_M: float = 0.225
# Wider than the entry limit, so overhead jitter cannot abort an entry that just started.
SEAT_CAPTURE_MAX_AHEAD_M: float = 0.26
SEAT_MAX_DURATION_S: float = 2.5
SEAT_LATERAL_STRAFE_TOL_M: float = 0.03
DEFAULT_SCOOP_OCCLUSION_GRACE_S: float = 0.80
APPROACH_OCCLUSION_GRACE_S: float = 1.20
APPROACH_COMMIT_RADIUS_M: float = 0.20
APPROACH_ANGLE_HYSTERESIS_M: float = 0.12
APPROACH_BLOCKED_DEBOUNCE_S: float = 0.60
APPROACH_CLOSE_CAPTURE_DIST_M: float = 0.08
APPROACH_FRONT_CAM_COMMIT_DIST_M: float = 0.22
FRONT_CAM_OCCLUDED_PUSH_MAX_S: float = 2.00
DEFAULT_CUBE_REID_RADIUS_M: float = 0.10
# Wider re-ID radius right after RECOVER so a slipped cube keeps its target lock.
DEFAULT_RECOVER_REID_RADIUS_M: float = 0.22
DEFAULT_PRE_ZONE_ARRIVAL_M: float = 0.06
DEFAULT_PRE_ZONE_DIRECT_SLOT_MARGIN_M: float = 0.08
DEFAULT_APPROACH_STALL_TIMEOUT_S: float = 6.0
APPROACH_PROGRESS_MIN_M: float = 0.03
APPROACH_PROGRESS_MIN_RAD: float = 0.15
# Hysteresis thresholds so the mental-map approach plan is not rebuilt every 20 Hz tick.
PLAN_REPLAN_CUBE_SHIFT_M: float = 0.04
PLAN_REPLAN_PATH_DEV_M: float = 0.08
PLAN_REFRESH_PERIOD_S: float = 0.50
PARK_REPLAN_PERIOD_S: float = 2.0
# Front camera only assists during initial capture alignment, not continuously mid-push.
FRONT_CAM_ENGAGE_DIST_M: float = 0.14
FRONT_CAM_ENGAGE_MAX_S: float = 0.60
# Push strategy selection and sideways cube-to-lane alignment inside the scoop.
DIRECT_PUSH_MAX_ANGLE_RAD: float = math.radians(32.0)
DEFAULT_CUBE_STRAFE_SPEED_MPS: float = 0.06
DEFAULT_CUBE_STRAFE_HOLD_VX_MPS: float = 0.015
STRAFE_LANE_ARRIVAL_Y_TOL_M: float = 0.035
STRAFE_ALIGN_MAX_S: float = 4.0
STRAFE_SEAT_MAX_AHEAD_M: float = 0.145
SCOOP_WING_DEPTH_M: float = 0.02
SCOOP_CONTACT_MAX_AHEAD_M: float = 0.110
SCOOP_CONTACT_MAX_LATERAL_M: float = 0.045
# A cube displaced this far while the robot drives into it is touching the blade, whatever the
# pose offset says. Above overhead jitter (~0.015 m).
SEAT_CONTACT_SHIFT_M: float = 0.025
# Slack over the measured contact distance, and the largest distance accepted as contact.
SEAT_CONTACT_SLACK_M: float = 0.015
SEAT_CONTACT_LIMIT_M: float = 0.15
DELIVER_ENTRY_Y_INSET_M: float = 0.01
# Slow pivot-with-hold parameters when capturing border cubes from the side.
CUBE_PIVOT_TURN_RADPS: float = 0.65
CUBE_PIVOT_HOLD_VX_MPS: float = 0.025
CUBE_PIVOT_EXIT_TOL_RAD: float = math.radians(20.0)
CUBE_PIVOT_MAX_S: float = 6.0
CUBE_PIVOT_STRAFE_HANDOFF_Y_M: float = 0.08
# Touch-and-turn maneuver for cubes next to the border, tuned in a contact simulation. Closer
# than the minimum gap no pose reaches the cube without a wing over the tape.
BORDER_DRAG_MIN_CUBE_GAP_M: float = 0.028
BORDER_DRAG_MAX_CUBE_GAP_M: float = 0.08
BORDER_DRAG_START_TILT_RAD: float = math.radians(12.0)
BORDER_DRAG_FINAL_TILT_RAD: float = math.radians(10.0)
BORDER_DRAG_CUBE_OFFSET_M: float = 0.03
BORDER_DRAG_PIVOT_SLACK_M: float = 0.004
BORDER_DRAG_MIN_ENTRY_M: float = 0.04
BORDER_DRAG_ENTRY_TOL_M: float = 0.004
# Distance to the pivot pose at which a stop by the border guard still counts as arrived.
BORDER_DRAG_BLOCKED_TOL_M: float = 0.015
BORDER_DRAG_LATERAL_TOL_M: float = 0.008
BORDER_DRAG_HEADING_TOL_RAD: float = math.radians(4.0)
BORDER_DRAG_SPEED_MPS: float = 0.06
BORDER_DRAG_TURN_RADPS: float = 0.5
BORDER_DRAG_ARRIVAL_M: float = 0.035
# Whole maneuver, including the drive to the entry pose.
BORDER_DRAG_MAX_S: float = 25.0
# Unified carry controller tolerances and lane-strafe engagement span.
CUBE_CARRY_ALIGN_TOL_RAD: float = math.radians(22.0)
CUBE_CARRY_EXIT_TOL_RAD: float = math.radians(14.0)
CUBE_CARRY_STRAFE_LANE_MARGIN_M: float = 0.22
CUBE_CARRY_STRAFE_MIN_COS: float = 0.50
PINCH_OPPOSE_DOT_THRESHOLD: float = -0.5
APPROACH_LOCK_RADIUS_M: float = 0.14
# Relaxed park tolerances so IDLE settles near park_pose facing +x without oscillating.
PARK_POS_TOLERANCE_M: float = 0.15
PARK_POS_HYSTERESIS_M: float = 0.22
PARK_HEADING_TOLERANCE_RAD: float = math.radians(40.0)
# Overhead pose-loss recovery and anti-loop parameters.
POSE_LOSS_GRACE_S: float = 0.35
POSE_REACQUIRE_CONFIRM_S: float = 0.25
POSE_HISTORY_MAX_LEN: int = 40
# Inward visibility margin ensures the full roof arrow stays inside the camera FOV.
SAFE_VISIBILITY_MARGIN_M: float = 0.14
POSE_RETURN_MIN_INWARD_M: float = 0.06
POSE_RECOVERY_SPEED_MPS: float = 0.10
# Upper bound on blind motion so the robot stops safely within <= 8 cm if still unseen.
POSE_RECOVERY_BLIND_MAX_S: float = 0.80
POSE_RECOVERY_ARRIVAL_M: float = 0.06
POSE_LOSS_WINDOW_S: float = 20.0
POSE_RECOVERY_MAX_ATTEMPTS: int = 2
POSE_RECOVERY_PREDICT_MAX_S: float = 0.35
DEFAULT_DELIVER_ALIGN_TOL_RAD: float = 0.14
DEFAULT_DELIVER_TURN_RADPS: float = 0.55
# Once robot center crosses 0.96 m, the scoop enters the manipulator corridor and must not rotate.
DELIVER_NO_TURN_X_M: float = 0.96
DELIVER_ABORT_HEADING_ERR_RAD: float = math.radians(28.0)
# Allow enough occluded push time to reach deliver_max_robot_x_m from pre-zone without false abort.
DEFAULT_DELIVER_OCCLUSION_TIMEOUT_S: float = 2.50
ZONE_VERIFY_MAX_AHEAD_M: float = 0.30
# Push past green line >= half cube (0.0125 m) + overhead pose error (~0.015 m) + margin.
DELIVER_ZONE_COMMIT_DEPTH_M: float = 0.03
# Robot center cap in DELIVER: scoop sits ~0.10-0.145 m ahead (wings extend to 0.15 m), so
# allow pushing past the green line cleanly while keeping the chassis clear of Perry's claw.
DEFAULT_DELIVER_MAX_ROBOT_X_M: float = 1.13
# Small overtravel past slot[0] ensures deep slot pushes still finish despite pose quantization.
DELIVER_PUSH_OVERTRAVEL_M: float = 0.002
PUSH_OCCLUDED_ALIGNED_REACH_PAD_M: float = 0.08
DELIVER_DOORWAY_ALIGN_TOL_RAD: float = math.radians(1.5)
DELIVER_DOORWAY_HARD_ALIGN_RAD: float = math.radians(6.0)
DELIVER_DOORWAY_PREALIGN_SPAN_M: float = 0.08
DELIVER_DOORWAY_HARD_STOP_SPAN_M: float = 0.025
DELIVER_BACKSTOP_CLEARANCE_M: float = 0.002
DELIVER_DOORWAY_Y_DEADBAND_M: float = 0.002
DELIVER_DOORWAY_YAW_DEADBAND_RAD: float = 0.015
DELIVER_DOORWAY_VY_GAIN_PER_S: float = 2.0
DELIVER_DOORWAY_YAW_KP_PER_S: float = 3.5
DELIVER_CORNER_STRAFE_HOLD_VX_MPS: float = 0.02
DELIVER_COMMIT_MIN_X_M: float = 0.92
DELIVER_COMMIT_HEADING_TOL_RAD: float = math.radians(6.0)
DELIVER_COMMIT_MAX_S: float = 10.0
DELIVER_COMMIT_STALL_S: float = 5.0
DELIVER_COMMIT_STALL_MIN_DX_M: float = 0.01
DELIVER_BLIND_POSE_MAX_S: float = 1.0
# Brief brake pause in LEAVE before reversing so the scoop does not drag the cube back.
DEFAULT_LEAVE_SETTLE_S: float = 0.20
DEFAULT_LEAVE_SPEED_MPS: float = 0.12
DEFAULT_LEAVE_CLEAR_X_M: float = 0.80
DEFAULT_LEAVE_MAX_S: float = 4.0
# Extra guard margin ahead of the green line where any rotation is blocked and converted to reverse.
ZONE_NO_ROTATE_MARGIN_M: float = 0.08
ZONE_NO_ROTATE_Y_PAD_M: float = 0.06
ZONE_NO_ROTATE_NOTCH_MARGIN_M: float = 0.10
ZONE_RETREAT_SPEED_MPS: float = 0.10
DEFAULT_RECOVER_BACKUP_M: float = 0.12
DEFAULT_RECOVER_SPEED_MPS: float = 0.10
# Time cap so RECOVER finishes cleanly if border_guard/obstacle_guard halts reverse early.
DEFAULT_RECOVER_TIMEOUT_S: float = 2.5
DEFAULT_MAX_RECOVER_RETRIES: int = 3
MAX_LINE_ESCAPES_PER_TARGET: int = 2
DEFAULT_EXCLUSION_TTL_S: float = 15.0
# Waits after consecutive capture failures on one cube; the last one repeats.
EXCLUSION_BACKOFF_S: tuple[float, ...] = (3.0, 6.0, 12.0)
# Above overhead jitter (~0.015 m), so only a cube that really moved is released early.
EXCLUSION_MOVED_M: float = 0.04
DEFAULT_LINE_STOP_S: float = 0.20
DEFAULT_LINE_BACKUP_S: float = 0.50
# Upper bound on black-line reverse so a stuck sensor cannot back up forever.
DEFAULT_LINE_BACKUP_MAX_S: float = 2.0
DEFAULT_LINE_TURN_S: float = 0.60
DEFAULT_LINE_ESCAPE_SPEED_MPS: float = 0.10
LINE_INWARD_BORDER_RANGE_M: float = 0.25
LINE_INWARD_MIN_GAP_M: float = 0.02
LINE_INWARD_BLEND_WEIGHT: float = 0.50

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

# Asymmetric mobility evaluation & space-clearing coordination
MOBILITY_PROBE_DIST_M: float = 0.14
MOBILITY_MIN_CLEARANCE_M: float = 0.005
MOBILITY_BORDER_NORM_M: float = 0.15
MOBILITY_RED_NORM_M: float = 0.12
MOBILITY_DIR_COUNT: int = 8
MOBILITY_TRAPPED_MAX_DIRS: int = 1
MOBILITY_RESTRICTED_MAX_DIRS: int = 3
MOBILITY_WEIGHT_DIRS: float = 0.45
MOBILITY_WEIGHT_BORDER: float = 0.25
MOBILITY_WEIGHT_RED: float = 0.15
MOBILITY_WEIGHT_PIVOT: float = 0.15
MOBILITY_SCORE_HYSTERESIS: float = 0.15
MOBILITY_ROLE_LOCK_S: float = 1.5
CLEAR_WEIGHT_PEER_GAP: float = 2.0
CLEAR_WEIGHT_UNLOCK_DIRS: float = 0.15
CLEAR_WEIGHT_GOAL_ALIGN: float = 0.30
CLEAR_WEIGHT_BORDER_GAP: float = 0.50
CLEAR_ESCAPE_STEP_M: float = 0.12
CLEAR_ESCAPE_SPEED_MPS: float = 0.12
PEER_RESTRICTED_CORRIDOR_RADIUS_M: float = 0.28

# Manual teleop limits
DEFAULT_MANUAL_MAX_LINEAR_MPS: float = 0.16
DEFAULT_MANUAL_MAX_ANGULAR_RADPS: float = 0.90
MIN_SPEED_RATIO: float = 0.10

# Numeric and bit-manipulation constants
FULL_CIRCLE_DEG: int = 360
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
    """Discrete star-motion phases for encoderless mecanum wheels."""

    STOP = "stop"
    TURN = "turn"
    STRAFE = "strafe"
    DIAGONAL = "diagonal"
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


class BorderDragPhase(StrEnum):
    """Phases of the touch-and-turn maneuver for cubes next to the border."""

    TRANSIT = "TRANSIT"
    ENTER = "ENTER"
    TURN = "TURN"
    DONE = "DONE"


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
    STRAFE_ALIGN = "STRAFE_ALIGN"
    PIVOT_ALIGN = "PIVOT_ALIGN"
    PUSH = "PUSH"
    REQUEST_ZONE = "REQUEST_ZONE"
    DELIVER = "DELIVER"
    LEAVE = "LEAVE"
    WAIT = "WAIT"
    STOPPED = "STOPPED"
    RECOVER = "RECOVER"

    def to_wire_state(self) -> str:
        """Returns the contract wire value for RobotPlan messages."""
        if self in (PlannerState.STRAFE_ALIGN, PlannerState.PIVOT_ALIGN):
            return PlannerState.PUSH.value
        return self.value


class PushStrategy(StrEnum):
    """Strategy selected to bring a cube into the delivery lane."""

    DIRECT_PUSH = "direct_push"
    STRAFE_TO_LANE = "strafe_to_lane"
    TWO_STAGE_EXTRACT = "two_stage_extract"
    CAPTURE_AND_PIVOT = "capture_and_pivot"


class CarryPhase(StrEnum):
    """Sub-phases of unified cube-in-scoop carry transport."""

    SEAT = "seat"
    UNSTICK = "unstick"
    PIVOT = "pivot"
    STRAFE = "strafe"
    PUSH = "push"


class DeliverPhase(StrEnum):
    """Internal sub-phases within DELIVER for committed blind-spot pushing."""

    ALIGN_AND_APPROACH = "align_and_approach"
    COMMITTED_PUSH = "committed_push"


class PoseRecoveryPhase(StrEnum):
    """Sub-states of overhead camera visibility recovery."""

    NONE = "none"
    GRACE_WAIT = "grace_wait"
    BLIND_RETURN = "blind_return"
    REACQUIRE_DEBOUNCE = "reacquire_debounce"
    GUIDED_SETTLE = "guided_settle"
    STOP_FALLBACK = "stop_fallback"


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
    CLEAR_FOR_PEER = "clear_for_peer"


class MobilityTier(StrEnum):
    """Mobility classification for asymmetric P2P conflict resolution."""

    TRAPPED = "trapped"
    RESTRICTED = "restricted"
    FREE = "free"
