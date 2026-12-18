"""Shared immutable dataclasses and type definitions for fleet_v4_core."""

from dataclasses import (
    dataclass,
    field,
)

from fleet_v4_core.constants import (
    APPROACH_PEER_CLEARANCE_M,
    ARENA_HEIGHT_M,
    ARENA_WIDTH_M,
    DEFAULT_APPROACH_STANDOFF_M,
    FOOTPRINT_BORDER_STOP_M,
    NON_TARGET_CUBE_AVOID_RADIUS_M,
    PEER_PLANNING_RADIUS_M,
    RED_FOOTPRINT_PLAN_GAP_M,
    RED_GUARD_CUBE_DIST_M,
    RED_STOP_RADIUS_M,
    SAFE_TRANSIT_MARGIN_M,
    ZONE_ENTRY_MAX_Y_M,
    ZONE_ENTRY_MIN_Y_M,
    ZONE_FUNNEL_MAX_Y_M,
    ZONE_FUNNEL_MIN_Y_M,
    ZONE_GREEN_LINE_X_M,
    ZONE_MAX_X_M,
    ZONE_MAX_Y_M,
    ZONE_MIN_Y_M,
    CubeColor,
    ObstacleLevel,
    PlannerState,
    RobotMode,
)
from fleet_v4_core.robot_geometry import (
    MODEL_GEOMETRY,
    RobotGeometry,
)

Point2D = tuple[float, float]


@dataclass(frozen=True)
class ArenaMapConfig:
    """Arena dimensions, border margins, clearance radii, and own robot geometry."""

    width_m: float = ARENA_WIDTH_M
    height_m: float = ARENA_HEIGHT_M
    border_stop_m: float = FOOTPRINT_BORDER_STOP_M
    safe_margin_m: float = SAFE_TRANSIT_MARGIN_M
    zone_green_line_x_m: float = ZONE_GREEN_LINE_X_M
    zone_max_x_m: float = ZONE_MAX_X_M
    zone_min_y_m: float = ZONE_MIN_Y_M
    zone_max_y_m: float = ZONE_MAX_Y_M
    zone_entry_min_y_m: float = ZONE_ENTRY_MIN_Y_M
    zone_entry_max_y_m: float = ZONE_ENTRY_MAX_Y_M
    zone_funnel_min_y_m: float = ZONE_FUNNEL_MIN_Y_M
    zone_funnel_max_y_m: float = ZONE_FUNNEL_MAX_Y_M
    red_clearance_m: float = RED_STOP_RADIUS_M
    red_gap_m: float = RED_FOOTPRINT_PLAN_GAP_M
    non_target_clearance_m: float = NON_TARGET_CUBE_AVOID_RADIUS_M
    peer_clearance_m: float = PEER_PLANNING_RADIUS_M
    red_guard_dist_m: float = RED_GUARD_CUBE_DIST_M
    approach_standoff_m: float = DEFAULT_APPROACH_STANDOFF_M
    approach_peer_clearance_m: float = APPROACH_PEER_CLEARANCE_M
    geometry: RobotGeometry = MODEL_GEOMETRY


@dataclass(frozen=True)
class Pose2D:
    """Planar pose in the arena frame in meters and radians."""

    x_m: float
    y_m: float
    theta_rad: float


@dataclass(frozen=True)
class VelocityCmd:
    """Body-frame holonomic velocity command in REP 103 units."""

    vx_mps: float
    vy_mps: float
    wz_radps: float


ZERO_VELOCITY_CMD: VelocityCmd = VelocityCmd(0.0, 0.0, 0.0)


@dataclass(frozen=True)
class MecanumGeometry:
    """Chassis dimensions used by mecanum inverse kinematics."""

    wheel_radius_m: float
    half_wheelbase_m: float
    half_track_m: float


@dataclass(frozen=True)
class CubeObservation:
    """Tracked cube observation on the arena floor."""

    cube_id: int
    color: CubeColor
    x_m: float
    y_m: float
    confidence: float


@dataclass(frozen=True)
class RobotObservation:
    """Parallax-corrected robot pose on the arena floor."""

    name: str
    x_m: float
    y_m: float
    theta_rad: float
    confidence: float


@dataclass(frozen=True)
class RobotSensors:
    """Virtual sensor measurements for one robot."""

    name: str
    nearest_red_id: int
    nearest_red_dist_m: float
    events: tuple[str, ...] = ()


@dataclass(frozen=True)
class WorldSnapshot:
    """World state tagged with the local reception timestamp in seconds."""

    received_at_s: float
    cubes: tuple[CubeObservation, ...]
    robots: tuple[RobotObservation, ...]


@dataclass(frozen=True)
class ObstacleObservation:
    """Safety circle for one arena obstacle published in /world/sensors."""

    kind: str
    obstacle_id: int
    x_m: float
    y_m: float
    radius_m: float
    vx_mps: float = 0.0
    vy_mps: float = 0.0


@dataclass(frozen=True)
class RobotObstacles:
    """Eight-sector obstacle radar and collision warning for one robot."""

    name: str
    sectors_m: tuple[float, ...]
    level: ObstacleLevel
    time_to_collision_s: float = -1.0
    nearest_kind: str = ""
    nearest_dist_m: float = -1.0
    nearest_bearing_rad: float = 0.0


@dataclass(frozen=True)
class VirtualSensorsSnapshot:
    """Virtual sensors tagged with the local reception timestamp in seconds."""

    received_at_s: float
    robot_distance_m: float
    robots_in_zone: tuple[str, ...]
    per_robot: dict[str, RobotSensors]
    obstacles: tuple[ObstacleObservation, ...] = ()
    per_robot_obstacles: dict[str, RobotObstacles] = field(default_factory=dict)


@dataclass(frozen=True)
class PlanSnapshot:
    """Peer or self plan snapshot in arena coordinates."""

    name: str
    state: PlannerState
    target_cube_id: int
    target_pose: Pose2D | None
    path: tuple[Point2D, ...]
    received_at_s: float


@dataclass(frozen=True)
class RobotStatusSnapshot:
    """Onboard HAL health and safety telemetry for /<robot>/status."""

    line_detected: bool
    battery_v: float
    cmd_age_ms: int
    mode: RobotMode
