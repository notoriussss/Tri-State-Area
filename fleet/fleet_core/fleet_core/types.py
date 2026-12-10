"""Shared immutable dataclasses and type definitions for fleet_core."""

from dataclasses import (
    dataclass,
    field,
)

from fleet_core.constants import (
    DEFAULT_SCOOP_BASE_HALF_WIDTH_M,
    DEFAULT_SCOOP_BASE_X_M,
    DEFAULT_SCOOP_POCKET_DEPTH_M,
    DEFAULT_SCOOP_TIP_HALF_WIDTH_M,
    DEFAULT_SCOOP_TIP_X_M,
    CubeColor,
    ObstacleLevel,
    PlannerLogEventKind,
    PlannerState,
    PlanResultKind,
    RobotMode,
)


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


ZERO_VELOCITY_CMD: VelocityCmd = VelocityCmd(
    vx_mps=0.0,
    vy_mps=0.0,
    wz_radps=0.0,
)


@dataclass(frozen=True)
class MecanumGeometry:
    """Chassis dimensions used by mecanum inverse kinematics."""

    wheel_radius_m: float
    half_wheelbase_m: float
    half_track_m: float


@dataclass(frozen=True)
class ScoopGeometry:
    """Per-robot front scoop dimensions in the robot local frame (+x forward, +y left)."""

    base_x_m: float = DEFAULT_SCOOP_BASE_X_M
    tip_x_m: float = DEFAULT_SCOOP_TIP_X_M
    base_half_width_m: float = DEFAULT_SCOOP_BASE_HALF_WIDTH_M
    tip_half_width_m: float = DEFAULT_SCOOP_TIP_HALF_WIDTH_M
    pocket_depth_m: float = DEFAULT_SCOOP_POCKET_DEPTH_M

    @property
    def max_half_width_m(self) -> float:
        """Returns the widest lateral half-width of the scoop in meters."""
        return max(
            self.base_half_width_m,
            self.tip_half_width_m,
        )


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
    path: tuple[tuple[float, float], ...]
    received_at_s: float


@dataclass(frozen=True)
class PlanResultRecord:
    """Outcome and local timestamp of the most recent planning computation."""

    status: PlanResultKind
    t_s: float


@dataclass(frozen=True)
class PlannerEvent:
    """Structured state-machine event recorded for logs and /api/log."""

    kind: PlannerLogEventKind
    state: PlannerState
    detail: str
    t_s: float


@dataclass(frozen=True)
class RobotStatusSnapshot:
    """Onboard HAL health and safety telemetry for /<robot>/status."""

    line_detected: bool
    battery_v: float
    cmd_age_ms: int
    mode: RobotMode
