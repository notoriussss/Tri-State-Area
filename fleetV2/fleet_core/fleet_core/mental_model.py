"""Pure mental-model estimator combining camera localization with body-velocity prediction."""

import math
from dataclasses import dataclass

from fleet_core.constants import (
    DEFAULT_BLIND_UNCERTAINTY_RATE_MPS,
    DEFAULT_CUBE_MEMORY_TTL_S,
    DEFAULT_MAX_BLIND_NAV_S,
    DEFAULT_ODOM_SCALE_VX,
    DEFAULT_ODOM_SCALE_VY,
    DEFAULT_ODOM_SCALE_WZ,
    DEFAULT_POSE_CORRECTION_ALPHA,
    MIN_OBSERVATION_CONFIDENCE,
    CubeColor,
    PoseSource,
)
from fleet_core.math_utils import (
    clamp,
    wrap_angle,
)
from fleet_core.types import (
    CubeObservation,
    Pose2D,
    RobotObservation,
    VelocityCmd,
    WorldSnapshot,
)


@dataclass(frozen=True)
class MentalModelConfig:
    """Calibration, fusion, and memory parameters for MentalModel."""

    robot_name: str
    min_confidence: float = MIN_OBSERVATION_CONFIDENCE
    odom_scale_vx: float = DEFAULT_ODOM_SCALE_VX
    odom_scale_vy: float = DEFAULT_ODOM_SCALE_VY
    odom_scale_wz: float = DEFAULT_ODOM_SCALE_WZ
    max_blind_nav_s: float = DEFAULT_MAX_BLIND_NAV_S
    cube_memory_ttl_s: float = DEFAULT_CUBE_MEMORY_TTL_S
    pose_correction_alpha: float = DEFAULT_POSE_CORRECTION_ALPHA
    uncertainty_rate_mps: float = DEFAULT_BLIND_UNCERTAINTY_RATE_MPS


@dataclass(frozen=True)
class EstimatedState:
    """Current robot pose estimate along with freshness and blind-navigation age."""

    pose: Pose2D | None
    source: PoseSource
    blind_s: float
    uncertainty_m: float


@dataclass(frozen=True)
class _RememberedCube:
    """Tracked cube stored in short-term memory with its last-seen local timestamp."""

    cube: CubeObservation
    last_seen_s: float


def integrate_body_velocity(
    pose: Pose2D,
    cmd: VelocityCmd,
    dt_s: float,
    *,
    config: MentalModelConfig,
) -> Pose2D:
    """Integrates calibrated body-frame velocity over dt_s into the arena frame.

    Args:
        pose: Starting pose (x_m, y_m, theta_rad) in the arena frame.
        cmd: Body-frame velocity command (vx_mps, vy_mps, wz_radps).
        dt_s: Elapsed cycle duration in seconds.
        config: Calibration gains for forward, lateral, and angular motion.

    Returns:
        Updated Pose2D in arena coordinates with theta wrapped to (-pi, pi].
    """
    if dt_s <= 0.0:
        return pose

    scaled_vx = cmd.vx_mps * config.odom_scale_vx
    scaled_vy = cmd.vy_mps * config.odom_scale_vy
    scaled_wz = cmd.wz_radps * config.odom_scale_wz

    mid_theta = wrap_angle(pose.theta_rad + 0.5 * scaled_wz * dt_s)
    cos_theta = math.cos(mid_theta)
    sin_theta = math.sin(mid_theta)

    vx_world = scaled_vx * cos_theta - scaled_vy * sin_theta
    vy_world = scaled_vx * sin_theta + scaled_vy * cos_theta
    return Pose2D(
        x_m=pose.x_m + vx_world * dt_s,
        y_m=pose.y_m + vy_world * dt_s,
        theta_rad=wrap_angle(pose.theta_rad + scaled_wz * dt_s),
    )


def blend_poses(
    predicted: Pose2D,
    observed: Pose2D,
    *,
    alpha: float,
) -> Pose2D:
    """Fuses a predicted pose with a fresh camera observation using weight alpha."""
    gain = clamp(alpha, 0.0, 1.0)
    if gain >= 1.0:
        return observed

    if gain <= 0.0:
        return predicted

    angle_err = wrap_angle(observed.theta_rad - predicted.theta_rad)
    return Pose2D(
        x_m=predicted.x_m + gain * (observed.x_m - predicted.x_m),
        y_m=predicted.y_m + gain * (observed.y_m - predicted.y_m),
        theta_rad=wrap_angle(predicted.theta_rad + gain * angle_err),
    )


class MentalModel:
    """Maintains an onboard pose and map estimate corrected by overhead camera frames."""

    def __init__(self, config: MentalModelConfig) -> None:
        """Initializes an unlocalized mental model awaiting the first camera frame."""
        self._config = config
        self._pose: Pose2D | None = None
        self._source: PoseSource = PoseSource.STALE
        self._last_camera_pose_s: float | None = None
        self._uncertainty_m: float = 0.0
        self._cube_memory: dict[int, _RememberedCube] = {}

    def update_from_camera(
        self,
        world: WorldSnapshot,
        now_s: float,
    ) -> EstimatedState:
        """Re-anchors pose and refreshes cube memory from an overhead WorldSnapshot.

        Args:
            world: Latest overhead snapshot stamped on the local clock.
            now_s: Current local monotonic timestamp in seconds.

        Returns:
            Updated EstimatedState after incorporating camera measurements.
        """
        self._update_cube_memory(world.cubes, now_s=now_s)
        obs = self._find_own_observation(world.robots)
        if obs is None:
            return self.estimated_state(now_s)

        observed_pose = Pose2D(
            x_m=obs.x_m,
            y_m=obs.y_m,
            theta_rad=wrap_angle(obs.theta_rad),
        )
        if self._pose is None or self._source == PoseSource.STALE:
            self._pose = observed_pose
        else:
            self._pose = blend_poses(
                self._pose,
                observed_pose,
                alpha=self._config.pose_correction_alpha,
            )

        self._source = PoseSource.CAMERA
        self._last_camera_pose_s = now_s
        self._uncertainty_m = 0.0
        return EstimatedState(
            pose=self._pose,
            source=self._source,
            blind_s=0.0,
            uncertainty_m=0.0,
        )

    def predict(
        self,
        cmd: VelocityCmd,
        dt_s: float,
        *,
        now_s: float,
    ) -> EstimatedState:
        """Advances the onboard pose estimate using the commanded body velocity.

        Args:
            cmd: Body-frame velocity command applied during this cycle.
            dt_s: Control step duration in seconds.
            now_s: Current local monotonic timestamp in seconds.

        Returns:
            EstimatedState marked PREDICTED within max_blind_nav_s, or STALE once expired.
        """
        if self._pose is None or self._last_camera_pose_s is None:
            self._source = PoseSource.STALE
            return EstimatedState(
                pose=None,
                source=PoseSource.STALE,
                blind_s=0.0,
                uncertainty_m=self._uncertainty_m,
            )

        blind_s = max(0.0, now_s - self._last_camera_pose_s)
        if blind_s > self._config.max_blind_nav_s:
            self._pose = None
            self._source = PoseSource.STALE
            return EstimatedState(
                pose=None,
                source=PoseSource.STALE,
                blind_s=blind_s,
                uncertainty_m=self._uncertainty_m,
            )

        self._pose = integrate_body_velocity(
            self._pose,
            cmd,
            dt_s,
            config=self._config,
        )
        step_dt_s = max(0.0, dt_s)
        self._uncertainty_m += self._config.uncertainty_rate_mps * step_dt_s
        if blind_s > 0.0:
            self._source = PoseSource.PREDICTED

        return EstimatedState(
            pose=self._pose,
            source=self._source,
            blind_s=blind_s,
            uncertainty_m=self._uncertainty_m,
        )

    def estimated_state(self, now_s: float) -> EstimatedState:
        """Returns the current pose estimate without integrating motion."""
        if self._pose is None or self._last_camera_pose_s is None:
            return EstimatedState(
                pose=None,
                source=PoseSource.STALE,
                blind_s=0.0,
                uncertainty_m=self._uncertainty_m,
            )

        blind_s = max(0.0, now_s - self._last_camera_pose_s)
        if blind_s > self._config.max_blind_nav_s:
            self._pose = None
            self._source = PoseSource.STALE
            return EstimatedState(
                pose=None,
                source=PoseSource.STALE,
                blind_s=blind_s,
                uncertainty_m=self._uncertainty_m,
            )

        return EstimatedState(
            pose=self._pose,
            source=self._source,
            blind_s=blind_s,
            uncertainty_m=self._uncertainty_m,
        )

    def remembered_cubes(self, now_s: float) -> tuple[CubeObservation, ...]:
        """Returns all cubes still active inside cube_memory_ttl_s ordered by cube_id."""
        self._prune_expired_cubes(now_s)
        return tuple(
            self._cube_memory[cube_id].cube
            for cube_id in sorted(self._cube_memory)
        )

    def cubes_by_color(
        self,
        color: CubeColor,
        now_s: float,
    ) -> tuple[CubeObservation, ...]:
        """Returns remembered cubes of the requested color within cube_memory_ttl_s."""
        return tuple(
            cube
            for cube in self.remembered_cubes(now_s)
            if cube.color == color
        )

    def _find_own_observation(
        self,
        robots: tuple[RobotObservation, ...],
    ) -> RobotObservation | None:
        """Finds own high-confidence robot observation inside a WorldSnapshot."""
        for robot in robots:
            is_valid_own = (
                robot.name == self._config.robot_name
                and robot.confidence >= self._config.min_confidence
            )
            if is_valid_own:
                return robot

        return None

    def _update_cube_memory(
        self,
        cubes: tuple[CubeObservation, ...],
        *,
        now_s: float,
    ) -> None:
        """Refreshes remembered cube positions and prunes expired entries."""
        for cube in cubes:
            if cube.confidence >= self._config.min_confidence:
                self._cube_memory[cube.cube_id] = _RememberedCube(
                    cube=cube,
                    last_seen_s=now_s,
                )

        self._prune_expired_cubes(now_s)

    def _prune_expired_cubes(self, now_s: float) -> None:
        """Removes cubes whose last camera observation is older than cube_memory_ttl_s."""
        expired_ids = [
            cube_id
            for cube_id, record in self._cube_memory.items()
            if (now_s - record.last_seen_s) > self._config.cube_memory_ttl_s
            or (now_s - record.last_seen_s) < 0.0
        ]
        for cube_id in expired_ids:
            del self._cube_memory[cube_id]
