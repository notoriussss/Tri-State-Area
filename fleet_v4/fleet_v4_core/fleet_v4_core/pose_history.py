"""Bounded pose history and safe inward return-anchor selection for pose recovery."""

from collections import deque
from dataclasses import dataclass
import math

from fleet_v4_core.constants import (
    ARENA_CENTER_X_M,
    ARENA_CENTER_Y_M,
    ARENA_HEIGHT_M,
    ARENA_WIDTH_M,
    POINT_EPSILON_M,
    POSE_HISTORY_MAX_LEN,
    POSE_RECOVERY_PREDICT_MAX_S,
    POSE_RECOVERY_SPEED_MPS,
    POSE_RETURN_MIN_INWARD_M,
    SAFE_VISIBILITY_MARGIN_M,
)
from fleet_v4_core.math_utils import clamp
from fleet_v4_core.types import (
    ZERO_VELOCITY_CMD,
    Point2D,
    Pose2D,
    VelocityCmd,
)
from fleet_v4_core.world_model import predict_pose


@dataclass(frozen=True)
class PoseSample:
    """One timestamped valid overhead robot pose stored in the ring buffer."""

    timestamp_s: float
    pose: Pose2D
    is_in_visibility_zone: bool


def is_pose_in_visibility_zone(
    pose: Pose2D,
    *,
    margin_m: float = SAFE_VISIBILITY_MARGIN_M,
) -> bool:
    """Returns True when pose lies strictly inside the camera visibility margin."""
    is_x_inside = margin_m <= pose.x_m <= (ARENA_WIDTH_M - margin_m)
    is_y_inside = margin_m <= pose.y_m <= (ARENA_HEIGHT_M - margin_m)
    return is_x_inside and is_y_inside


class PoseHistory:
    """Ring buffer of recent valid overhead poses for safe visibility recovery."""

    def __init__(
        self,
        *,
        max_len: int = POSE_HISTORY_MAX_LEN,
        visibility_margin_m: float = SAFE_VISIBILITY_MARGIN_M,
    ) -> None:
        """Initializes an empty ring buffer with the given capacity and inward margin."""
        self._samples: deque[PoseSample] = deque(maxlen=max_len)
        self._margin_m = visibility_margin_m

    def record(self, pose: Pose2D, now_s: float) -> None:
        """Appends a validated overhead pose tagged with its local reception timestamp."""
        self._samples.append(
            PoseSample(
                timestamp_s=now_s,
                pose=pose,
                is_in_visibility_zone=is_pose_in_visibility_zone(
                    pose,
                    margin_m=self._margin_m,
                ),
            )
        )

    def clear(self) -> None:
        """Clears all recorded pose samples."""
        self._samples.clear()

    def last_sample(self) -> PoseSample | None:
        """Returns the most recent recorded PoseSample, or None when empty."""
        if not self._samples:
            return None
        return self._samples[-1]

    def select_safe_return_anchor(self) -> Point2D | None:
        """Selects an interior arena anchor point to guide visibility recovery."""
        if not self._samples:
            return None

        last_pose = self._samples[-1].pose
        for sample in reversed(self._samples):
            if not sample.is_in_visibility_zone:
                continue
            dist_from_last_m = math.hypot(
                sample.pose.x_m - last_pose.x_m,
                sample.pose.y_m - last_pose.y_m,
            )
            if dist_from_last_m >= POSE_RETURN_MIN_INWARD_M:
                return (sample.pose.x_m, sample.pose.y_m)

        return _project_inward_anchor(last_pose, margin_m=self._margin_m)


def _project_inward_anchor(pose: Pose2D, *, margin_m: float) -> Point2D:
    clamped_x = clamp(pose.x_m, margin_m, ARENA_WIDTH_M - margin_m)
    clamped_y = clamp(pose.y_m, margin_m, ARENA_HEIGHT_M - margin_m)
    shift_m = math.hypot(clamped_x - pose.x_m, clamped_y - pose.y_m)
    if shift_m >= POSE_RETURN_MIN_INWARD_M:
        return (clamped_x, clamped_y)

    to_cx = ARENA_CENTER_X_M - clamped_x
    to_cy = ARENA_CENTER_Y_M - clamped_y
    to_center_m = math.hypot(to_cx, to_cy)
    if to_center_m <= POINT_EPSILON_M:
        return (ARENA_CENTER_X_M, ARENA_CENTER_Y_M)

    step_m = min(POSE_RETURN_MIN_INWARD_M, to_center_m)
    return (
        clamped_x + (to_cx / to_center_m) * step_m,
        clamped_y + (to_cy / to_center_m) * step_m,
    )


def compute_blind_return_cmd(
    last_pose: Pose2D,
    anchor_xy: Point2D,
    *,
    last_cmd: VelocityCmd | None = None,
    elapsed_s: float = 0.0,
    speed_mps: float = POSE_RECOVERY_SPEED_MPS,
) -> VelocityCmd:
    """Computes a slow, pure-translational body-frame command toward anchor_xy."""
    if speed_mps <= 0.0:
        return ZERO_VELOCITY_CMD

    est_pose = last_pose
    if last_cmd is not None and elapsed_s > 0.0:
        horizon_s = min(elapsed_s, POSE_RECOVERY_PREDICT_MAX_S)
        est_pose = predict_pose(
            last_pose,
            last_cmd,
            horizon_s,
            threshold_s=0.0,
        )

    dx_w = anchor_xy[0] - est_pose.x_m
    dy_w = anchor_xy[1] - est_pose.y_m
    dist_m = math.hypot(dx_w, dy_w)
    if dist_m <= POINT_EPSILON_M:
        dx_w = ARENA_CENTER_X_M - est_pose.x_m
        dy_w = ARENA_CENTER_Y_M - est_pose.y_m
        dist_m = math.hypot(dx_w, dy_w)
    if dist_m <= POINT_EPSILON_M:
        return ZERO_VELOCITY_CMD

    cos_t = math.cos(est_pose.theta_rad)
    sin_t = math.sin(est_pose.theta_rad)
    vx_body = cos_t * dx_w + sin_t * dy_w
    vy_body = -sin_t * dx_w + cos_t * dy_w
    scale = speed_mps / dist_m
    return VelocityCmd(vx_body * scale, vy_body * scale, 0.0)
