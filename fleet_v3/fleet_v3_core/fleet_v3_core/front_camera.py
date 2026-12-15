"""Pure onboard front-camera cube detection and lateral scoop-alignment helpers."""

from dataclasses import dataclass

import numpy as np

from fleet_v3_core.constants import CubeColor
from fleet_v3_core.math_utils import clamp

BLUE_HSV_LOW: tuple[int, int, int] = (95, 90, 60)
BLUE_HSV_HIGH: tuple[int, int, int] = (135, 255, 255)
YELLOW_HSV_LOW: tuple[int, int, int] = (18, 90, 70)
YELLOW_HSV_HIGH: tuple[int, int, int] = (38, 255, 255)


@dataclass(frozen=True)
class FrontCameraConfig:
    """ROI, HSV detection threshold, and proportional lateral centering gains."""

    roi_top_fraction: float = 0.45
    roi_bottom_fraction: float = 0.95
    min_area_ratio: float = 0.004
    kp_lateral_mps: float = 0.08
    max_lateral_mps: float = 0.06
    lateral_deadband: float = 0.08


@dataclass(frozen=True)
class FrontCubeDetection:
    """Normalized horizontal target-cube offset seen by the robot's front camera."""

    is_visible: bool
    lateral_error_norm: float
    area_ratio: float


NOT_VISIBLE_FRONT_CUBE = FrontCubeDetection(
    is_visible=False,
    lateral_error_norm=0.0,
    area_ratio=0.0,
)


def detect_front_cube_hsv(
    hsv_frame: np.ndarray,
    *,
    target_color: CubeColor,
    config: FrontCameraConfig | None = None,
) -> FrontCubeDetection:
    """Detects the target-color cube in the lower-center ROI of an HSV image.

    Args:
        hsv_frame: HxWx3 OpenCV HSV array (H in [0, 179], S/V in [0, 255]).
        target_color: CubeColor.BLUE or CubeColor.YELLOW.
        config: ROI bounds and minimum area threshold.

    Returns:
        FrontCubeDetection with lateral_error_norm in [-1, 1] (positive = right).
    """
    cfg = config or FrontCameraConfig()
    if hsv_frame.ndim != 3 or hsv_frame.shape[0] < 4 or hsv_frame.shape[1] < 4:
        return NOT_VISIBLE_FRONT_CUBE

    height, width = hsv_frame.shape[:2]
    row_start = int(clamp(cfg.roi_top_fraction, 0.0, 0.99) * height)
    row_end = int(clamp(cfg.roi_bottom_fraction, 0.01, 1.0) * height)
    if row_end <= row_start:
        return NOT_VISIBLE_FRONT_CUBE

    roi = hsv_frame[row_start:row_end, :]
    low, high = _hsv_bounds(target_color)
    mask = (
        (roi[:, :, 0] >= low[0])
        & (roi[:, :, 0] <= high[0])
        & (roi[:, :, 1] >= low[1])
        & (roi[:, :, 1] <= high[1])
        & (roi[:, :, 2] >= low[2])
        & (roi[:, :, 2] <= high[2])
    )
    pixel_count = int(np.count_nonzero(mask))
    roi_area = float(roi.shape[0] * roi.shape[1])
    area_ratio = pixel_count / roi_area if roi_area > 0.0 else 0.0
    if area_ratio < cfg.min_area_ratio:
        return NOT_VISIBLE_FRONT_CUBE

    _, x_indices = np.nonzero(mask)
    mean_x = float(np.mean(x_indices))
    half_width = max(1.0, (width - 1) / 2.0)
    lateral_error_norm = clamp((mean_x - half_width) / half_width, -1.0, 1.0)
    return FrontCubeDetection(
        is_visible=True,
        lateral_error_norm=lateral_error_norm,
        area_ratio=area_ratio,
    )


def compute_front_alignment_vy(
    detection: FrontCubeDetection | None,
    *,
    config: FrontCameraConfig | None = None,
) -> float:
    """Computes lateral strafe velocity (+vy is left) to center the detected cube."""
    cfg = config or FrontCameraConfig()
    if detection is None or not detection.is_visible:
        return 0.0

    if abs(detection.lateral_error_norm) <= cfg.lateral_deadband:
        return 0.0

    return clamp(
        -cfg.kp_lateral_mps * detection.lateral_error_norm,
        -cfg.max_lateral_mps,
        cfg.max_lateral_mps,
    )


def _hsv_bounds(target_color: CubeColor) -> tuple[tuple[int, int, int], tuple[int, int, int]]:
    if target_color == CubeColor.BLUE:
        return BLUE_HSV_LOW, BLUE_HSV_HIGH
    return YELLOW_HSV_LOW, YELLOW_HSV_HIGH
