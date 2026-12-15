"""Unit tests for pure onboard front-camera cube detection and lateral centering."""

import numpy as np

from fleet_v4_core.constants import CubeColor
from fleet_v4_core.front_camera import (
    FrontCameraConfig,
    FrontCubeDetection,
    compute_front_alignment_vy,
    detect_front_cube_hsv,
)


def test_should_detect_blue_cube_offset_right_in_synthetic_hsv_frame() -> None:
    hsv = np.zeros((100, 100, 3), dtype=np.uint8)
    hsv[60:80, 65:85] = (110, 200, 200)

    det = detect_front_cube_hsv(hsv, target_color=CubeColor.BLUE)

    assert det.is_visible is True
    assert det.lateral_error_norm > 0.3
    assert compute_front_alignment_vy(det) < 0.0


def test_should_return_not_visible_when_frame_has_no_target_color() -> None:
    hsv = np.zeros((100, 100, 3), dtype=np.uint8)

    det = detect_front_cube_hsv(hsv, target_color=CubeColor.YELLOW)

    assert det.is_visible is False
    assert compute_front_alignment_vy(det) == 0.0


def test_should_compute_zero_lateral_cmd_inside_deadband() -> None:
    det = FrontCubeDetection(is_visible=True, lateral_error_norm=0.04, area_ratio=0.05)

    vy_mps = compute_front_alignment_vy(det, config=FrontCameraConfig(lateral_deadband=0.08))

    assert vy_mps == 0.0
