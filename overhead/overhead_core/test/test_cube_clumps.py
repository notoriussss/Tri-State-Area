"""Unit and real-photo regression tests for cube clump splitting and shape filtering."""

import math
from itertools import permutations
from pathlib import Path

import cv2
import numpy as np
from overhead_core.constants import (
    COLOR_BGR_BLUE,
    COLOR_BGR_RED,
    COLOR_BGR_YELLOW,
    DEFAULT_CUBE_HSV_RANGES,
    CubeColor,
)
from overhead_core.cubes import detect_cubes

FIXTURE_PATH: Path = Path(__file__).parent / "fixtures" / "arena_clump_strips_2026-12-01.jpg"
IMAGE_WIDTH_PX: int = 320
IMAGE_HEIGHT_PX: int = 240
BGR_CHANNELS: int = 3

EXPECTED_BLUE_COUNT: int = 3
EXPECTED_YELLOW_COUNT: int = 5
EXPECTED_RED_COUNT: int = 0
MAX_BLUE_CENTER_ERROR_PX: float = 15.0
EXPECTED_BLUE_CENTERS_PX: tuple[tuple[int, int], ...] = (
    (640, 542),
    (665, 540),
    (652, 564),
)

SINGLE_CUBE_SIZE_PX: int = 20
CLUMP_OFFSET_Y_PX: int = 15
STRIP_HEIGHT_PX: int = 5
STRIP_WIDTH_PX: int = 80
PILE_HEIGHT_PX: int = 44
PILE_WIDTH_PX: int = 66
ORIGIN_PX: int = 100
EXPECTED_TWO_CUBE_COUNT: int = 2
EXPECTED_SINGLE_CUBE_COUNT: int = 1


def _load_bgr_image(image_path: Path) -> np.ndarray:
    """Loads a BGR image from a path that may contain non-ASCII characters."""
    raw_bytes = np.fromfile(
        str(image_path),
        dtype=np.uint8,
    )
    frame = cv2.imdecode(
        raw_bytes,
        cv2.IMREAD_COLOR,
    )
    assert frame is not None
    return frame


def _blank_bgr_image() -> np.ndarray:
    """Creates a blank black BGR image for synthetic contour tests."""
    return np.zeros(
        (
            IMAGE_HEIGHT_PX,
            IMAGE_WIDTH_PX,
            BGR_CHANNELS,
        ),
        dtype=np.uint8,
    )


def _min_max_assignment_error_px(
    detected_centers_px: list[tuple[float, float]],
    expected_centers_px: tuple[tuple[int, int], ...],
) -> float:
    """Returns the best-case maximum distance in pixels for a 1-to-1 center match."""
    best_max_error = math.inf
    for perm in permutations(expected_centers_px):
        pair_errors = [
            math.hypot(
                det_u - exp_u,
                det_v - exp_v,
            )
            for (det_u, det_v), (exp_u, exp_v) in zip(
                detected_centers_px,
                perm,
                strict=True,
            )
        ]
        best_max_error = min(
            best_max_error,
            max(pair_errors),
        )
    return best_max_error


def test_should_split_blue_clump_and_reject_red_strips_when_given_real_clump_photo() -> None:
    frame = _load_bgr_image(FIXTURE_PATH)

    detections = detect_cubes(
        frame,
        None,
        DEFAULT_CUBE_HSV_RANGES,
    )

    blue_centers_px = [(det[1], det[2]) for det in detections if det[0] == CubeColor.BLUE.value]
    yellow_detections = [det for det in detections if det[0] == CubeColor.YELLOW.value]
    red_detections = [det for det in detections if det[0] == CubeColor.RED.value]
    assert len(blue_centers_px) == EXPECTED_BLUE_COUNT
    assert (
        _min_max_assignment_error_px(
            blue_centers_px,
            EXPECTED_BLUE_CENTERS_PX,
        )
        <= MAX_BLUE_CENTER_ERROR_PX
    )
    assert len(yellow_detections) == EXPECTED_YELLOW_COUNT
    assert len(red_detections) == EXPECTED_RED_COUNT


def test_should_split_into_two_cubes_when_two_20x20_squares_touch() -> None:
    frame = _blank_bgr_image()
    y0 = ORIGIN_PX
    x0 = ORIGIN_PX
    frame[y0 : y0 + SINGLE_CUBE_SIZE_PX, x0 : x0 + SINGLE_CUBE_SIZE_PX] = COLOR_BGR_BLUE
    y1 = ORIGIN_PX + CLUMP_OFFSET_Y_PX
    x1 = ORIGIN_PX + SINGLE_CUBE_SIZE_PX
    frame[y1 : y1 + SINGLE_CUBE_SIZE_PX, x1 : x1 + SINGLE_CUBE_SIZE_PX] = COLOR_BGR_BLUE

    detections = detect_cubes(
        frame,
        None,
        DEFAULT_CUBE_HSV_RANGES,
    )

    assert len(detections) == EXPECTED_TWO_CUBE_COUNT
    assert all(det[0] == CubeColor.BLUE.value for det in detections)


def test_should_detect_one_cube_when_given_single_20x20_square() -> None:
    frame = _blank_bgr_image()
    frame[
        ORIGIN_PX : ORIGIN_PX + SINGLE_CUBE_SIZE_PX,
        ORIGIN_PX : ORIGIN_PX + SINGLE_CUBE_SIZE_PX,
    ] = COLOR_BGR_BLUE

    detections = detect_cubes(
        frame,
        None,
        DEFAULT_CUBE_HSV_RANGES,
    )

    assert len(detections) == EXPECTED_SINGLE_CUBE_COUNT
    assert detections[0][0] == CubeColor.BLUE.value


def test_should_reject_blob_when_given_5x80_strip() -> None:
    frame = _blank_bgr_image()
    frame[
        ORIGIN_PX : ORIGIN_PX + STRIP_HEIGHT_PX,
        ORIGIN_PX : ORIGIN_PX + STRIP_WIDTH_PX,
    ] = COLOR_BGR_RED

    detections = detect_cubes(
        frame,
        None,
        DEFAULT_CUBE_HSV_RANGES,
    )

    assert len(detections) == 0


def test_should_reject_pile_when_six_squares_touch() -> None:
    frame = _blank_bgr_image()
    frame[
        ORIGIN_PX : ORIGIN_PX + PILE_HEIGHT_PX,
        ORIGIN_PX : ORIGIN_PX + PILE_WIDTH_PX,
    ] = COLOR_BGR_YELLOW

    detections = detect_cubes(
        frame,
        None,
        DEFAULT_CUBE_HSV_RANGES,
    )

    assert len(detections) == 0


def test_should_produce_identical_detections_when_splitting_same_clump_twice() -> None:
    frame = _blank_bgr_image()
    y0 = ORIGIN_PX
    x0 = ORIGIN_PX
    frame[y0 : y0 + SINGLE_CUBE_SIZE_PX, x0 : x0 + SINGLE_CUBE_SIZE_PX] = COLOR_BGR_BLUE
    y1 = ORIGIN_PX + CLUMP_OFFSET_Y_PX
    x1 = ORIGIN_PX + SINGLE_CUBE_SIZE_PX
    frame[y1 : y1 + SINGLE_CUBE_SIZE_PX, x1 : x1 + SINGLE_CUBE_SIZE_PX] = COLOR_BGR_BLUE

    first_detections = detect_cubes(
        frame,
        None,
        DEFAULT_CUBE_HSV_RANGES,
    )
    second_detections = detect_cubes(
        frame,
        None,
        DEFAULT_CUBE_HSV_RANGES,
    )

    assert len(first_detections) == EXPECTED_TWO_CUBE_COUNT
    assert first_detections == second_detections
