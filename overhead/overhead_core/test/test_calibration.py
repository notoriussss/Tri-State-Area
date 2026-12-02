"""Unit tests for arena quadrilateral calibration validation."""

import math
from pathlib import Path

import cv2
import numpy as np
from overhead_core.calibration import validate_arena_quad
from overhead_core.constants import (
    ARENA_HEIGHT_M,
    ARENA_WIDTH_M,
)
from overhead_core.geometry import detect_arena_corners

TEST_IMAGE_WIDTH_PX: int = 1280
TEST_IMAGE_HEIGHT_PX: int = 720
VALID_LEFT_X_PX: float = 140.0
VALID_RIGHT_X_PX: float = 1140.0
VALID_TOP_Y_PX: float = 60.0
VALID_BOTTOM_Y_PX: float = 660.0
BL_DISPLACEMENT_Y_PX: float = 150.0
TRAPEZOID_TOP_INSET_PX: float = 100.0
PARALLELOGRAM_WIDTH_PX: float = 900.0
PARALLELOGRAM_HEIGHT_PX: float = 540.0
PARALLELOGRAM_SKEW_RAD: float = math.radians(15.0)
PARALLELOGRAM_TOP_Y_PX: float = 90.0
PARALLELOGRAM_BOTTOM_Y_PX: float = PARALLELOGRAM_TOP_Y_PX + PARALLELOGRAM_HEIGHT_PX
PARALLELOGRAM_SKEW_DX_PX: float = round(
    PARALLELOGRAM_HEIGHT_PX * math.tan(PARALLELOGRAM_SKEW_RAD),
)


def test_should_accept_detected_quad_when_real_arena_photo_provided():
    fixture_path = Path(__file__).parent / "fixtures" / "arena_real_2026-11-24.jpg"
    image = cv2.imdecode(
        np.fromfile(
            str(fixture_path),
            np.uint8,
        ),
        cv2.IMREAD_COLOR,
    )
    assert image is not None
    height_px, width_px = image.shape[:2]
    corners = detect_arena_corners(image)

    is_valid = validate_arena_quad(
        corners,
        image_width_px=width_px,
        image_height_px=height_px,
        arena_width_m=ARENA_WIDTH_M,
        arena_height_m=ARENA_HEIGHT_M,
    )

    assert is_valid is True


def test_should_accept_quad_when_synthetic_border_matches_arena():
    corners = np.array(
        [
            [140.0, 660.0],
            [1140.0, 660.0],
            [1140.0, 60.0],
            [140.0, 60.0],
        ],
        dtype=np.float32,
    )

    is_valid = validate_arena_quad(
        corners,
        image_width_px=1280,
        image_height_px=720,
        arena_width_m=ARENA_WIDTH_M,
        arena_height_m=ARENA_HEIGHT_M,
    )

    assert is_valid is True


def test_should_reject_quad_when_cropped_to_small_part_of_image():
    corners = np.array(
        [
            [100.0, 300.0],
            [433.0, 300.0],
            [433.0, 100.0],
            [100.0, 100.0],
        ],
        dtype=np.float32,
    )

    is_valid = validate_arena_quad(
        corners,
        image_width_px=1280,
        image_height_px=720,
        arena_width_m=ARENA_WIDTH_M,
        arena_height_m=ARENA_HEIGHT_M,
    )

    assert is_valid is False


def test_should_reject_quad_when_below_minimum_area_fraction():
    corners = np.array(
        [
            [300.0, 540.0],
            [900.0, 540.0],
            [900.0, 180.0],
            [300.0, 180.0],
        ],
        dtype=np.float32,
    )

    is_valid = validate_arena_quad(
        corners,
        image_width_px=1280,
        image_height_px=720,
        arena_width_m=ARENA_WIDTH_M,
        arena_height_m=ARENA_HEIGHT_M,
    )

    assert is_valid is False


def test_should_reject_quad_when_aspect_ratio_is_square():
    corners = np.array(
        [
            [300.0, 625.0],
            [850.0, 625.0],
            [850.0, 75.0],
            [300.0, 75.0],
        ],
        dtype=np.float32,
    )

    is_valid = validate_arena_quad(
        corners,
        image_width_px=1280,
        image_height_px=720,
        arena_width_m=ARENA_WIDTH_M,
        arena_height_m=ARENA_HEIGHT_M,
    )

    assert is_valid is False


def test_should_reject_quad_when_vertices_are_in_wrong_order():
    corners = np.array(
        [
            [140.0, 60.0],
            [1140.0, 60.0],
            [1140.0, 660.0],
            [140.0, 660.0],
        ],
        dtype=np.float32,
    )

    is_valid = validate_arena_quad(
        corners,
        image_width_px=1280,
        image_height_px=720,
        arena_width_m=ARENA_WIDTH_M,
        arena_height_m=ARENA_HEIGHT_M,
    )

    assert is_valid is False


def test_should_reject_quad_when_non_convex_bowtie():
    corners = np.array(
        [
            [140.0, 660.0],
            [1140.0, 660.0],
            [140.0, 60.0],
            [1140.0, 60.0],
        ],
        dtype=np.float32,
    )

    is_valid = validate_arena_quad(
        corners,
        image_width_px=1280,
        image_height_px=720,
        arena_width_m=ARENA_WIDTH_M,
        arena_height_m=ARENA_HEIGHT_M,
    )

    assert is_valid is False


def test_should_reject_quad_when_concave():
    corners = np.array(
        [
            [140.0, 660.0],
            [1140.0, 660.0],
            [300.0, 500.0],
            [140.0, 60.0],
        ],
        dtype=np.float32,
    )

    is_valid = validate_arena_quad(
        corners,
        image_width_px=1280,
        image_height_px=720,
        arena_width_m=ARENA_WIDTH_M,
        arena_height_m=ARENA_HEIGHT_M,
    )

    assert is_valid is False


def test_should_accept_detected_quad_when_corner_markers_live_photo_provided() -> None:
    fixture_path = Path(__file__).parent / "fixtures" / "arena_corner_markers_2026-12-02.jpg"
    image = cv2.imdecode(
        np.fromfile(
            str(fixture_path),
            np.uint8,
        ),
        cv2.IMREAD_COLOR,
    )
    assert image is not None
    height_px, width_px = image.shape[:2]
    corners = detect_arena_corners(image)

    is_valid = validate_arena_quad(
        corners,
        image_width_px=width_px,
        image_height_px=height_px,
        arena_width_m=ARENA_WIDTH_M,
        arena_height_m=ARENA_HEIGHT_M,
    )

    assert is_valid is True


def test_should_reject_quad_when_bottom_left_corner_displaced_upward() -> None:
    corners = np.array(
        [
            [VALID_LEFT_X_PX, VALID_BOTTOM_Y_PX - BL_DISPLACEMENT_Y_PX],
            [VALID_RIGHT_X_PX, VALID_BOTTOM_Y_PX],
            [VALID_RIGHT_X_PX, VALID_TOP_Y_PX],
            [VALID_LEFT_X_PX, VALID_TOP_Y_PX],
        ],
        dtype=np.float32,
    )

    is_valid = validate_arena_quad(
        corners,
        image_width_px=TEST_IMAGE_WIDTH_PX,
        image_height_px=TEST_IMAGE_HEIGHT_PX,
        arena_width_m=ARENA_WIDTH_M,
        arena_height_m=ARENA_HEIGHT_M,
    )

    assert is_valid is False


def test_should_reject_quad_when_trapezoid_top_twenty_percent_shorter() -> None:
    corners = np.array(
        [
            [VALID_LEFT_X_PX, PARALLELOGRAM_BOTTOM_Y_PX],
            [VALID_RIGHT_X_PX, PARALLELOGRAM_BOTTOM_Y_PX],
            [VALID_RIGHT_X_PX - TRAPEZOID_TOP_INSET_PX, PARALLELOGRAM_TOP_Y_PX],
            [VALID_LEFT_X_PX + TRAPEZOID_TOP_INSET_PX, PARALLELOGRAM_TOP_Y_PX],
        ],
        dtype=np.float32,
    )

    is_valid = validate_arena_quad(
        corners,
        image_width_px=TEST_IMAGE_WIDTH_PX,
        image_height_px=TEST_IMAGE_HEIGHT_PX,
        arena_width_m=ARENA_WIDTH_M,
        arena_height_m=ARENA_HEIGHT_M,
    )

    assert is_valid is False


def test_should_reject_quad_when_parallelogram_skewed_fifteen_degrees() -> None:
    corners = np.array(
        [
            [VALID_LEFT_X_PX, PARALLELOGRAM_BOTTOM_Y_PX],
            [VALID_LEFT_X_PX + PARALLELOGRAM_WIDTH_PX, PARALLELOGRAM_BOTTOM_Y_PX],
            [
                VALID_LEFT_X_PX + PARALLELOGRAM_WIDTH_PX + PARALLELOGRAM_SKEW_DX_PX,
                PARALLELOGRAM_TOP_Y_PX,
            ],
            [VALID_LEFT_X_PX + PARALLELOGRAM_SKEW_DX_PX, PARALLELOGRAM_TOP_Y_PX],
        ],
        dtype=np.float32,
    )

    is_valid = validate_arena_quad(
        corners,
        image_width_px=TEST_IMAGE_WIDTH_PX,
        image_height_px=TEST_IMAGE_HEIGHT_PX,
        arena_width_m=ARENA_WIDTH_M,
        arena_height_m=ARENA_HEIGHT_M,
    )

    assert is_valid is False
