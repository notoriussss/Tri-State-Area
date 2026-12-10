"""Unit tests for the pure overhead web viewer image pipeline."""

import math

import cv2
import numpy as np
from overhead_core.aruco_robots import ArucoRobotConfig
from overhead_core.constants import (
    ARENA_HEIGHT_M,
    ARENA_WIDTH_M,
    ARUCO_ID_PHINEAS,
    BANNER_HEIGHT_PX,
    DEFAULT_ARUCO_DICTIONARY,
    DEFAULT_RECTIFY_PX_PER_M,
    RECTIFY_MARGIN_M,
    CubeColor,
    RobotDetector,
    RobotName,
    ViewerView,
)
from overhead_core.viewer_pipeline import (
    ViewerPipelineConfig,
    calibrate_frame,
    process_frame,
)
from overhead_core.viewer_safety import ViewerSafety
from overhead_core.web_viewer_app import (
    CameraViewerState,
    build_arg_parser,
    build_pipeline_config,
)


def _make_synthetic_arena_image() -> np.ndarray:
    """Creates a synthetic BGR arena image with border, cubes, and a robot triangle."""
    img = np.full(
        (600, 900, 3),
        230,
        dtype=np.uint8,
    )
    # Black tape border: 20 px thick, inner corners [50, 560]..[850, 40]
    cv2.rectangle(
        img,
        (40, 30),
        (860, 570),
        (0, 0, 0),
        20,
    )
    # Yellow cube inside arena (20x20 = 400 px < MAX_CUBE_AREA_PX)
    cv2.rectangle(
        img,
        (205, 205),
        (225, 225),
        (0, 255, 255),
        -1,
    )
    # Red cube inside arena (20x20 = 400 px < MAX_CUBE_AREA_PX)
    cv2.rectangle(
        img,
        (405, 305),
        (425, 325),
        (0, 0, 255),
        -1,
    )
    # Purple Phineas elongated arrow pointing right (base 90 px, legs 166 px, area 7200 px)
    triangle_pts = np.array(
        [
            [720, 300],
            [560, 255],
            [560, 345],
        ],
        dtype=np.int32,
    )
    cv2.fillPoly(
        img,
        [triangle_pts],
        (200, 0, 133),
    )
    return img


def test_should_return_calibrated_views_and_detections_when_arena_valid():
    image = _make_synthetic_arena_image()
    expected_rect_w = int(
        round((ARENA_WIDTH_M + 2.0 * RECTIFY_MARGIN_M) * DEFAULT_RECTIFY_PX_PER_M)
    )
    expected_rect_h = int(
        round((ARENA_HEIGHT_M + 2.0 * RECTIFY_MARGIN_M) * DEFAULT_RECTIFY_PX_PER_M)
    )

    homography, corners = calibrate_frame(image)
    output = process_frame(
        image,
        homography,
        corners_px=corners,
    )

    assert homography is not None
    assert corners is not None
    assert output.is_calibrated is True
    assert set(output.views.keys()) == {
        ViewerView.RAW.value,
        ViewerView.RECTIFIED.value,
        ViewerView.MASK.value,
    }
    assert output.views[ViewerView.RAW.value].shape == image.shape
    assert output.views[ViewerView.MASK.value].shape == image.shape
    assert output.views[ViewerView.RECTIFIED.value].shape == (
        expected_rect_h,
        expected_rect_w,
        3,
    )

    cube_colors = {c.color for c in output.cubes}
    assert cube_colors == {
        CubeColor.YELLOW.value,
        CubeColor.RED.value,
    }
    assert all(0.0 < c.x_m < ARENA_WIDTH_M for c in output.cubes)
    assert all(0.0 < c.y_m < ARENA_HEIGHT_M for c in output.cubes)

    assert len(output.robots) == 1
    assert output.robots[0].name == RobotName.PHINEAS.value
    assert math.isclose(
        output.robots[0].theta_rad,
        0.0,
        abs_tol=0.15,
    )


def test_should_show_banner_and_return_no_world_positions_when_uncalibrated():
    image = _make_synthetic_arena_image()

    output = process_frame(
        image,
        None,
    )

    assert output.is_calibrated is False
    assert output.cubes == []
    assert output.robots == []
    assert output.corners_px is None

    raw_view = output.views[ViewerView.RAW.value]
    rect_view = output.views[ViewerView.RECTIFIED.value]
    mask_view = output.views[ViewerView.MASK.value]

    assert raw_view.shape == image.shape
    assert mask_view.shape == image.shape
    assert not np.array_equal(
        raw_view[:BANNER_HEIGHT_PX, :],
        image[:BANNER_HEIGHT_PX, :],
    )
    assert np.any(rect_view[:BANNER_HEIGHT_PX, :] > 0)
    assert np.any(mask_view[:BANNER_HEIGHT_PX, :, 2] > 100)


def test_should_return_none_homography_when_arena_corners_absent():
    blank_image = np.full(
        (480, 640, 3),
        240,
        dtype=np.uint8,
    )

    homography, corners = calibrate_frame(blank_image)

    assert homography is None
    assert corners is None


def test_should_highlight_cube_pixels_when_mask_view_rendered():
    image = np.full(
        (400, 600, 3),
        220,
        dtype=np.uint8,
    )
    cv2.rectangle(
        image,
        (30, 20),
        (570, 380),
        (0, 0, 0),
        20,
    )
    cv2.rectangle(
        image,
        (250, 180),
        (290, 220),
        (255, 0, 0),
        -1,
    )
    homography, corners = calibrate_frame(image)

    output = process_frame(
        image,
        homography,
        corners_px=corners,
    )
    mask_view = output.views[ViewerView.MASK.value]
    cube_pixel = mask_view[200, 270]
    floor_pixel = mask_view[100, 100]

    assert int(cube_pixel[0]) > int(cube_pixel[2])
    assert int(cube_pixel[0]) > int(floor_pixel[0])


def test_should_detect_aruco_robot_in_viewer_when_aruco_detector_configured():
    image = np.full(
        (720, 1280, 3),
        245,
        dtype=np.uint8,
    )
    cv2.rectangle(
        image,
        (40, 30),
        (1240, 690),
        (0, 0, 0),
        20,
    )
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    marker_gray = cv2.aruco.generateImageMarker(
        dictionary,
        ARUCO_ID_PHINEAS,
        121,
    )
    image[180:301, 280:401] = cv2.cvtColor(
        marker_gray,
        cv2.COLOR_GRAY2BGR,
    )
    homography, corners = calibrate_frame(image)
    config = ViewerPipelineConfig(
        robot_detector=RobotDetector.ARUCO,
        aruco=ArucoRobotConfig(
            dictionary_name=DEFAULT_ARUCO_DICTIONARY,
            marker_ids={RobotName.PHINEAS.value: ARUCO_ID_PHINEAS},
            heading_offset_rad=0.0,
            marker_height_m=0.0,
        ),
    )

    output = process_frame(
        image,
        homography,
        corners_px=corners,
        config=config,
    )

    assert len(output.robots) == 1
    assert output.robots[0].name == RobotName.PHINEAS.value
    assert math.isclose(
        output.robots[0].theta_rad,
        math.pi / 2.0,
        abs_tol=0.1,
    )


def test_should_build_aruco_pipeline_config_when_cli_flags_provided():
    parser = build_arg_parser()

    default_args = parser.parse_args([])
    default_cfg = build_pipeline_config(default_args)
    custom_args = parser.parse_args(
        [
            "--robot-detector",
            "aruco",
            "--aruco-dictionary",
            "DICT_5X5_50",
            "--aruco-ids",
            "3,7",
        ]
    )
    custom_cfg = build_pipeline_config(custom_args)

    assert default_cfg.robot_detector == RobotDetector.TRIANGLE
    assert default_cfg.aruco is not None
    assert default_cfg.aruco.dictionary_name == DEFAULT_ARUCO_DICTIONARY
    assert default_cfg.aruco.marker_ids == {
        RobotName.PHINEAS.value: 0,
        RobotName.FERB.value: 1,
    }
    assert custom_cfg.robot_detector == RobotDetector.ARUCO
    assert custom_cfg.aruco is not None
    assert custom_cfg.aruco.dictionary_name == "DICT_5X5_50"
    assert custom_cfg.aruco.marker_ids == {
        RobotName.PHINEAS.value: 3,
        RobotName.FERB.value: 7,
    }


def test_should_populate_safety_and_overlay_when_safety_holder_passed():
    image = _make_synthetic_arena_image()
    homography, corners = calibrate_frame(image)
    safety = ViewerSafety()

    without_safety = process_frame(
        image,
        homography,
        corners_px=corners,
    )
    with_safety = process_frame(
        image,
        homography,
        corners_px=corners,
        safety=safety,
        now_s=1.0,
    )

    assert without_safety.safety is None
    assert with_safety.safety is not None
    assert RobotName.PHINEAS.value in with_safety.safety.safety.per_robot
    assert not np.array_equal(
        without_safety.views[ViewerView.RECTIFIED.value],
        with_safety.views[ViewerView.RECTIFIED.value],
    )


def test_should_publish_robot_safety_in_snapshot_when_camera_state_updated():
    image = _make_synthetic_arena_image()
    state = CameraViewerState()

    state.update_from_frame(image)
    snapshot = state.get_snapshot()

    assert snapshot is not None
    assert snapshot.is_calibrated is True
    assert len(snapshot.robots) == 1
    assert snapshot.robots[0].name == RobotName.PHINEAS.value


def test_should_discard_cube_inside_dilated_robot_hull_when_viewer_processes_frame():
    image = _make_synthetic_arena_image()
    # Add a small orange-ish/red cube blob right next to the Phineas triangle (inside dilation)
    cv2.rectangle(
        image,
        (730, 292),
        (746, 308),
        (0, 0, 255),
        -1,
    )
    homography, corners = calibrate_frame(image)

    output = process_frame(
        image,
        homography,
        corners_px=corners,
    )

    red_cubes = [c for c in output.cubes if c.color == CubeColor.RED.value]
    assert len(red_cubes) == 1
