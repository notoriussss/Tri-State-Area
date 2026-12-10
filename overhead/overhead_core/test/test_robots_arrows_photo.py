"""Regression tests for the purple (Phineas) and green (Ferb) roof arrows on live frames."""

import math
from pathlib import Path

import cv2
import numpy as np
from overhead_core.constants import (
    ARENA_HEIGHT_M,
    ARENA_WIDTH_M,
    DEFAULT_ROBOT_HSV_RANGES,
    ROBOT_HULL_DILATION_PX,
    RobotName,
)
from overhead_core.geometry import (
    compute_homography,
    detect_arena_corners,
)
from overhead_core.world_frame import (
    WorldFrameConfig,
    detect_filtered_cubes,
    detect_robot_poses,
)
from overhead_core.world_pipeline import (
    DetectionStepResult,
    WorldPipeline,
)

FIXTURES_DIR: Path = Path(__file__).parent / "fixtures"
FIXTURE_PATH: Path = FIXTURES_DIR / "arena_green_purple_arrows_2026-12-02.jpg"
DIM_PURPLE_FIXTURE_PATH: Path = FIXTURES_DIR / "arena_dim_purple_arrow_2026-12-02.jpg"
DARK_GREEN_FIXTURE_PATH: Path = FIXTURES_DIR / "arena_dark_green_arrow_2026-12-02.jpg"
CUT_PURPLE_FIXTURE_PATH: Path = FIXTURES_DIR / "arena_purple_arrow_cut_by_edge_2026-12-02.jpg"
INSIDE_PURPLE_FIXTURE_PATH: Path = FIXTURES_DIR / "arena_purple_arrow_inside_2026-12-02.jpg"
# Phineas parked at the left border: the arrow's rear touches the image edge but is intact.
PARKED_AT_EDGE_FIXTURE_PATH: Path = (
    FIXTURES_DIR / "arena_purple_arrow_parked_at_edge_2026-12-02.jpg"
)
# Both robots sit on the left side, Phineas (purple) below Ferb (green), arrows toward the zone.
LEFT_HALF_MAX_X_M: float = ARENA_WIDTH_M / 2
MAX_EAST_HEADING_ERROR_RAD: float = math.radians(15.0)


def _run_live_arrows_pipeline(fixture_path: Path) -> DetectionStepResult:
    """Runs the world pipeline with default config on a live arrows fixture."""
    frame = cv2.imdecode(
        np.fromfile(
            fixture_path,
            dtype=np.uint8,
        ),
        cv2.IMREAD_COLOR,
    )
    assert frame is not None
    homography = compute_homography(
        detect_arena_corners(frame),
        ARENA_WIDTH_M,
        ARENA_HEIGHT_M,
    )
    return WorldPipeline(WorldFrameConfig()).detect_and_track(
        frame,
        homography=homography,
        now_s=1.0,
    )


def test_should_detect_purple_phineas_and_green_ferb_when_live_arrows_frame_processed() -> None:
    detection = _run_live_arrows_pipeline(FIXTURE_PATH)

    assert set(detection.seen_robots.keys()) == {
        RobotName.PHINEAS.value,
        RobotName.FERB.value,
    }
    phineas = detection.seen_robots[RobotName.PHINEAS.value]
    ferb = detection.seen_robots[RobotName.FERB.value]
    assert phineas.x < LEFT_HALF_MAX_X_M
    assert ferb.x < LEFT_HALF_MAX_X_M
    assert phineas.y < ferb.y
    assert abs(phineas.theta) < MAX_EAST_HEADING_ERROR_RAD
    assert abs(ferb.theta) < MAX_EAST_HEADING_ERROR_RAD


def test_should_track_no_cubes_when_live_arrows_frame_has_only_robots_and_zone() -> None:
    detection = _run_live_arrows_pipeline(FIXTURE_PATH)

    assert detection.tracked_cubes == []


def test_should_detect_dim_purple_phineas_and_no_cubes_when_exposure_drifts() -> None:
    detection = _run_live_arrows_pipeline(DIM_PURPLE_FIXTURE_PATH)

    assert set(detection.seen_robots.keys()) == {
        RobotName.PHINEAS.value,
        RobotName.FERB.value,
    }
    phineas = detection.seen_robots[RobotName.PHINEAS.value]
    assert abs(phineas.theta) < MAX_EAST_HEADING_ERROR_RAD
    assert detection.tracked_cubes == []


def test_should_detect_dark_green_ferb_only_and_no_cubes_when_exposure_darkens() -> None:
    detection = _run_live_arrows_pipeline(DARK_GREEN_FIXTURE_PATH)

    assert set(detection.seen_robots.keys()) == {RobotName.FERB.value}
    ferb = detection.seen_robots[RobotName.FERB.value]
    assert abs(ferb.theta) < MAX_EAST_HEADING_ERROR_RAD
    assert detection.tracked_cubes == []


def test_should_omit_phineas_pose_and_exclude_cubes_when_purple_arrow_cut_by_image_edge() -> None:
    frame = cv2.imdecode(
        np.fromfile(
            CUT_PURPLE_FIXTURE_PATH,
            dtype=np.uint8,
        ),
        cv2.IMREAD_COLOR,
    )
    assert frame is not None
    homography = compute_homography(
        detect_arena_corners(frame),
        ARENA_WIDTH_M,
        ARENA_HEIGHT_M,
    )
    config = WorldFrameConfig()
    hsv_frame = cv2.cvtColor(
        frame,
        cv2.COLOR_BGR2HSV,
    )
    lower_b, upper_b = DEFAULT_ROBOT_HSV_RANGES[RobotName.PHINEAS.value][0]
    purple_mask = cv2.inRange(
        hsv_frame,
        np.asarray(lower_b, dtype=np.uint8),
        np.asarray(upper_b, dtype=np.uint8),
    )
    contours, _ = cv2.findContours(
        purple_mask,
        cv2.RETR_EXTERNAL,
        cv2.CHAIN_APPROX_SIMPLE,
    )
    assert contours
    purple_hull = cv2.convexHull(max(contours, key=cv2.contourArea))

    poses = detect_robot_poses(
        frame,
        homography=homography,
        config=config,
    )
    cubes = detect_filtered_cubes(
        frame,
        config=config,
    )

    assert RobotName.PHINEAS.value not in poses
    for _color, u_px, v_px, _area in cubes:
        dist_px = cv2.pointPolygonTest(
            purple_hull,
            (u_px, v_px),
            True,
        )
        assert dist_px < -float(ROBOT_HULL_DILATION_PX)


def test_should_detect_phineas_when_purple_arrow_fully_inside_image() -> None:
    frame = cv2.imdecode(
        np.fromfile(
            INSIDE_PURPLE_FIXTURE_PATH,
            dtype=np.uint8,
        ),
        cv2.IMREAD_COLOR,
    )
    assert frame is not None
    homography = compute_homography(
        detect_arena_corners(frame),
        ARENA_WIDTH_M,
        ARENA_HEIGHT_M,
    )

    poses = detect_robot_poses(
        frame,
        homography=homography,
        config=WorldFrameConfig(),
    )

    assert RobotName.PHINEAS.value in poses


def test_should_detect_phineas_heading_east_when_parked_arrow_grazes_left_edge() -> None:
    frame = cv2.imdecode(
        np.fromfile(
            PARKED_AT_EDGE_FIXTURE_PATH,
            dtype=np.uint8,
        ),
        cv2.IMREAD_COLOR,
    )
    assert frame is not None
    homography = compute_homography(
        detect_arena_corners(frame),
        ARENA_WIDTH_M,
        ARENA_HEIGHT_M,
    )

    poses = detect_robot_poses(
        frame,
        homography=homography,
        config=WorldFrameConfig(),
    )

    assert abs(poses[RobotName.PHINEAS.value].theta) < MAX_EAST_HEADING_ERROR_RAD
