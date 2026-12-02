"""Regression tests for the purple (Phineas) and green (Ferb) roof arrows on live frames."""

import math
from pathlib import Path

import cv2
import numpy as np
from overhead_core.constants import (
    ARENA_HEIGHT_M,
    ARENA_WIDTH_M,
    RobotName,
)
from overhead_core.geometry import (
    compute_homography,
    detect_arena_corners,
)
from overhead_core.world_frame import WorldFrameConfig
from overhead_core.world_pipeline import (
    DetectionStepResult,
    WorldPipeline,
)

FIXTURES_DIR: Path = Path(__file__).parent / "fixtures"
FIXTURE_PATH: Path = FIXTURES_DIR / "arena_green_purple_arrows_2026-12-02.jpg"
DIM_PURPLE_FIXTURE_PATH: Path = FIXTURES_DIR / "arena_dim_purple_arrow_2026-12-02.jpg"
DARK_GREEN_FIXTURE_PATH: Path = FIXTURES_DIR / "arena_dark_green_arrow_2026-12-02.jpg"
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
