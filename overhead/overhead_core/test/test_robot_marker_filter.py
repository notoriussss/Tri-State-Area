"""Unit and real-photo tests for robot triangle marker filtering and hand exclusion."""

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
from overhead_core.world_frame import (
    WorldFrameConfig,
    detect_filtered_cubes,
    detect_robot_poses,
)

FIXTURES_DIR: Path = Path(__file__).parent / "fixtures"

# The 2026-11-24 fixtures show the retired red (Phineas) and orange (Ferb) roof triangles.
LEGACY_ROBOT_HSV_RANGES: dict[str, list[tuple[tuple[int, int, int], tuple[int, int, int]]]] = {
    RobotName.PHINEAS.value: [
        ((0, 100, 100), (4, 255, 255)),
        ((170, 100, 100), (180, 255, 255)),
    ],
    RobotName.FERB.value: [
        ((6, 150, 60), (20, 255, 255)),
    ],
}
FERB_EAST_FIXTURE_PATH: Path = FIXTURES_DIR / "arena_ferb_east_2026-11-24.jpg"
TWO_ROBOTS_FIXTURE_PATH: Path = FIXTURES_DIR / "arena_two_robots_2026-11-24.jpg"

LIGHT_FLOOR_BGR: tuple[int, int, int] = (230, 230, 230)


def _hsv_to_bgr(
    h_val: int,
    s_val: int,
    v_val: int,
) -> tuple[int, int, int]:
    """Converts a single OpenCV HSV pixel to a BGR tuple."""
    hsv_pixel = np.array(
        [[[h_val, s_val, v_val]]],
        dtype=np.uint8,
    )
    bgr_pixel = cv2.cvtColor(
        hsv_pixel,
        cv2.COLOR_HSV2BGR,
    )[0, 0]
    return (
        int(bgr_pixel[0]),
        int(bgr_pixel[1]),
        int(bgr_pixel[2]),
    )


def _make_blank_arena() -> tuple[np.ndarray, np.ndarray]:
    """Creates a synthetic light-floor arena image and its homography."""
    frame = np.full(
        (600, 900, 3),
        LIGHT_FLOOR_BGR,
        dtype=np.uint8,
    )
    cv2.rectangle(
        frame,
        (40, 30),
        (860, 570),
        (0, 0, 0),
        20,
    )
    corners = detect_arena_corners(frame)
    homography = compute_homography(
        corners,
        ARENA_WIDTH_M,
        ARENA_HEIGHT_M,
    )
    return frame, homography


def _draw_skin_hand_blob(
    frame: np.ndarray,
    *,
    origin_uv: tuple[int, int],
) -> None:
    """Draws an irregular ~5000 px skin-colored blob (H=9, S=170, V=66)."""
    skin_bgr = _hsv_to_bgr(9, 170, 66)
    ox, oy = origin_uv
    hand_pts = np.array(
        [
            [ox, oy],
            [ox + 95, oy],
            [ox + 95, oy + 30],
            [ox + 35, oy + 30],
            [ox + 35, oy + 95],
            [ox, oy + 95],
        ],
        dtype=np.int32,
    )
    cv2.fillPoly(
        frame,
        [hand_pts],
        skin_bgr,
    )


def test_should_detect_green_triangle_when_valid_marker_on_light_floor() -> None:
    frame, homography = _make_blank_arena()
    green_bgr = _hsv_to_bgr(64, 193, 44)
    triangle_pts = np.array(
        [
            [450, 300],
            [300, 250],
            [300, 350],
        ],
        dtype=np.int32,
    )
    cv2.fillPoly(
        frame,
        [triangle_pts],
        green_bgr,
    )
    config = WorldFrameConfig(robot_names=(RobotName.FERB.value,))

    poses = detect_robot_poses(
        frame,
        homography=homography,
        config=config,
    )

    assert RobotName.FERB.value in poses


def test_should_ignore_skin_blob_and_still_find_adjacent_robot_triangle() -> None:
    frame, homography = _make_blank_arena()
    _draw_skin_hand_blob(
        frame,
        origin_uv=(200, 220),
    )
    config = WorldFrameConfig(robot_names=(RobotName.FERB.value,))

    hand_only_poses = detect_robot_poses(
        frame,
        homography=homography,
        config=config,
    )

    green_bgr = _hsv_to_bgr(64, 193, 44)
    triangle_pts = np.array(
        [
            [450, 300],
            [300, 250],
            [300, 350],
        ],
        dtype=np.int32,
    )
    cv2.fillPoly(
        frame,
        [triangle_pts],
        green_bgr,
    )
    with_robot_poses = detect_robot_poses(
        frame,
        homography=homography,
        config=config,
    )

    assert RobotName.FERB.value not in hand_only_poses
    assert RobotName.FERB.value in with_robot_poses


def test_should_not_create_cubes_when_skin_blobs_are_near_rejected_hand() -> None:
    frame, _homography = _make_blank_arena()
    _draw_skin_hand_blob(
        frame,
        origin_uv=(200, 220),
    )
    skin_bgr = _hsv_to_bgr(9, 170, 66)
    for finger_idx in range(3):
        cx = 245 + finger_idx * 22
        cv2.circle(
            frame,
            (cx, 275),
            9,
            skin_bgr,
            -1,
        )
    # Skin only hides cubes when it falls in a marker hue band, as it did with orange markers.
    config = WorldFrameConfig(
        robot_names=(RobotName.FERB.value,),
        robot_hsv_ranges=LEGACY_ROBOT_HSV_RANGES,
    )

    cubes = detect_filtered_cubes(
        frame,
        config=config,
    )

    assert cubes == []


LEGACY_ROBOT_MIN_AREA_PX: int = 1200


def test_should_detect_the_visible_robots_in_real_photos_when_marker_filter_active() -> None:
    config = WorldFrameConfig(
        robot_hsv_ranges=LEGACY_ROBOT_HSV_RANGES,
        robot_min_area_px=LEGACY_ROBOT_MIN_AREA_PX,
    )
    expected_robots_by_path = {
        FERB_EAST_FIXTURE_PATH: {RobotName.FERB.value},
        TWO_ROBOTS_FIXTURE_PATH: {
            RobotName.PHINEAS.value,
            RobotName.FERB.value,
        },
    }
    for path, expected_robots in expected_robots_by_path.items():
        raw_bytes = np.fromfile(
            str(path),
            dtype=np.uint8,
        )
        frame = cv2.imdecode(
            raw_bytes,
            cv2.IMREAD_COLOR,
        )
        assert frame is not None
        corners = detect_arena_corners(frame)
        homography = compute_homography(
            corners,
            ARENA_WIDTH_M,
            ARENA_HEIGHT_M,
        )

        poses = detect_robot_poses(
            frame,
            homography=homography,
            config=config,
        )

        assert set(poses.keys()) == expected_robots
