"""Pure world-frame vision pipeline extracting tracked cubes and robot poses."""

import math
from collections.abc import Sequence
from dataclasses import dataclass, field
from typing import Any

import cv2
import numpy as np

from overhead_core.aruco_robots import (
    ArucoRobotConfig,
    detect_aruco_robots,
)
from overhead_core.constants import (
    ARENA_HEIGHT_M,
    ARENA_WIDTH_M,
    CAM_HEIGHT_M,
    CUBE_HEIGHT_M,
    DEFAULT_CAMERA_CENTER_WORLD,
    DEFAULT_CUBE_HSV_RANGES,
    DEFAULT_DETECTION_CONFIDENCE,
    DEFAULT_MIN_AREA_PX,
    DEFAULT_ROBOT_HEADING_OFFSETS_RAD,
    DEFAULT_ROBOT_HSV_RANGES,
    DEFAULT_ROBOT_MIN_AREA_PX,
    DEFAULT_ROBOT_NAMES,
    DEFAULT_ROBOT_POSITION_OFFSETS_M,
    DEFAULT_TRIANGLE_HEADING_RULE,
    ERR_UNKNOWN_ROBOT_DETECTOR_FMT,
    HEADING_STEP_PX,
    MAX_CUBE_AREA_PX,
    ROBOT_HULL_DILATION_PX,
    ROBOT_MARKER_EDGE_MARGIN_PX,
    ROBOT_MARKER_HEIGHT_M,
    ROBOT_MARKER_MAX_AREA_PX,
    ROBOT_MARKER_MIN_EDGE_AREA_PX,
    ROBOT_MARKER_MIN_SATURATION,
    ROBOT_MARKER_MIN_TRIANGLE_FILL,
    ROBOT_MARKER_MIN_VALUE,
    ROBOT_MARKER_REJECT_EXCLUDE_MIN_AREA_PX,
    RobotDetector,
    TriangleHeadingRule,
)
from overhead_core.cubes import detect_cubes
from overhead_core.geometry import (
    image_to_world,
    wrap_angle_rad,
)
from overhead_core.parallax import correct_parallax
from overhead_core.tracker import CubeTracker
from overhead_core.triangle import heading_to_world, triangle_pose
from overhead_core.types import RobotPose

HsvBoundsMap = dict[str, list[tuple[Any, Any]]]


@dataclass(frozen=True)
class WorldFrameConfig:
    """Configuration for detecting cubes and robots in world floor coordinates."""

    hsv_ranges: HsvBoundsMap = field(
        default_factory=lambda: dict(DEFAULT_CUBE_HSV_RANGES),
    )
    robot_hsv_ranges: HsvBoundsMap = field(
        default_factory=lambda: dict(DEFAULT_ROBOT_HSV_RANGES),
    )
    min_area_px: int = DEFAULT_MIN_AREA_PX
    robot_min_area_px: int = DEFAULT_ROBOT_MIN_AREA_PX
    camera_center_world: tuple[float, float] = DEFAULT_CAMERA_CENTER_WORLD
    cam_height_m: float = CAM_HEIGHT_M
    arena_width_m: float = ARENA_WIDTH_M
    arena_height_m: float = ARENA_HEIGHT_M
    robot_names: tuple[str, ...] = DEFAULT_ROBOT_NAMES
    max_area_px: int = MAX_CUBE_AREA_PX
    robot_detector: RobotDetector = RobotDetector.TRIANGLE
    aruco: ArucoRobotConfig | None = None
    robot_heading_offsets_rad: dict[str, float] = field(
        default_factory=lambda: dict(DEFAULT_ROBOT_HEADING_OFFSETS_RAD),
    )
    robot_position_offsets_m: dict[str, tuple[float, float]] = field(
        default_factory=lambda: dict(DEFAULT_ROBOT_POSITION_OFFSETS_M),
    )
    triangle_heading_rule: TriangleHeadingRule = DEFAULT_TRIANGLE_HEADING_RULE


def _build_hsv_mask(
    hsv_frame: np.ndarray,
    ranges: list[tuple[Any, Any]],
) -> np.ndarray:
    """Builds a binary mask combining one or more HSV (lower, upper) bounds."""
    mask = np.zeros(
        hsv_frame.shape[:2],
        dtype=np.uint8,
    )
    for lower_b, upper_b in ranges:
        sub_mask = cv2.inRange(
            hsv_frame,
            np.asarray(
                lower_b,
                dtype=np.uint8,
            ),
            np.asarray(
                upper_b,
                dtype=np.uint8,
            ),
        )
        mask = cv2.bitwise_or(
            mask,
            sub_mask,
        )

    return mask


def _contour_median_sv(
    hsv_frame: np.ndarray,
    contour: np.ndarray,
) -> tuple[float, float] | None:
    """Computes median (saturation, value) inside a contour using its bounding box."""
    x_px, y_px, width_px, height_px = cv2.boundingRect(contour)
    if width_px <= 0 or height_px <= 0:
        return None

    local_mask = np.zeros(
        (height_px, width_px),
        dtype=np.uint8,
    )
    cv2.drawContours(
        local_mask,
        [contour],
        -1,
        255,
        thickness=-1,
        offset=(-x_px, -y_px),
    )
    roi_hsv = hsv_frame[y_px : y_px + height_px, x_px : x_px + width_px]
    pixels_hsv = roi_hsv[local_mask > 0]
    if pixels_hsv.size == 0:
        return None

    return (
        float(np.median(pixels_hsv[:, 1])),
        float(np.median(pixels_hsv[:, 2])),
    )


def _is_valid_marker(
    hsv_frame: np.ndarray,
    contour: np.ndarray,
    *,
    hull: np.ndarray,
    hull_area: float,
) -> bool:
    """Returns True when a color blob looks like a robot roof triangle, not a hand."""
    if hull_area > ROBOT_MARKER_MAX_AREA_PX:
        return False

    triangle_area, _ = cv2.minEnclosingTriangle(hull)
    if triangle_area <= 0.0:
        return False

    if (hull_area / float(triangle_area)) < ROBOT_MARKER_MIN_TRIANGLE_FILL:
        return False

    median_sv = _contour_median_sv(
        hsv_frame,
        contour,
    )
    if median_sv is None:
        return False

    median_s, median_v = median_sv
    return median_s >= ROBOT_MARKER_MIN_SATURATION and median_v >= ROBOT_MARKER_MIN_VALUE


def _select_robot_marker(
    hsv_frame: np.ndarray,
    robot_mask: np.ndarray,
    *,
    min_area_px: int,
) -> tuple[np.ndarray | None, np.ndarray | None, list[np.ndarray]]:
    """Selects the largest valid triangle contour/hull and returns rejected large hulls."""
    contours, _ = cv2.findContours(
        robot_mask,
        cv2.RETR_EXTERNAL,
        cv2.CHAIN_APPROX_SIMPLE,
    )
    best_contour: np.ndarray | None = None
    best_hull: np.ndarray | None = None
    best_hull_area = 0.0
    rejected_large_hulls: list[np.ndarray] = []

    for contour in contours:
        hull = cv2.convexHull(contour)
        hull_area = float(cv2.contourArea(hull))
        if hull_area < min_area_px:
            continue

        is_valid_marker = _is_valid_marker(
            hsv_frame,
            contour,
            hull=hull,
            hull_area=hull_area,
        )
        if not is_valid_marker:
            # Only big rejected blobs (a hand, an arm) hide cubes; a pile of touching red
            # cubes is smaller than this and must stay visible.
            if hull_area >= ROBOT_MARKER_REJECT_EXCLUDE_MIN_AREA_PX:
                rejected_large_hulls.append(hull)
            continue

        if hull_area > best_hull_area:
            best_contour = contour
            best_hull = hull
            best_hull_area = hull_area

    return best_contour, best_hull, rejected_large_hulls


def _detect_robot_triangle_hulls(
    frame: np.ndarray,
    config: WorldFrameConfig,
) -> list[np.ndarray]:
    """Returns convex hulls of valid robot triangles and rejected large marker blobs."""
    if frame is None or frame.size == 0:
        return []

    hsv_frame = cv2.cvtColor(
        frame,
        cv2.COLOR_BGR2HSV,
    )
    hulls: list[np.ndarray] = []
    for robot_name in config.robot_names:
        ranges = config.robot_hsv_ranges.get(robot_name)
        if not ranges:
            continue

        robot_mask = _build_hsv_mask(
            hsv_frame,
            ranges,
        )
        _best_contour, best_hull, rejected_large_hulls = _select_robot_marker(
            hsv_frame,
            robot_mask,
            min_area_px=config.robot_min_area_px,
        )
        if best_hull is not None:
            hulls.append(best_hull)
        hulls.extend(rejected_large_hulls)

    return hulls


def _is_inside_any_hull(
    u_px: float,
    v_px: float,
    hulls: list[np.ndarray],
    *,
    dilation_px: int,
) -> bool:
    """Returns True when (u_px, v_px) lies within dilation_px of any convex hull."""
    margin = -float(dilation_px)
    return any(cv2.pointPolygonTest(hull, (u_px, v_px), True) >= margin for hull in hulls)


def detect_filtered_cubes(
    frame: np.ndarray,
    *,
    config: WorldFrameConfig,
) -> list[tuple[str, float, float, float]]:
    """Detects cubes in image pixels while discarding blobs inside dilated robot hulls.

    Args:
        frame: Input BGR camera frame.
        config: Vision configuration containing cube/robot HSV bounds and area thresholds.

    Returns:
        List of raw cube detections formatted as (color, u_px, v_px, area_px).
    """
    raw_dets = detect_cubes(
        frame,
        None,
        config.hsv_ranges,
        min_area_px=config.min_area_px,
        max_area_px=config.max_area_px,
    )
    if config.robot_detector != RobotDetector.TRIANGLE:
        return raw_dets

    robot_hulls = _detect_robot_triangle_hulls(
        frame,
        config,
    )
    if not robot_hulls:
        return raw_dets

    # Discard spurious color blobs on the robot roof marker (cubes cannot sit under it).
    return [
        det
        for det in raw_dets
        if not _is_inside_any_hull(
            det[1],
            det[2],
            robot_hulls,
            dilation_px=ROBOT_HULL_DILATION_PX,
        )
    ]


def process_cubes(
    frame: np.ndarray,
    *,
    homography: np.ndarray,
    tracker: CubeTracker,
    now_s: float,
    config: WorldFrameConfig | None = None,
    occluders: Sequence[tuple[float, float]] = (),
    robots: Sequence[RobotPose] = (),
) -> list[tuple[int, str, float, float, float]]:
    """Detects cubes, projects them to parallax-corrected world meters, and updates tracks.

    Args:
        frame: Input BGR camera frame.
        homography: 3x3 homography mapping image pixels to world arena meters.
        tracker: Stateful CubeTracker maintaining persistent cube track IDs.
        now_s: Current monotonic timestamp in seconds.
        config: Optional vision and geometry configuration.
        occluders: Optional sequence of (x_m, y_m) robot positions in world meters
            that may occlude nearby cube tracks.
        robots: Optional sequence of RobotPose objects used to dead-reckon
            carried cubes hidden inside a robot's scoop.

    Returns:
        List of active tracked cubes as (track_id, color, x_m, y_m, confidence).
    """
    cfg = config if config is not None else WorldFrameConfig()
    center_arr = np.asarray(
        cfg.camera_center_world,
        dtype=np.float64,
    )
    raw_dets = detect_filtered_cubes(
        frame,
        config=cfg,
    )

    floor_dets: list[tuple[str, float, float, float]] = []
    for color, u_px, v_px, _area in raw_dets:
        seen_world = image_to_world(
            homography,
            [[u_px, v_px]],
        )
        corrected_floor = correct_parallax(
            seen_world,
            center_arr,
            object_height_m=CUBE_HEIGHT_M,
            cam_height_m=cfg.cam_height_m,
        )
        floor_dets.append(
            (
                color,
                float(corrected_floor[0, 0]),
                float(corrected_floor[0, 1]),
                DEFAULT_DETECTION_CONFIDENCE,
            )
        )

    return tracker.update(
        floor_dets,
        now_s,
        occluders=occluders,
        robots=robots,
    )


def _apply_robot_pose_offset(
    x_m: float,
    y_m: float,
    theta_rad: float,
    *,
    heading_offset_rad: float,
    position_offset_m: tuple[float, float],
) -> tuple[float, float, float]:
    """Applies per-robot heading and (forward_m, left_m) calibration offsets."""
    final_theta = wrap_angle_rad(theta_rad + heading_offset_rad)
    forward_m, left_m = position_offset_m
    cos_theta = math.cos(final_theta)
    sin_theta = math.sin(final_theta)
    world_x = x_m + (forward_m * cos_theta - left_m * sin_theta)
    world_y = y_m + (forward_m * sin_theta + left_m * cos_theta)
    return world_x, world_y, final_theta


def _is_marker_cut_by_image_edge(
    contour: np.ndarray,
    *,
    image_width_px: int,
    image_height_px: int,
) -> bool:
    """Returns whether a marker touches the image edge and has lost part of its area.

    A marker that only grazes the edge (a robot parked at the border) keeps its full area and its
    heading stays correct, so it still gives a pose.
    """
    x_px, y_px, width_px, height_px = cv2.boundingRect(contour)
    x_end_px = x_px + width_px
    y_end_px = y_px + height_px
    is_touching_edge = (
        x_px <= ROBOT_MARKER_EDGE_MARGIN_PX
        or y_px <= ROBOT_MARKER_EDGE_MARGIN_PX
        or x_end_px >= image_width_px - ROBOT_MARKER_EDGE_MARGIN_PX
        or y_end_px >= image_height_px - ROBOT_MARKER_EDGE_MARGIN_PX
    )
    if not is_touching_edge:
        return False

    hull_area_px = float(cv2.contourArea(cv2.convexHull(contour)))
    return hull_area_px < ROBOT_MARKER_MIN_EDGE_AREA_PX


def _detect_triangle_robot_poses(
    frame: np.ndarray,
    *,
    homography: np.ndarray,
    config: WorldFrameConfig,
) -> dict[str, RobotPose]:
    """Detects robot triangle markers and returns parallax-corrected world poses."""
    center_arr = np.asarray(
        config.camera_center_world,
        dtype=np.float64,
    )
    hsv_frame = cv2.cvtColor(
        frame,
        cv2.COLOR_BGR2HSV,
    )

    poses: dict[str, RobotPose] = {}
    for robot_name in config.robot_names:
        ranges = config.robot_hsv_ranges.get(robot_name)
        if not ranges:
            continue

        robot_mask = _build_hsv_mask(
            hsv_frame,
            ranges,
        )
        best_contour, _best_hull, _rejected = _select_robot_marker(
            hsv_frame,
            robot_mask,
            min_area_px=config.robot_min_area_px,
        )
        if best_contour is None:
            continue
        if _is_marker_cut_by_image_edge(
            best_contour,
            image_width_px=frame.shape[1],
            image_height_px=frame.shape[0],
        ):
            continue

        filtered_mask = np.zeros_like(robot_mask)
        cv2.drawContours(
            filtered_mask,
            [best_contour],
            -1,
            255,
            thickness=-1,
        )
        pose = triangle_pose(
            filtered_mask,
            min_area_px=config.robot_min_area_px,
            heading_rule=config.triangle_heading_rule,
        )
        if pose is None:
            continue

        u_px, v_px, theta_img = pose
        seen_world = image_to_world(
            homography,
            [[u_px, v_px]],
        )
        corrected_floor = correct_parallax(
            seen_world,
            center_arr,
            object_height_m=ROBOT_MARKER_HEIGHT_M,
            cam_height_m=config.cam_height_m,
        )
        theta_world = heading_to_world(
            homography,
            u_px,
            v_px,
            theta_img=theta_img,
            step_px=HEADING_STEP_PX,
        )
        world_x, world_y, final_theta = _apply_robot_pose_offset(
            float(corrected_floor[0, 0]),
            float(corrected_floor[0, 1]),
            theta_world,
            heading_offset_rad=config.robot_heading_offsets_rad.get(
                robot_name,
                0.0,
            ),
            position_offset_m=config.robot_position_offsets_m.get(
                robot_name,
                (0.0, 0.0),
            ),
        )
        poses[robot_name] = RobotPose(
            name=robot_name,
            x=world_x,
            y=world_y,
            theta=final_theta,
            confidence=DEFAULT_DETECTION_CONFIDENCE,
        )

    return poses


def detect_robot_poses(
    frame: np.ndarray,
    *,
    homography: np.ndarray,
    config: WorldFrameConfig | None = None,
) -> dict[str, RobotPose]:
    """Detects robot markers using the configured backend and returns world poses.

    Args:
        frame: Input BGR camera frame.
        homography: 3x3 homography mapping image pixels to world arena meters.
        config: Optional vision and geometry configuration.

    Returns:
        Mapping from detected robot name to its RobotPose in world coordinates.

    Raises:
        ValueError: If config.robot_detector is not a recognized RobotDetector value.
    """
    if frame is None or frame.size == 0:
        return {}

    cfg = config if config is not None else WorldFrameConfig()
    if cfg.robot_detector == RobotDetector.ARUCO:
        return detect_aruco_robots(
            frame,
            homography=homography,
            config=cfg.aruco,
            camera_center_world=cfg.camera_center_world,
            cam_height_m=cfg.cam_height_m,
        )

    if cfg.robot_detector != RobotDetector.TRIANGLE:
        raise ValueError(
            ERR_UNKNOWN_ROBOT_DETECTOR_FMT.format(cfg.robot_detector),
        )

    return _detect_triangle_robot_poses(
        frame,
        homography=homography,
        config=cfg,
    )
