"""Pure safety overlay rendering for the rectified overhead viewer image."""

import math
from collections.abc import Sequence
from dataclasses import dataclass

import cv2
import numpy as np

from overhead_core.constants import (
    ARENA_HEIGHT_M,
    CAM_HEIGHT_M,
    COLLISION_LEVEL_COLOR_BGR,
    COLLISION_SLOW_DIST_M,
    COLLISION_STOP_DIST_M,
    COLOR_BGR_GRAY,
    COLOR_BGR_RED,
    COLOR_BGR_ZONE_OUTLINE,
    DEFAULT_CAMERA_CENTER_WORLD,
    DEFAULT_RECTIFY_PX_PER_M,
    DEFAULT_ZONE_RECT,
    FONT_SCALE_LABEL,
    LABEL_OFFSET_X_PX,
    LABEL_OUTLINE_THICKNESS_PX,
    METERS_TO_CM,
    RADAR_MAX_RANGE_M,
    RADAR_SECTOR_COUNT,
    RADAR_SPOKE_MAX_LEN_PX,
    RADAR_SPOKE_THICKNESS_PX,
    RECTIFY_MARGIN_M,
    ROBOT_MARKER_HEIGHT_M,
    ROBOT_SAFETY_RING_THICKNESS_PX,
    ROBOT_SCOOP_POCKETS_M,
    SAFETY_CIRCLE_ALPHA,
    SAFETY_CIRCLE_GRAY_THICKNESS_PX,
    SAFETY_CIRCLE_RED_THICKNESS_PX,
    SAFETY_LABEL_OFFSET_Y_PX,
    SCOOP_POCKET_COLOR_BGR,
    SCOOP_POCKET_HEIGHT_M,
    SCOOP_POCKET_THICKNESS_PX,
    VELOCITY_ZERO_EPSILON,
    ZONE_OUTLINE_THICKNESS_PX,
    CollisionLevel,
    ObstacleKind,
)
from overhead_core.obstacles import robot_footprint_circles
from overhead_core.parallax import project_to_height
from overhead_core.types import (
    CollisionAssessment,
    Obstacle,
    RobotPose,
    SafetyResult,
)


@dataclass(frozen=True)
class SafetyOverlayConfig:
    """Geometry and delivery zone configuration for rectified safety overlays."""

    arena_height_m: float = ARENA_HEIGHT_M
    px_per_m: float = DEFAULT_RECTIFY_PX_PER_M
    margin_m: float = RECTIFY_MARGIN_M
    zone_rect: tuple[float, float, float, float] = DEFAULT_ZONE_RECT
    max_range_m: float = RADAR_MAX_RANGE_M
    cam_height_m: float = CAM_HEIGHT_M
    camera_center_world: tuple[float, float] = DEFAULT_CAMERA_CENTER_WORLD
    footprint_height_m: float = ROBOT_MARKER_HEIGHT_M
    scoop_height_m: float = SCOOP_POCKET_HEIGHT_M


def world_to_rectified_px(
    x_m: float,
    y_m: float,
    *,
    arena_height_m: float = ARENA_HEIGHT_M,
    px_per_m: float = DEFAULT_RECTIFY_PX_PER_M,
    margin_m: float = RECTIFY_MARGIN_M,
) -> tuple[int, int]:
    """Maps world meters (x, y) to rectified image pixel coordinates (u, v).

    Args:
        x_m: World x-coordinate in meters.
        y_m: World y-coordinate in meters.
        arena_height_m: Arena height along world +y in meters.
        px_per_m: Rectified image scale in pixels per meter.
        margin_m: Outer margin around the arena perimeter in meters.

    Returns:
        Pixel coordinates (u, v) in the rectified image.
    """
    u_px = int(round((x_m + margin_m) * px_per_m))
    v_px = int(round((arena_height_m + margin_m - y_m) * px_per_m))
    return u_px, v_px


def _draw_zone_outline(
    image_bgr: np.ndarray,
    *,
    config: SafetyOverlayConfig,
) -> None:
    """Draws the delivery zone rectangle outline on the rectified image."""
    x0_m, y0_m, x1_m, y1_m = config.zone_rect
    top_left_px = world_to_rectified_px(
        x0_m,
        y1_m,
        arena_height_m=config.arena_height_m,
        px_per_m=config.px_per_m,
        margin_m=config.margin_m,
    )
    bottom_right_px = world_to_rectified_px(
        x1_m,
        y0_m,
        arena_height_m=config.arena_height_m,
        px_per_m=config.px_per_m,
        margin_m=config.margin_m,
    )
    cv2.rectangle(
        image_bgr,
        top_left_px,
        bottom_right_px,
        COLOR_BGR_ZONE_OUTLINE,
        ZONE_OUTLINE_THICKNESS_PX,
    )


def _draw_obstacle_circles(
    image_bgr: np.ndarray,
    circles: Sequence[Obstacle],
    *,
    config: SafetyOverlayConfig,
) -> None:
    """Draws semi-transparent safety circles for non-robot obstacles."""
    overlay = image_bgr.copy()
    has_circles = False
    for circle in circles:
        if circle.kind == ObstacleKind.ROBOT:
            continue
        has_circles = True
        is_red = circle.kind == ObstacleKind.RED_CUBE
        color = COLOR_BGR_RED if is_red else COLOR_BGR_GRAY
        thickness = SAFETY_CIRCLE_RED_THICKNESS_PX if is_red else SAFETY_CIRCLE_GRAY_THICKNESS_PX
        center_px = world_to_rectified_px(
            circle.x_m,
            circle.y_m,
            arena_height_m=config.arena_height_m,
            px_per_m=config.px_per_m,
            margin_m=config.margin_m,
        )
        radius_px = max(
            1,
            int(round(circle.radius_m * config.px_per_m)),
        )
        cv2.circle(
            overlay,
            center_px,
            radius_px,
            color,
            thickness,
            lineType=cv2.LINE_AA,
        )

    if not has_circles:
        return

    drawn_mask = np.any(
        overlay != image_bgr,
        axis=2,
    )
    if not np.any(drawn_mask):
        return

    blended = cv2.addWeighted(
        overlay,
        SAFETY_CIRCLE_ALPHA,
        image_bgr,
        1.0 - SAFETY_CIRCLE_ALPHA,
        0.0,
    )
    image_bgr[drawn_mask] = blended[drawn_mask]


def _sector_color(free_dist_m: float) -> tuple[int, int, int]:
    """Maps a single radar sector's free distance to a severity BGR color."""
    if free_dist_m < COLLISION_STOP_DIST_M:
        return COLLISION_LEVEL_COLOR_BGR[CollisionLevel.STOP]
    if free_dist_m <= COLLISION_SLOW_DIST_M:
        return COLLISION_LEVEL_COLOR_BGR[CollisionLevel.SLOW]
    return COLLISION_LEVEL_COLOR_BGR[CollisionLevel.CLEAR]


def _draw_radar_spokes(
    image_bgr: np.ndarray,
    *,
    pose: RobotPose,
    sectors: Sequence[float],
    config: SafetyOverlayConfig,
) -> None:
    """Draws the 8 radar sector spokes centered on the robot pose."""
    center_px = world_to_rectified_px(
        pose.x,
        pose.y,
        arena_height_m=config.arena_height_m,
        px_per_m=config.px_per_m,
        margin_m=config.margin_m,
    )
    sector_width_rad = math.tau / RADAR_SECTOR_COUNT
    max_range_m = max(
        config.max_range_m,
        VELOCITY_ZERO_EPSILON,
    )
    for idx, dist_m in enumerate(sectors):
        clamped_m = min(
            max(0.0, dist_m),
            max_range_m,
        )
        spoke_len_px = RADAR_SPOKE_MAX_LEN_PX * (clamped_m / max_range_m)
        if spoke_len_px < 1.0:
            continue
        angle_rad = pose.theta + idx * sector_width_rad
        end_px = (
            int(round(center_px[0] + spoke_len_px * math.cos(angle_rad))),
            int(round(center_px[1] - spoke_len_px * math.sin(angle_rad))),
        )
        cv2.line(
            image_bgr,
            center_px,
            end_px,
            _sector_color(dist_m),
            RADAR_SPOKE_THICKNESS_PX,
            lineType=cv2.LINE_AA,
        )


def _format_safety_label(assessment: CollisionAssessment) -> str:
    """Formats the collision level and nearest obstacle distance in centimeters."""
    if assessment.nearest_dist_m < 0.0:
        return f"{assessment.level.value} --"
    dist_cm = assessment.nearest_dist_m * METERS_TO_CM
    return f"{assessment.level.value} {dist_cm:.0f}cm"


def scoop_pocket_outline(pose: RobotPose) -> list[tuple[float, float]]:
    """Returns the scoop pocket as a U polyline in the arena frame, or [] for an unknown robot.

    The points run from the left wing tip along the left wing, across the blade face and out
    along the right wing, so drawing them open shows where a held cube sits.

    Args:
        pose: Robot pose in the arena frame (meters, radians).

    Returns:
        Four (x_m, y_m) points in the arena frame, meters.
    """
    pocket = ROBOT_SCOOP_POCKETS_M.get(pose.name)
    if pocket is None:
        return []
    blade_ahead_m, tip_ahead_m, half_width_m = pocket
    cos_theta = math.cos(pose.theta)
    sin_theta = math.sin(pose.theta)
    robot_frame_points = [
        (tip_ahead_m, half_width_m),
        (blade_ahead_m, half_width_m),
        (blade_ahead_m, -half_width_m),
        (tip_ahead_m, -half_width_m),
    ]
    return [
        (
            pose.x + ahead_m * cos_theta - left_m * sin_theta,
            pose.y + ahead_m * sin_theta + left_m * cos_theta,
        )
        for ahead_m, left_m in robot_frame_points
    ]


def _draw_scoop_pocket(
    image_bgr: np.ndarray,
    *,
    pose: RobotPose,
    config: SafetyOverlayConfig,
) -> None:
    """Draws the robot's scoop pocket where the camera sees the top of the blade and wings."""
    outline = scoop_pocket_outline(pose)
    if not outline:
        return
    seen_outline = project_to_height(
        outline,
        config.camera_center_world,
        object_height_m=config.scoop_height_m,
        cam_height_m=config.cam_height_m,
    )
    points_px = np.array(
        [
            world_to_rectified_px(
                float(x_m),
                float(y_m),
                arena_height_m=config.arena_height_m,
                px_per_m=config.px_per_m,
                margin_m=config.margin_m,
            )
            for x_m, y_m in seen_outline
        ],
        dtype=np.int32,
    )
    cv2.polylines(
        image_bgr,
        [points_px],
        isClosed=False,
        color=SCOOP_POCKET_COLOR_BGR,
        thickness=SCOOP_POCKET_THICKNESS_PX,
        lineType=cv2.LINE_AA,
    )


def _draw_robot_ring_and_label(
    image_bgr: np.ndarray,
    *,
    pose: RobotPose,
    assessment: CollisionAssessment,
    config: SafetyOverlayConfig,
) -> None:
    """Draws a robot's collision-level safety footprint and nearest-distance label."""
    center_px = world_to_rectified_px(
        pose.x,
        pose.y,
        arena_height_m=config.arena_height_m,
        px_per_m=config.px_per_m,
        margin_m=config.margin_m,
    )
    ring_color = COLLISION_LEVEL_COLOR_BGR[assessment.level]
    # Display only: the camera sees the tail at roof height but the scoop near the floor, so each
    # ring is drawn where the camera sees its part of the body, from roof (rear) to floor (front).
    # Safety logic keeps the floor footprint.
    footprint = robot_footprint_circles(pose)
    last_idx = max(
        len(footprint) - 1,
        1,
    )
    for circle_idx, (x_m, y_m, radius_m) in enumerate(footprint):
        seen_height_m = config.footprint_height_m * (1.0 - circle_idx / last_idx)
        seen_x_m, seen_y_m = project_to_height(
            [(x_m, y_m)],
            config.camera_center_world,
            object_height_m=seen_height_m,
            cam_height_m=config.cam_height_m,
        )[0]
        seen_scale = config.cam_height_m / (config.cam_height_m - seen_height_m)
        circle_px = world_to_rectified_px(
            float(seen_x_m),
            float(seen_y_m),
            arena_height_m=config.arena_height_m,
            px_per_m=config.px_per_m,
            margin_m=config.margin_m,
        )
        ring_radius_px = max(
            1,
            int(round(radius_m * seen_scale * config.px_per_m)),
        )
        cv2.circle(
            image_bgr,
            circle_px,
            ring_radius_px,
            ring_color,
            ROBOT_SAFETY_RING_THICKNESS_PX,
            lineType=cv2.LINE_AA,
        )
    label_pos = (
        center_px[0] + LABEL_OFFSET_X_PX,
        center_px[1] + SAFETY_LABEL_OFFSET_Y_PX,
    )
    cv2.putText(
        image_bgr,
        _format_safety_label(assessment),
        label_pos,
        cv2.FONT_HERSHEY_SIMPLEX,
        FONT_SCALE_LABEL,
        ring_color,
        LABEL_OUTLINE_THICKNESS_PX,
        cv2.LINE_AA,
    )


def draw_safety_overlay(
    image_bgr: np.ndarray,
    safety: SafetyResult,
    robot_poses: Sequence[RobotPose],
    *,
    config: SafetyOverlayConfig | None = None,
) -> np.ndarray:
    """Draws safety circles, robot rings, radar spokes, and zone outline on a copy.

    Args:
        image_bgr: Rectified BGR image to annotate without mutating the original.
        safety: Arena-wide obstacle circles and per-robot safety assessments.
        robot_poses: Active robot poses (including held poses) in world meters.
        config: Optional rectified scale and delivery zone geometry configuration.

    Returns:
        New BGR image with safety overlays rendered.
    """
    cfg = config if config is not None else SafetyOverlayConfig()
    annotated = image_bgr.copy()

    _draw_zone_outline(
        annotated,
        config=cfg,
    )
    _draw_obstacle_circles(
        annotated,
        safety.circles,
        config=cfg,
    )

    for pose in robot_poses:
        robot_safety = safety.per_robot.get(pose.name)
        if robot_safety is None:
            continue
        _draw_radar_spokes(
            annotated,
            pose=pose,
            sectors=robot_safety.sectors,
            config=cfg,
        )
        _draw_robot_ring_and_label(
            annotated,
            pose=pose,
            assessment=robot_safety.assessment,
            config=cfg,
        )
        _draw_scoop_pocket(
            annotated,
            pose=pose,
            config=cfg,
        )

    return annotated
