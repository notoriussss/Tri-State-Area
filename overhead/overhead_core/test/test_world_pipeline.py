"""Unit tests for the pure stateful WorldPipeline."""

import math

import cv2
import numpy as np
from overhead_core.constants import (
    ARENA_HEIGHT_M,
    ARENA_WIDTH_M,
    CUBE_CARRIED_MIN_CONFIDENCE,
    CUBE_CARRIED_ZONE_X_M,
    CUBE_OCCLUDED_MIN_CONFIDENCE,
    DEFAULT_DETECTION_CONFIDENCE,
    CubeColor,
    ObstacleKind,
    RobotName,
    VirtualSensorEvent,
)
from overhead_core.geometry import (
    compute_homography,
    detect_arena_corners,
)
from overhead_core.world_frame import WorldFrameConfig
from overhead_core.world_pipeline import WorldPipeline
from overhead_core.world_safety import SafetyConfig


def _make_arena_scene(
    *,
    include_phineas: bool = True,
    include_ferb: bool = True,
    include_red_cube: bool = True,
) -> tuple[np.ndarray, np.ndarray]:
    frame = np.full(
        (600, 900, 3),
        230,
        dtype=np.uint8,
    )
    cv2.rectangle(
        frame,
        (40, 30),
        (860, 570),
        (0, 0, 0),
        20,
    )
    if include_phineas:
        phineas_pts = np.array(
            [
                [335, 300],
                [175, 255],
                [175, 345],
            ],
            dtype=np.int32,
        )
        cv2.fillPoly(
            frame,
            [phineas_pts],
            (200, 0, 133),
        )
    if include_ferb:
        ferb_pts = np.array(
            [
                [695, 300],
                [535, 255],
                [535, 345],
            ],
            dtype=np.int32,
        )
        cv2.fillPoly(
            frame,
            [ferb_pts],
            (0, 255, 0),
        )
    if include_red_cube:
        cv2.rectangle(
            frame,
            (375, 290),
            (395, 310),
            (0, 0, 255),
            -1,
        )

    corners = detect_arena_corners(frame)
    homography = compute_homography(
        corners,
        ARENA_WIDTH_M,
        ARENA_HEIGHT_M,
    )
    return frame, homography


def test_should_detect_cubes_and_robots_when_synthetic_arena_frame_processed() -> None:
    frame, homography = _make_arena_scene()
    pipeline = WorldPipeline(WorldFrameConfig())

    detection = pipeline.detect_and_track(
        frame,
        homography=homography,
        now_s=1.0,
    )

    assert detection.is_all_seen is True
    assert set(detection.seen_robots.keys()) == {
        RobotName.PHINEAS.value,
        RobotName.FERB.value,
    }
    assert len(detection.robot_poses) == 2
    assert len(detection.tracked_cubes) == 1


def test_should_hold_robot_then_drop_when_robot_disappears_past_hold_timeout() -> None:
    both_frame, homography = _make_arena_scene()
    phineas_only_frame, _ = _make_arena_scene(include_ferb=False)
    pipeline = WorldPipeline(
        WorldFrameConfig(),
        hold_s=0.5,
    )

    initial = pipeline.detect_and_track(
        both_frame,
        homography=homography,
        now_s=1.0,
    )
    held = pipeline.detect_and_track(
        phineas_only_frame,
        homography=homography,
        now_s=1.25,
    )
    dropped = pipeline.detect_and_track(
        phineas_only_frame,
        homography=homography,
        now_s=1.6,
    )

    assert initial.is_all_seen is True
    assert held.is_all_seen is False
    assert {pose.name for pose in held.robot_poses} == {
        RobotName.PHINEAS.value,
        RobotName.FERB.value,
    }
    assert dropped.is_all_seen is False
    assert [pose.name for pose in dropped.robot_poses] == [RobotName.PHINEAS.value]


def test_should_evaluate_sensors_and_red_obstacles_when_safety_evaluated() -> None:
    frame, homography = _make_arena_scene()
    zone_rect = (0.0, 0.0, 0.5, 0.7)
    pipeline = WorldPipeline(
        WorldFrameConfig(),
        zone_rect=zone_rect,
        near_red_m=0.5,
    )
    detection = pipeline.detect_and_track(
        frame,
        homography=homography,
        now_s=1.0,
    )

    evaluation = pipeline.evaluate_sensors_and_safety(
        detection,
        now_s=1.0,
        safety_config=SafetyConfig(zone_rect=zone_rect),
    )

    assert RobotName.PHINEAS.value in evaluation.vs_result["robots_in_zone"]
    phineas_events = evaluation.vs_result["per_robot"][RobotName.PHINEAS.value][2]
    assert VirtualSensorEvent.ENTERED_ZONE.value in phineas_events
    assert len(evaluation.red_obstacles) == 1
    assert evaluation.red_obstacles[0].kind == ObstacleKind.RED_CUBE


def test_should_preserve_cube_id_when_cube_is_occluded_by_detected_robot() -> None:
    visible_frame, homography = _make_arena_scene()
    hidden_frame, _ = _make_arena_scene(include_red_cube=False)
    pipeline = WorldPipeline(WorldFrameConfig())

    initial = pipeline.detect_and_track(
        visible_frame,
        homography=homography,
        now_s=1.0,
    )
    hidden = pipeline.detect_and_track(
        hidden_frame,
        homography=homography,
        now_s=4.0,
    )
    reappeared = pipeline.detect_and_track(
        visible_frame,
        homography=homography,
        now_s=4.5,
    )

    assert len(initial.tracked_cubes) == 1
    initial_cube_id = initial.tracked_cubes[0][0]
    assert len(hidden.tracked_cubes) == 1
    assert hidden.tracked_cubes[0][0] == initial_cube_id
    assert hidden.tracked_cubes[0][4] >= CUBE_OCCLUDED_MIN_CONFIDENCE
    assert len(reappeared.tracked_cubes) == 1
    assert reappeared.tracked_cubes[0][0] == initial_cube_id
    assert reappeared.tracked_cubes[0][4] == DEFAULT_DETECTION_CONFIDENCE


def _make_ferb_push_scene(
    *,
    ferb_centroid_u: int,
    include_yellow_cube: bool,
) -> tuple[np.ndarray, np.ndarray]:
    frame = np.full(
        (600, 900, 3),
        230,
        dtype=np.uint8,
    )
    cv2.rectangle(
        frame,
        (40, 30),
        (860, 570),
        (0, 0, 0),
        20,
    )
    ferb_pts = np.array(
        [
            [ferb_centroid_u + 106, 300],
            [ferb_centroid_u - 53, 255],
            [ferb_centroid_u - 53, 345],
        ],
        dtype=np.int32,
    )
    cv2.fillPoly(
        frame,
        [ferb_pts],
        (0, 255, 0),
    )
    if include_yellow_cube:
        cube_u = ferb_centroid_u + 146
        cv2.rectangle(
            frame,
            (cube_u - 10, 290),
            (cube_u + 10, 310),
            (0, 230, 230),
            -1,
        )

    corners = detect_arena_corners(frame)
    homography = compute_homography(
        corners,
        ARENA_WIDTH_M,
        ARENA_HEIGHT_M,
    )
    return frame, homography


def test_should_dead_reckon_carried_cube_into_zone_then_leave_it_when_robot_reverses() -> None:
    config = WorldFrameConfig(
        robot_names=(RobotName.FERB.value,),
        robot_position_offsets_m={
            RobotName.FERB.value: (0.0, 0.0),
        },
    )
    pipeline = WorldPipeline(config)
    start_frame, homography = _make_ferb_push_scene(
        ferb_centroid_u=600,
        include_yellow_cube=True,
    )
    zone_frame, _ = _make_ferb_push_scene(
        ferb_centroid_u=735,
        include_yellow_cube=False,
    )
    reverse_frame, _ = _make_ferb_push_scene(
        ferb_centroid_u=600,
        include_yellow_cube=False,
    )

    initial = pipeline.detect_and_track(
        start_frame,
        homography=homography,
        now_s=0.0,
    )
    pushed = pipeline.detect_and_track(
        zone_frame,
        homography=homography,
        now_s=0.5,
    )
    reversed_step = pipeline.detect_and_track(
        reverse_frame,
        homography=homography,
        now_s=1.0,
    )

    assert len(initial.tracked_cubes) == 1
    cube_id = initial.tracked_cubes[0][0]
    assert initial.tracked_cubes[0][1] == CubeColor.YELLOW.value
    assert len(pushed.tracked_cubes) == 1
    assert pushed.tracked_cubes[0][0] == cube_id
    assert pushed.tracked_cubes[0][2] >= CUBE_CARRIED_ZONE_X_M
    assert pushed.tracked_cubes[0][4] >= CUBE_CARRIED_MIN_CONFIDENCE
    assert len(reversed_step.tracked_cubes) == 1
    assert reversed_step.tracked_cubes[0][0] == cube_id
    assert math.isclose(
        reversed_step.tracked_cubes[0][2],
        pushed.tracked_cubes[0][2],
        abs_tol=1e-6,
    )
