"""Unit tests for multi-cube tracking and data association."""

import math

from overhead_core.constants import (
    CUBE_OCCLUDED_MIN_CONFIDENCE,
    CubeColor,
)
from overhead_core.tracker import CubeTracker


def test_should_maintain_stable_id_when_cube_moves_slightly():
    tracker = CubeTracker(
        max_jump_m=0.05,
        grace_s=2.0,
    )
    first_dets = [("blue", 0.50, 0.30, 0.9)]
    second_dets = [("blue", 0.52, 0.31, 0.9)]

    tracks_t0 = tracker.update(
        first_dets,
        now_s=0.0,
    )
    tracks_t1 = tracker.update(
        second_dets,
        now_s=0.1,
    )

    assert len(tracks_t0) == 1
    assert len(tracks_t1) == 1
    assert tracks_t0[0][0] == tracks_t1[0][0]
    assert math.isclose(
        tracks_t1[0][2],
        0.52,
    )


def test_should_survive_occlusion_when_under_grace_period():
    tracker = CubeTracker(
        max_jump_m=0.05,
        grace_s=2.0,
    )
    initial_dets = [("yellow", 0.40, 0.20, 1.0)]

    tracker.update(
        initial_dets,
        now_s=0.0,
    )
    tracks_after_1s = tracker.update(
        [],
        now_s=1.0,
    )

    assert len(tracks_after_1s) == 1
    assert tracks_after_1s[0][0] == 1
    assert math.isclose(
        tracks_after_1s[0][4],
        0.5,
        abs_tol=0.05,
    )


def test_should_drop_track_when_occlusion_exceeds_grace_period():
    tracker = CubeTracker(
        max_jump_m=0.05,
        grace_s=2.0,
    )
    initial_dets = [("red", 0.70, 0.50, 0.8)]

    tracker.update(
        initial_dets,
        now_s=0.0,
    )
    tracks_after_grace = tracker.update(
        [],
        now_s=2.5,
    )

    assert len(tracks_after_grace) == 0


def test_should_increment_ids_when_new_cubes_appear():
    tracker = CubeTracker(
        max_jump_m=0.05,
        grace_s=2.0,
    )
    detections = [
        ("blue", 0.20, 0.20, 0.9),
        ("yellow", 0.80, 0.50, 0.9),
    ]

    tracks = tracker.update(
        detections,
        now_s=0.0,
    )

    assigned_ids = [t[0] for t in tracks]
    assert assigned_ids == [1, 2]


def test_should_keep_id_when_cube_reappears_within_expanded_association_distance():
    tracker = CubeTracker()
    initial_dets = [(CubeColor.BLUE.value, 0.30, 0.30, 0.9)]
    reappearing_dets = [(CubeColor.BLUE.value, 0.45, 0.30, 0.9)]

    tracks_t0 = tracker.update(
        initial_dets,
        now_s=0.0,
    )
    tracks_t1 = tracker.update(
        reappearing_dets,
        now_s=0.8,
    )

    assert len(tracks_t1) == 1
    assert tracks_t1[0][0] == tracks_t0[0][0]
    assert math.isclose(
        tracks_t1[0][2],
        0.45,
    )


def test_should_assign_new_id_when_cube_reappears_beyond_max_assoc_distance():
    tracker = CubeTracker()
    initial_dets = [(CubeColor.BLUE.value, 0.30, 0.30, 0.9)]
    far_dets = [(CubeColor.BLUE.value, 0.70, 0.30, 0.9)]

    tracks_t0 = tracker.update(
        initial_dets,
        now_s=0.0,
    )
    tracks_t1 = tracker.update(
        far_dets,
        now_s=0.8,
    )

    assert len(tracks_t1) == 2
    assert tracks_t1[0][0] == tracks_t0[0][0]
    assert tracks_t1[1][0] == 2
    assert math.isclose(
        tracks_t1[1][2],
        0.70,
    )


def test_should_survive_extended_grace_with_floored_confidence_when_near_occluder():
    tracker = CubeTracker()
    initial_dets = [(CubeColor.YELLOW.value, 0.50, 0.35, 0.9)]
    reappearing_dets = [(CubeColor.YELLOW.value, 0.58, 0.35, 0.95)]
    occluders = [(0.55, 0.35)]

    tracks_t0 = tracker.update(
        initial_dets,
        now_s=0.0,
        occluders=occluders,
    )
    tracks_t6 = tracker.update(
        [],
        now_s=6.0,
        occluders=occluders,
    )
    tracks_reappeared = tracker.update(
        reappearing_dets,
        now_s=6.5,
        occluders=occluders,
    )

    assert len(tracks_t6) == 1
    assert tracks_t6[0][0] == tracks_t0[0][0]
    assert tracks_t6[0][4] >= CUBE_OCCLUDED_MIN_CONFIDENCE
    assert len(tracks_reappeared) == 1
    assert tracks_reappeared[0][0] == tracks_t0[0][0]
    assert math.isclose(
        tracks_reappeared[0][2],
        0.58,
    )


def test_should_drop_track_after_normal_grace_when_far_from_occluder():
    tracker = CubeTracker()
    initial_dets = [(CubeColor.YELLOW.value, 0.50, 0.35, 0.9)]
    occluders = [(0.90, 0.35)]

    tracker.update(
        initial_dets,
        now_s=0.0,
        occluders=occluders,
    )
    tracks_t6 = tracker.update(
        [],
        now_s=6.0,
        occluders=occluders,
    )

    assert len(tracks_t6) == 0


def test_should_debounce_single_frame_noise_without_advancing_ids_when_confirm_frames_3():
    tracker = CubeTracker(min_confirm_frames=3)
    noise = [(CubeColor.BLUE.value, 0.23, 0.23, 0.9)]
    real = [(CubeColor.BLUE.value, 0.70, 0.40, 0.9)]

    t0 = tracker.update(noise, now_s=0.0)
    t1 = tracker.update(real, now_s=0.5)
    t2 = tracker.update(real, now_s=0.6)
    t3 = tracker.update(real, now_s=0.7)

    assert t0 == []
    assert t1 == []
    assert t2 == []
    assert len(t3) == 1
    assert t3[0][0] == 1


def test_should_retain_delivered_cube_in_zone_after_visible_frame_and_temporary_miss():
    tracker = CubeTracker()
    delivered_det = [(CubeColor.BLUE.value, 1.20, 0.33, 0.9)]

    t0 = tracker.update(delivered_det, now_s=0.0)
    t5 = tracker.update([], now_s=5.0)

    assert len(t0) == 1
    assert len(t5) == 1
    assert t5[0][0] == t0[0][0]
    assert t5[0][4] >= CUBE_OCCLUDED_MIN_CONFIDENCE
