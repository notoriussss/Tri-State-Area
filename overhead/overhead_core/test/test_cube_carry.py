"""Unit tests for carried-cube geometry helpers and CubeTracker dead reckoning."""

import math

from overhead_core.constants import (
    CUBE_CARRIED_GRACE_S,
    CUBE_CARRIED_MIN_CONFIDENCE,
    CUBE_OCCLUDED_GRACE_S,
    DEFAULT_GRACE_S,
    CubeColor,
    RobotName,
)
from overhead_core.cube_carry import (
    is_robot_reversing,
    robot_to_world,
)
from overhead_core.geometry import world_to_robot
from overhead_core.tracker import CubeTracker
from overhead_core.types import RobotPose


def test_should_invert_world_to_robot_when_robot_to_world_called() -> None:
    robot_pose = (0.90, 0.30, 0.7)
    world_pt = (1.02, 0.41)

    ahead_m, lateral_m, _, _ = world_to_robot(
        robot_pose,
        world_pt,
    )
    reconstructed_x, reconstructed_y = robot_to_world(
        robot_pose,
        (ahead_m, lateral_m),
    )

    assert math.isclose(
        reconstructed_x,
        world_pt[0],
        abs_tol=1e-9,
    )
    assert math.isclose(
        reconstructed_y,
        world_pt[1],
        abs_tol=1e-9,
    )


def test_should_detect_reversing_when_backward_step_exceeds_threshold() -> None:
    prev_pose = RobotPose(
        name=RobotName.FERB.value,
        x=1.00,
        y=0.30,
        theta=0.0,
        confidence=1.0,
    )
    forward_pose = RobotPose(
        name=RobotName.FERB.value,
        x=1.02,
        y=0.30,
        theta=0.0,
        confidence=1.0,
    )
    reverse_pose = RobotPose(
        name=RobotName.FERB.value,
        x=0.98,
        y=0.30,
        theta=0.0,
        confidence=1.0,
    )

    assert is_robot_reversing(None, forward_pose) is False
    assert is_robot_reversing(prev_pose, forward_pose) is False
    assert is_robot_reversing(prev_pose, reverse_pose) is True


def test_should_follow_robot_with_same_id_and_high_confidence_when_pushed_cube_hidden() -> None:
    tracker = CubeTracker()
    ferb_t0 = RobotPose(
        name=RobotName.FERB.value,
        x=0.90,
        y=0.30,
        theta=0.0,
        confidence=1.0,
    )
    ferb_t1 = RobotPose(
        name=RobotName.FERB.value,
        x=1.00,
        y=0.30,
        theta=0.0,
        confidence=1.0,
    )
    ferb_t2 = RobotPose(
        name=RobotName.FERB.value,
        x=1.10,
        y=0.30,
        theta=0.0,
        confidence=1.0,
    )

    tracks_t0 = tracker.update(
        [(CubeColor.YELLOW.value, 1.04, 0.30, 0.9)],
        now_s=0.0,
        robots=[ferb_t0],
    )
    tracks_t1 = tracker.update(
        [],
        now_s=0.5,
        robots=[ferb_t1],
    )
    tracks_t2 = tracker.update(
        [],
        now_s=1.0,
        robots=[ferb_t2],
    )

    assert len(tracks_t0) == 1
    assert len(tracks_t1) == 1
    assert len(tracks_t2) == 1
    assert tracks_t1[0][0] == tracks_t0[0][0]
    assert tracks_t2[0][0] == tracks_t0[0][0]
    assert tracks_t1[0][4] >= CUBE_CARRIED_MIN_CONFIDENCE
    assert tracks_t2[0][4] >= CUBE_CARRIED_MIN_CONFIDENCE
    assert math.isclose(
        tracks_t2[0][2],
        1.24,
        abs_tol=1e-6,
    )
    assert math.isclose(
        tracks_t2[0][3],
        0.30,
        abs_tol=1e-6,
    )


def test_should_freeze_cube_and_keep_zone_grace_when_robot_reverses() -> None:
    tracker = CubeTracker()
    ferb_start = RobotPose(
        name=RobotName.FERB.value,
        x=0.90,
        y=0.30,
        theta=0.0,
        confidence=1.0,
    )
    ferb_in_zone = RobotPose(
        name=RobotName.FERB.value,
        x=1.10,
        y=0.30,
        theta=0.0,
        confidence=1.0,
    )

    tracks_t0 = tracker.update(
        [(CubeColor.YELLOW.value, 1.04, 0.30, 0.9)],
        now_s=0.0,
        robots=[ferb_start],
    )
    tracker.update(
        [],
        now_s=1.0,
        robots=[ferb_in_zone],
    )
    tracks_reversed = tracker.update(
        [],
        now_s=1.5,
        robots=[ferb_start],
    )
    tracks_past_occluded = tracker.update(
        [],
        now_s=CUBE_OCCLUDED_GRACE_S + 2.0,
        robots=[ferb_start],
    )
    tracks_expired = tracker.update(
        [],
        now_s=CUBE_CARRIED_GRACE_S + 1.0,
        robots=[ferb_start],
    )

    assert len(tracks_reversed) == 1
    assert math.isclose(
        tracks_reversed[0][2],
        1.24,
        abs_tol=1e-6,
    )
    assert math.isclose(
        tracks_reversed[0][3],
        0.30,
        abs_tol=1e-6,
    )
    assert len(tracks_past_occluded) == 1
    assert tracks_past_occluded[0][0] == tracks_t0[0][0]
    assert math.isclose(
        tracks_past_occluded[0][2],
        1.24,
        abs_tol=1e-6,
    )
    assert len(tracks_expired) == 0


def test_should_not_follow_side_cube_when_outside_scoop_envelope() -> None:
    tracker = CubeTracker()
    ferb_t0 = RobotPose(
        name=RobotName.FERB.value,
        x=0.90,
        y=0.30,
        theta=0.0,
        confidence=1.0,
    )
    ferb_t1 = RobotPose(
        name=RobotName.FERB.value,
        x=1.10,
        y=0.30,
        theta=0.0,
        confidence=1.0,
    )

    tracker.update(
        [(CubeColor.YELLOW.value, 0.90, 0.70, 0.9)],
        now_s=0.0,
        occluders=[(ferb_t0.x, ferb_t0.y)],
        robots=[ferb_t0],
    )
    tracks_t1 = tracker.update(
        [],
        now_s=0.5,
        occluders=[(ferb_t1.x, ferb_t1.y)],
        robots=[ferb_t1],
    )
    tracks_expired = tracker.update(
        [],
        now_s=DEFAULT_GRACE_S + 0.5,
        occluders=[(ferb_t1.x, ferb_t1.y)],
        robots=[ferb_t1],
    )

    assert len(tracks_t1) == 1
    assert math.isclose(
        tracks_t1[0][2],
        0.90,
        abs_tol=1e-6,
    )
    assert math.isclose(
        tracks_t1[0][3],
        0.70,
        abs_tol=1e-6,
    )
    assert len(tracks_expired) == 0


def test_should_resume_normal_tracking_when_carried_cube_reappears() -> None:
    tracker = CubeTracker()
    ferb_t0 = RobotPose(
        name=RobotName.FERB.value,
        x=0.90,
        y=0.30,
        theta=0.0,
        confidence=1.0,
    )
    ferb_t1 = RobotPose(
        name=RobotName.FERB.value,
        x=1.10,
        y=0.30,
        theta=0.0,
        confidence=1.0,
    )

    tracks_t0 = tracker.update(
        [(CubeColor.YELLOW.value, 1.04, 0.30, 0.9)],
        now_s=0.0,
        robots=[ferb_t0],
    )
    tracker.update(
        [],
        now_s=1.0,
        robots=[ferb_t1],
    )
    tracks_reappeared = tracker.update(
        [(CubeColor.YELLOW.value, 1.23, 0.32, 0.95)],
        now_s=1.5,
        robots=[ferb_t1],
    )

    assert len(tracks_reappeared) == 1
    assert tracks_reappeared[0][0] == tracks_t0[0][0]
    assert math.isclose(
        tracks_reappeared[0][2],
        1.23,
        abs_tol=1e-6,
    )
    assert math.isclose(
        tracks_reappeared[0][3],
        0.32,
        abs_tol=1e-6,
    )
    assert math.isclose(
        tracks_reappeared[0][4],
        0.95,
        abs_tol=1e-6,
    )


def test_should_rotate_carried_cube_offset_when_robot_turns_in_place() -> None:
    tracker = CubeTracker()
    ferb_t0 = RobotPose(
        name=RobotName.FERB.value,
        x=0.90,
        y=0.30,
        theta=0.0,
        confidence=1.0,
    )
    ferb_turned = RobotPose(
        name=RobotName.FERB.value,
        x=0.90,
        y=0.30,
        theta=math.pi / 2.0,
        confidence=1.0,
    )

    tracks_t0 = tracker.update(
        [(CubeColor.YELLOW.value, 1.04, 0.30, 0.9)],
        now_s=0.0,
        robots=[ferb_t0],
    )
    tracks_turned = tracker.update(
        [],
        now_s=0.5,
        robots=[ferb_turned],
    )

    assert len(tracks_turned) == 1
    assert tracks_turned[0][0] == tracks_t0[0][0]
    assert tracks_turned[0][4] >= CUBE_CARRIED_MIN_CONFIDENCE
    assert math.isclose(
        tracks_turned[0][2],
        0.90,
        abs_tol=1e-6,
    )
    assert math.isclose(
        tracks_turned[0][3],
        0.44,
        abs_tol=1e-6,
    )


def test_should_ignore_other_robot_when_remembered_carrier_is_absent() -> None:
    tracker = CubeTracker()
    ferb_t0 = RobotPose(
        name=RobotName.FERB.value,
        x=0.90,
        y=0.30,
        theta=0.0,
        confidence=1.0,
    )
    phineas_t0 = RobotPose(
        name=RobotName.PHINEAS.value,
        x=0.20,
        y=0.50,
        theta=0.0,
        confidence=1.0,
    )
    phineas_t1 = RobotPose(
        name=RobotName.PHINEAS.value,
        x=0.50,
        y=0.50,
        theta=0.0,
        confidence=1.0,
    )
    phineas_t2 = RobotPose(
        name=RobotName.PHINEAS.value,
        x=0.70,
        y=0.50,
        theta=0.0,
        confidence=1.0,
    )

    tracker.update(
        [(CubeColor.YELLOW.value, 1.04, 0.30, 0.9)],
        now_s=0.0,
        robots=[ferb_t0, phineas_t0],
    )
    tracks_t1 = tracker.update(
        [],
        now_s=0.5,
        robots=[ferb_t0, phineas_t1],
    )
    tracks_t2 = tracker.update(
        [],
        now_s=1.0,
        robots=[phineas_t2],
    )

    assert len(tracks_t1) == 1
    assert math.isclose(
        tracks_t1[0][2],
        1.04,
        abs_tol=1e-6,
    )
    assert math.isclose(
        tracks_t1[0][3],
        0.30,
        abs_tol=1e-6,
    )
    assert len(tracks_t2) == 1
    assert math.isclose(
        tracks_t2[0][2],
        1.04,
        abs_tol=1e-6,
    )
    assert math.isclose(
        tracks_t2[0][3],
        0.30,
        abs_tol=1e-6,
    )
