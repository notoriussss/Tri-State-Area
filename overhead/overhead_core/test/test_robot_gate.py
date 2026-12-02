"""Unit tests for the per-robot temporal pose gate."""

import math

from overhead_core.constants import (
    ROBOT_GATE_CONFIRM_FRAMES,
    ROBOT_HOLD_S,
    RobotName,
)
from overhead_core.robot_gate import RobotGate
from overhead_core.robot_hold import RobotHoldFilter
from overhead_core.types import RobotPose


def _make_pose(
    name: str,
    x_m: float,
    y_m: float,
    *,
    theta_rad: float = 0.0,
) -> RobotPose:
    return RobotPose(
        name=name,
        x=x_m,
        y=y_m,
        theta=theta_rad,
        confidence=1.0,
    )


def test_should_accept_first_pose_when_no_prior_pose() -> None:
    gate = RobotGate()
    pose = _make_pose(RobotName.FERB.value, 0.40, 0.35)

    accepted = gate.update(
        {RobotName.FERB.value: pose},
        now_s=0.0,
    )

    assert accepted == {RobotName.FERB.value: pose}


def test_should_reject_jump_for_three_frames_then_accept_at_fourth() -> None:
    gate = RobotGate()
    initial_pose = _make_pose(RobotName.FERB.value, 0.30, 0.30)
    jumped_pose = _make_pose(RobotName.FERB.value, 0.80, 0.30)
    confirmed_pose = _make_pose(RobotName.FERB.value, 0.81, 0.30)

    gate.update({RobotName.FERB.value: initial_pose}, now_s=0.0)
    frame_1 = gate.update({RobotName.FERB.value: jumped_pose}, now_s=0.05)
    frame_2 = gate.update({RobotName.FERB.value: jumped_pose}, now_s=0.10)
    frame_3 = gate.update({RobotName.FERB.value: jumped_pose}, now_s=0.15)
    frame_4 = gate.update({RobotName.FERB.value: confirmed_pose}, now_s=0.20)

    assert frame_1 == {}
    assert frame_2 == {}
    assert frame_3 == {}
    assert frame_4 == {RobotName.FERB.value: confirmed_pose}


def test_should_accept_slow_legitimate_move_when_within_speed_envelope() -> None:
    gate = RobotGate()
    start_pose = _make_pose(RobotName.FERB.value, 0.30, 0.30)
    moved_pose = _make_pose(RobotName.FERB.value, 0.40, 0.30)

    gate.update({RobotName.FERB.value: start_pose}, now_s=0.0)
    accepted = gate.update({RobotName.FERB.value: moved_pose}, now_s=0.25)

    assert accepted == {RobotName.FERB.value: moved_pose}


def test_should_gate_each_robot_independently() -> None:
    gate = RobotGate()
    phineas_start = _make_pose(RobotName.PHINEAS.value, 0.20, 0.20)
    ferb_start = _make_pose(RobotName.FERB.value, 0.60, 0.40)
    phineas_jump = _make_pose(RobotName.PHINEAS.value, 0.70, 0.20)
    ferb_step = _make_pose(RobotName.FERB.value, 0.65, 0.40)

    gate.update(
        {
            RobotName.PHINEAS.value: phineas_start,
            RobotName.FERB.value: ferb_start,
        },
        now_s=0.0,
    )
    accepted = gate.update(
        {
            RobotName.PHINEAS.value: phineas_jump,
            RobotName.FERB.value: ferb_step,
        },
        now_s=0.05,
    )

    assert RobotName.PHINEAS.value not in accepted
    assert accepted[RobotName.FERB.value] == ferb_step


def test_should_hold_last_good_pose_while_jump_candidate_is_pending() -> None:
    gate = RobotGate()
    hold = RobotHoldFilter(
        (RobotName.FERB.value,),
        hold_s=ROBOT_HOLD_S,
    )
    good_pose = _make_pose(RobotName.FERB.value, 0.30, 0.30)
    jump_pose = _make_pose(RobotName.FERB.value, 0.85, 0.30)

    gated_t0 = gate.update({RobotName.FERB.value: good_pose}, now_s=0.0)
    held_t0 = hold.update(gated_t0, now_s=0.0)

    gated_t1 = gate.update({RobotName.FERB.value: jump_pose}, now_s=0.05)
    held_t1 = hold.update(gated_t1, now_s=0.05)

    assert len(held_t0.poses) == 1
    assert len(held_t1.poses) == 1
    assert math.isclose(
        held_t1.poses[0].x,
        good_pose.x,
    )
    assert math.isclose(
        held_t1.poses[0].y,
        good_pose.y,
    )


def test_should_reject_heading_flip_for_three_frames_then_accept_at_fourth() -> None:
    gate = RobotGate()
    initial_pose = _make_pose(RobotName.PHINEAS.value, 0.30, 0.30, theta_rad=0.0)
    flipped_pose = _make_pose(RobotName.PHINEAS.value, 0.30, 0.30, theta_rad=math.pi)
    dt_s = 0.05

    gate.update({RobotName.PHINEAS.value: initial_pose}, now_s=0.0)
    rejected = [
        gate.update({RobotName.PHINEAS.value: flipped_pose}, now_s=(idx + 1) * dt_s)
        for idx in range(ROBOT_GATE_CONFIRM_FRAMES - 1)
    ]
    accepted = gate.update(
        {RobotName.PHINEAS.value: flipped_pose},
        now_s=ROBOT_GATE_CONFIRM_FRAMES * dt_s,
    )

    assert rejected == [{} for _ in range(ROBOT_GATE_CONFIRM_FRAMES - 1)]
    assert accepted == {RobotName.PHINEAS.value: flipped_pose}


def test_should_accept_slow_turn_when_within_turn_rate_envelope() -> None:
    gate = RobotGate()
    turn_step_rad = 0.04
    dt_s = 0.05
    step_count = 10

    results = [
        gate.update(
            {
                RobotName.PHINEAS.value: _make_pose(
                    RobotName.PHINEAS.value,
                    0.30,
                    0.30,
                    theta_rad=idx * turn_step_rad,
                ),
            },
            now_s=idx * dt_s,
        )
        for idx in range(step_count)
    ]

    assert all(RobotName.PHINEAS.value in result for result in results)
