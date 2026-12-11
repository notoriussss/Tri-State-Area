"""Checks delayed observation delivery and marker omission assumptions."""

import math

import pytest
from fleet_core.types import Pose2D
from sim_core.arena_sim import ArenaSimulator
from sim_core.observation_channel import ObservationChannel


def test_should_delay_geometry_but_stamp_local_receipt_time() -> None:
    arena = ArenaSimulator({"phineas": Pose2D(0.2, 0.3, 0)}, [])
    channel = ObservationChannel(latency_s=0.1)
    assert channel.deliver(arena.snapshot(0), now_s=0) is None
    arena.robots["phineas"] = Pose2D(0.4, 0.3, 0)
    world, _ = channel.deliver(arena.snapshot(0.1), now_s=0.1)
    assert world.robots[0].x_m == 0.2
    assert world.received_at_s == 0.1


def test_should_omit_selected_marker_without_omitting_other_robot() -> None:
    arena = ArenaSimulator({"phineas": Pose2D(0.2, 0.3, 0), "ferb": Pose2D(0.6, 0.3, 0)}, [])
    channel = ObservationChannel()
    world, sensors = channel.deliver(arena.snapshot(0), now_s=0, hidden_robot="ferb")
    assert [robot.name for robot in world.robots] == ["phineas"]
    assert "ferb" not in sensors.per_robot


def test_should_apply_reproducible_bounded_pose_noise_without_mutating_truth() -> None:
    arena = ArenaSimulator({"phineas": Pose2D(0.2, 0.3, 0)}, [])
    first = ObservationChannel(position_noise_m=0.01, heading_noise_rad=0.05, seed=123)
    second = ObservationChannel(position_noise_m=0.01, heading_noise_rad=0.05, seed=123)
    frame = arena.snapshot(0)
    observed, _ = first.deliver(frame, now_s=0)
    assert first.deliver(frame, now_s=1) != second.deliver(frame, now_s=0)
    repeated, _ = ObservationChannel(
        position_noise_m=0.01,
        heading_noise_rad=0.05,
        seed=123,
    ).deliver(frame, now_s=0)
    assert observed == repeated
    robot = observed.robots[0]
    assert 0 < math.hypot(robot.x_m - 0.2, robot.y_m - 0.3) <= 0.01
    assert abs(robot.theta_rad) <= 0.05
    assert frame[0].robots[0].x_m == 0.2


def test_should_reject_nonfinite_noise_profile() -> None:
    with pytest.raises(ValueError):
        ObservationChannel(position_noise_m=math.nan)


def test_should_not_add_an_extra_frame_from_floating_point_deadline_roundoff() -> None:
    arena = ArenaSimulator({"phineas": Pose2D(0.2, 0.3, 0)}, [])
    channel = ObservationChannel(latency_s=0.2)
    assert channel.deliver(arena.snapshot(0.1), now_s=0.1) is None

    assert channel.deliver(arena.snapshot(0.3), now_s=0.3) is not None
