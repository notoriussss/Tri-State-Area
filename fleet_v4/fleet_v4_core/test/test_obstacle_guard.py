"""Unit tests for bearing-aware ObstacleGuard and 2-second freeze-breaker retreat."""

import math

import pytest
from fleet_v4_core.constants import ObstacleKind, ObstacleLevel
from fleet_v4_core.obstacle_guard import ObstacleGuard, ObstacleGuardConfig
from fleet_v4_core.types import (
    ZERO_VELOCITY_CMD,
    Pose2D,
    RobotObstacles,
    VelocityCmd,
)


def test_should_pass_command_unchanged_when_no_hazard_is_nearby() -> None:
    guard = ObstacleGuard()
    cmd = VelocityCmd(0.15, 0.0, 0.0)

    decision = guard.filter(
        cmd,
        now_s=1.0,
        own_pose=Pose2D(0.50, 0.35, 0.0),
        red_cubes_xy=((0.90, 0.60),),
    )

    assert decision.level == ObstacleLevel.CLEAR
    assert decision.cmd == cmd


def test_should_scale_forward_velocity_when_red_cube_is_inside_slow_radius() -> None:
    guard = ObstacleGuard(
        ObstacleGuardConfig(slow_radius_m=0.17, stop_radius_m=0.12, slow_scale=0.5)
    )

    decision = guard.filter(
        VelocityCmd(0.16, 0.0, 0.0),
        now_s=1.0,
        own_pose=Pose2D(0.40, 0.35, 0.0),
        red_cubes_xy=((0.55, 0.35),),
    )

    assert decision.level == ObstacleLevel.SLOW
    assert decision.cmd.vx_mps == pytest.approx(0.08)


def test_should_block_forward_but_allow_rotation_and_retreat_at_stop_level() -> None:
    guard = ObstacleGuard(ObstacleGuardConfig(stop_radius_m=0.12))
    pose = Pose2D(0.40, 0.35, 0.0)
    reds = ((0.48, 0.35),)
    spin_cmd = VelocityCmd(0.0, 0.0, 0.75)
    retreat_cmd = VelocityCmd(-0.10, 0.08, 0.0)

    blocked = guard.filter(VelocityCmd(0.15, 0.0, 0.0), now_s=1.0, own_pose=pose, red_cubes_xy=reds)
    rotated = guard.filter(spin_cmd, now_s=1.1, own_pose=pose, red_cubes_xy=reds)
    retreated = guard.filter(retreat_cmd, now_s=1.2, own_pose=pose, red_cubes_xy=reds)

    assert blocked.cmd == ZERO_VELOCITY_CMD
    assert rotated.cmd == spin_cmd
    assert retreated.cmd == retreat_cmd


def test_should_trigger_slow_retreat_when_blocked_at_stop_beyond_timeout() -> None:
    cfg = ObstacleGuardConfig(stop_radius_m=0.12, stop_timeout_s=2.0, retreat_speed_mps=0.09)
    guard = ObstacleGuard(cfg)
    pose = Pose2D(0.50, 0.35, 0.0)
    cmd = VelocityCmd(0.15, 0.0, 0.0)
    reds = ((0.58, 0.35),)

    first = guard.filter(cmd, now_s=10.0, own_pose=pose, red_cubes_xy=reds)
    after_timeout = guard.filter(cmd, now_s=12.1, own_pose=pose, red_cubes_xy=reds)

    assert first.cmd == ZERO_VELOCITY_CMD and not first.is_retreating
    assert after_timeout.is_retreating
    assert after_timeout.cmd.vx_mps == pytest.approx(-0.09)


def test_should_fallback_to_rotation_when_retreat_is_blocked_by_arena_corner() -> None:
    cfg = ObstacleGuardConfig(
        stop_radius_m=0.12,
        stop_timeout_s=2.0,
        retreat_speed_mps=0.10,
        fallback_turn_radps=0.70,
        border_margin_m=0.11,
    )
    guard = ObstacleGuard(cfg)
    pose = Pose2D(0.12, 0.12, math.pi / 4.0)
    cmd = VelocityCmd(0.14, 0.0, 0.0)
    reds = ((0.18, 0.18),)

    guard.filter(cmd, now_s=0.0, own_pose=pose, red_cubes_xy=reds)
    decision = guard.filter(cmd, now_s=2.2, own_pose=pose, red_cubes_xy=reds)

    assert decision.is_retreating
    assert decision.cmd.vx_mps == 0.0 and decision.cmd.vy_mps == 0.0
    assert abs(decision.cmd.wz_radps) == pytest.approx(0.70)


def test_should_use_overhead_radar_hazard_when_more_severe_than_red_cubes() -> None:
    guard = ObstacleGuard()
    radar = RobotObstacles(
        name="ferb",
        sectors_m=(0.09,) * 8,
        level=ObstacleLevel.STOP,
        nearest_kind=ObstacleKind.ROBOT.value,
        nearest_dist_m=0.09,
        nearest_bearing_rad=0.0,
    )

    decision = guard.filter(VelocityCmd(0.15, 0.0, 0.0), now_s=5.0, radar=radar)

    assert decision.level == ObstacleLevel.STOP
    assert decision.nearest_kind == ObstacleKind.ROBOT.value
    assert decision.cmd == ZERO_VELOCITY_CMD


def test_should_keep_pushing_when_radar_stop_comes_from_a_pushable_cube() -> None:
    guard = ObstacleGuard()
    push_cmd = VelocityCmd(0.12, 0.0, 0.05)
    radar = RobotObstacles(
        name="ferb",
        sectors_m=(0.05,) * 8,
        level=ObstacleLevel.STOP,
        nearest_kind=ObstacleKind.CUBE.value,
        nearest_dist_m=0.05,
        nearest_bearing_rad=0.0,
    )

    decision = guard.filter(
        push_cmd,
        now_s=5.0,
        own_pose=Pose2D(0.50, 0.30, 0.0),
        radar=radar,
    )

    assert decision.level == ObstacleLevel.CLEAR
    assert decision.cmd == push_cmd


def test_should_stop_forward_push_into_close_peer_robot() -> None:
    guard = ObstacleGuard()

    decision = guard.filter(
        VelocityCmd(0.12, 0.0, 0.0),
        now_s=1.0,
        own_pose=Pose2D(0.60, 0.30, 0.0),
        peer_pose=Pose2D(0.80, 0.30, 0.0),
    )

    assert decision.level == ObstacleLevel.STOP
    assert decision.nearest_kind == ObstacleKind.ROBOT.value
    assert decision.cmd == ZERO_VELOCITY_CMD


def test_should_allow_motion_away_from_or_beside_close_peer_robot() -> None:
    guard = ObstacleGuard()
    own = Pose2D(0.60, 0.30, 0.0)
    peer_ahead = Pose2D(0.80, 0.30, 0.0)
    peer_abeam = Pose2D(0.60, 0.48, 0.0)
    reverse_cmd = VelocityCmd(-0.10, 0.0, 0.0)
    forward_cmd = VelocityCmd(0.12, 0.0, 0.0)

    away = guard.filter(reverse_cmd, now_s=1.0, own_pose=own, peer_pose=peer_ahead)
    beside = guard.filter(forward_cmd, now_s=1.1, own_pose=own, peer_pose=peer_abeam)

    assert away.cmd == reverse_cmd
    assert beside.cmd == forward_cmd


def test_should_still_stop_for_red_cube_when_radar_reports_only_a_pushable_cube() -> None:
    guard = ObstacleGuard(ObstacleGuardConfig(stop_radius_m=0.12))
    radar = RobotObstacles(
        name="ferb",
        sectors_m=(0.05,) * 8,
        level=ObstacleLevel.STOP,
        nearest_kind=ObstacleKind.CUBE.value,
        nearest_dist_m=0.05,
        nearest_bearing_rad=0.0,
    )

    decision = guard.filter(
        VelocityCmd(0.12, 0.0, 0.0),
        now_s=5.0,
        own_pose=Pose2D(0.40, 0.35, 0.0),
        radar=radar,
        red_cubes_xy=((0.48, 0.35),),
    )

    assert decision.level == ObstacleLevel.STOP
    assert decision.nearest_kind == ObstacleKind.RED_CUBE.value
    assert decision.cmd == ZERO_VELOCITY_CMD


def test_should_ignore_zone_radar_obstacle_during_granted_deliver() -> None:
    guard = ObstacleGuard(ObstacleGuardConfig(stop_radius_m=0.12))
    radar = RobotObstacles(
        name="phineas",
        sectors_m=(0.05,) * 8,
        level=ObstacleLevel.STOP,
        nearest_kind=ObstacleKind.ZONE.value,
        nearest_dist_m=0.05,
        nearest_bearing_rad=0.0,
    )

    decision = guard.filter(
        VelocityCmd(0.12, 0.0, 0.0),
        now_s=5.0,
        own_pose=Pose2D(1.05, 0.355, 0.0),
        radar=radar,
        ignore_zone=True,
    )

    assert decision.level == ObstacleLevel.CLEAR
    assert decision.cmd == VelocityCmd(0.12, 0.0, 0.0)


def test_should_block_pivot_rotation_that_sweeps_scoop_into_adjacent_red_cube() -> None:
    guard = ObstacleGuard(ObstacleGuardConfig(stop_radius_m=0.12))
    pose = Pose2D(0.40, 0.35, 0.0)
    reds = ((0.47, 0.42),)  # front-left (+45 deg, ~0.10 m)

    decision = guard.filter(
        VelocityCmd(0.0, 0.0, 0.75),
        now_s=1.0,
        own_pose=pose,
        red_cubes_xy=reds,
    )

    assert decision.level == ObstacleLevel.STOP
    assert decision.cmd == ZERO_VELOCITY_CMD


def test_should_allow_pivot_rotation_away_from_adjacent_red_cube() -> None:
    guard = ObstacleGuard(ObstacleGuardConfig(stop_radius_m=0.12))
    pose = Pose2D(0.40, 0.35, 0.0)
    reds = ((0.47, 0.42),)  # front-left
    away_spin = VelocityCmd(0.0, 0.0, -0.75)

    decision = guard.filter(away_spin, now_s=1.0, own_pose=pose, red_cubes_xy=reds)

    assert decision.cmd == away_spin


def test_should_block_lateral_strafe_toward_close_peer_robot() -> None:
    guard = ObstacleGuard()
    own = Pose2D(0.60, 0.30, 0.0)
    peer_left = Pose2D(0.60, 0.50, 0.0)

    decision = guard.filter(
        VelocityCmd(0.0, 0.08, 0.0),
        now_s=1.0,
        own_pose=own,
        peer_pose=peer_left,
    )

    assert decision.level == ObstacleLevel.STOP
    assert decision.cmd == ZERO_VELOCITY_CMD


def test_should_trigger_retreat_if_blocked_rotation_persists_past_stop_timeout() -> None:
    cfg = ObstacleGuardConfig(stop_radius_m=0.12, stop_timeout_s=2.0, retreat_speed_mps=0.09)
    guard = ObstacleGuard(cfg)
    pose = Pose2D(0.50, 0.35, 0.0)
    reds = ((0.57, 0.42),)
    turn_cmd = VelocityCmd(0.0, 0.0, 0.75)

    first = guard.filter(turn_cmd, now_s=10.0, own_pose=pose, red_cubes_xy=reds)
    after_timeout = guard.filter(turn_cmd, now_s=12.1, own_pose=pose, red_cubes_xy=reds)

    assert first.cmd == ZERO_VELOCITY_CMD and not first.is_retreating
    assert after_timeout.is_retreating
    assert after_timeout.cmd.vx_mps < 0.0
