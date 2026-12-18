"""Unit tests for bearing-aware ObstacleGuard and 2-second freeze-breaker retreat."""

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


def test_should_block_forward_but_allow_rotation_and_retreat_at_stop_level() -> None:
    guard = ObstacleGuard()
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
    cfg = ObstacleGuardConfig(stop_timeout_s=2.0, retreat_speed_mps=0.09)
    guard = ObstacleGuard(cfg)
    pose = Pose2D(0.50, 0.35, 0.0)
    cmd = VelocityCmd(0.15, 0.0, 0.0)
    reds = ((0.58, 0.35),)

    first = guard.filter(cmd, now_s=10.0, own_pose=pose, red_cubes_xy=reds)
    after_timeout = guard.filter(cmd, now_s=12.1, own_pose=pose, red_cubes_xy=reds)

    assert first.cmd == ZERO_VELOCITY_CMD and not first.is_retreating
    assert after_timeout.is_retreating
    assert after_timeout.cmd.vx_mps == pytest.approx(-0.09)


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


def test_should_still_stop_for_red_cube_when_radar_reports_only_a_pushable_cube() -> None:
    guard = ObstacleGuard()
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
    guard = ObstacleGuard()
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
    guard = ObstacleGuard()
    pose = Pose2D(0.40, 0.35, 0.0)
    reds = ((0.50, 0.452),)  # beside the left wing tip

    decision = guard.filter(
        VelocityCmd(0.0, 0.0, 0.75),
        now_s=1.0,
        own_pose=pose,
        red_cubes_xy=reds,
    )

    assert decision.level == ObstacleLevel.STOP
    assert decision.cmd == ZERO_VELOCITY_CMD


def test_should_allow_pivot_rotation_away_from_adjacent_red_cube() -> None:
    guard = ObstacleGuard()
    pose = Pose2D(0.40, 0.35, 0.0)
    reds = ((0.50, 0.452),)  # beside the left wing tip
    away_spin = VelocityCmd(0.0, 0.0, -0.75)

    decision = guard.filter(away_spin, now_s=1.0, own_pose=pose, red_cubes_xy=reds)

    assert decision.cmd == away_spin


def test_should_trigger_retreat_if_blocked_rotation_persists_past_stop_timeout() -> None:
    cfg = ObstacleGuardConfig(stop_timeout_s=2.0, retreat_speed_mps=0.09)
    guard = ObstacleGuard(cfg)
    pose = Pose2D(0.50, 0.35, 0.0)
    reds = ((0.60, 0.452),)
    turn_cmd = VelocityCmd(0.0, 0.0, 0.75)

    first = guard.filter(turn_cmd, now_s=10.0, own_pose=pose, red_cubes_xy=reds)
    after_timeout = guard.filter(turn_cmd, now_s=12.1, own_pose=pose, red_cubes_xy=reds)

    assert first.cmd == ZERO_VELOCITY_CMD and not first.is_retreating
    assert after_timeout.is_retreating
    assert after_timeout.cmd.vy_mps < 0.0


def test_should_ignore_radar_red_cube_when_the_cube_is_visible_beside_the_lane() -> None:
    guard = ObstacleGuard()
    cmd = VelocityCmd(0.12, 0.0, 0.0)
    radar = RobotObstacles(
        name="ferb",
        sectors_m=(0.05,) * 8,
        level=ObstacleLevel.STOP,
        nearest_kind=ObstacleKind.RED_CUBE.value,
        nearest_dist_m=0.05,
        nearest_bearing_rad=0.6,
    )
    own = Pose2D(0.40, 0.35, 0.0)

    seen = guard.filter(cmd, now_s=1.0, own_pose=own, radar=radar, red_cubes_xy=((0.50, 0.46),))
    unseen = guard.filter(cmd, now_s=1.1, own_pose=own, radar=radar)

    assert seen.cmd == cmd
    assert unseen.cmd == ZERO_VELOCITY_CMD


def test_should_keep_sliding_along_red_cube_when_only_one_axis_is_blocked() -> None:
    guard = ObstacleGuard()

    decision = guard.filter(
        VelocityCmd(0.08, 0.08, 0.0),
        now_s=1.0,
        own_pose=Pose2D(0.40, 0.35, 0.0),
        red_cubes_xy=((0.36, 0.452),),
    )

    assert decision.cmd == VelocityCmd(0.08, 0.0, 0.0)


def test_should_ignore_wall_and_zone_radar_during_granted_delivery() -> None:
    guard = ObstacleGuard()
    cmd = VelocityCmd(0.09, 0.0, 0.0)
    wall_radar = RobotObstacles(
        name="phineas",
        sectors_m=(0.04,) * 8,
        level=ObstacleLevel.STOP,
        nearest_kind=ObstacleKind.WALL.value,
        nearest_dist_m=0.04,
        nearest_bearing_rad=0.0,
    )

    blocked = guard.filter(cmd, now_s=1.0, own_pose=Pose2D(1.06, 0.355, 0.0), radar=wall_radar)
    allowed = guard.filter(
        cmd,
        now_s=1.1,
        own_pose=Pose2D(1.06, 0.355, 0.0),
        radar=wall_radar,
        ignore_zone=True,
    )

    assert blocked.cmd == ZERO_VELOCITY_CMD
    assert allowed.cmd == cmd
