"""Unit tests for fleet_v4_core.arena_map."""

import math

import pytest
from fleet_v4_core.arena_map import (
    ArenaMapConfig,
    CircularObstacle,
    classify_cube_for_map,
    compute_approach_pose,
    default_pre_zone_xy,
    distance_point_to_segment,
    is_cube_in_delivery_zone,
    is_point_in_safe_arena,
    is_segment_clear,
    resolve_push_goal_xy,
)
from fleet_v4_core.constants import (
    PEER_GUARD_STOP_RADIUS_M,
    ZONE_MAX_Y_M,
    ZONE_MIN_Y_M,
    CubeColor,
    CubeTag,
    ObstacleKind,
)
from fleet_v4_core.types import CubeObservation, Pose2D


def test_should_return_in_zone_pre_zone_lanes_for_ferb_and_phineas() -> None:
    ferb_lane = default_pre_zone_xy("ferb")
    phineas_lane = default_pre_zone_xy("phineas")

    assert ZONE_MIN_Y_M < ferb_lane[1] < phineas_lane[1] < ZONE_MAX_Y_M
    assert ferb_lane == (0.85, 0.31)
    assert phineas_lane == (0.85, 0.40)


def test_should_enforce_015m_safe_border_margin_and_gate_zone_notch() -> None:
    assert is_point_in_safe_arena((0.50, 0.35)) is True
    assert is_point_in_safe_arena((0.05, 0.35)) is False
    assert is_point_in_safe_arena((0.50, 0.05)) is False
    assert is_point_in_safe_arena((1.18, 0.355), allow_zone_notch=False) is False
    assert is_point_in_safe_arena((1.18, 0.355), allow_zone_notch=True) is True
    assert is_cube_in_delivery_zone((1.20, 0.355)) is True
    assert is_cube_in_delivery_zone((1.10, 0.355)) is False


def test_should_compute_approach_pose_behind_cube_and_reject_unsafe_border_cube() -> None:
    approach_ok = compute_approach_pose((0.45, 0.31), (0.85, 0.31), standoff_m=0.14)
    approach_border = compute_approach_pose((0.16, 0.31), (0.85, 0.31), standoff_m=0.14)

    assert approach_ok is not None
    assert approach_ok.x_m == pytest.approx(0.31)
    assert approach_ok.y_m == pytest.approx(0.31)
    assert math.isclose(approach_ok.theta_rad, 0.0, abs_tol=1e-6)
    assert approach_border is None


def test_should_classify_cubes_accurately_for_live_arena_map() -> None:
    pre_zone = (0.85, 0.31)
    reds = ((0.50, 0.48),)

    reachable = CubeObservation(1, CubeColor.YELLOW, 0.45, 0.31, 0.95)
    delivered = CubeObservation(2, CubeColor.YELLOW, 1.21, 0.35, 0.95)
    red_obs = CubeObservation(3, CubeColor.RED, 0.50, 0.48, 0.95)
    other_col = CubeObservation(4, CubeColor.BLUE, 0.45, 0.40, 0.95)
    claimed = CubeObservation(5, CubeColor.YELLOW, 0.60, 0.31, 0.95)
    guarded = CubeObservation(6, CubeColor.YELLOW, 0.50, 0.42, 0.95)
    border = CubeObservation(7, CubeColor.YELLOW, 0.12, 0.31, 0.95)

    assert classify_cube_for_map(
        reachable,
        target_color=CubeColor.YELLOW,
        pre_zone_xy=pre_zone,
        red_cubes_xy=reds,
    ) == CubeTag.REACHABLE
    assert classify_cube_for_map(
        delivered,
        target_color=CubeColor.YELLOW,
        pre_zone_xy=pre_zone,
        red_cubes_xy=reds,
    ) == CubeTag.DELIVERED
    assert classify_cube_for_map(
        red_obs,
        target_color=CubeColor.YELLOW,
        pre_zone_xy=pre_zone,
        red_cubes_xy=reds,
    ) == CubeTag.RED_OBSTACLE
    assert classify_cube_for_map(
        other_col,
        target_color=CubeColor.YELLOW,
        pre_zone_xy=pre_zone,
        red_cubes_xy=reds,
    ) == CubeTag.OTHER_ROBOT
    assert classify_cube_for_map(
        claimed,
        target_color=CubeColor.YELLOW,
        pre_zone_xy=pre_zone,
        red_cubes_xy=reds,
        peer_target_id=5,
    ) == CubeTag.PEER_CLAIMED
    assert classify_cube_for_map(
        guarded,
        target_color=CubeColor.YELLOW,
        pre_zone_xy=pre_zone,
        red_cubes_xy=reds,
    ) == CubeTag.GUARDED_BY_RED
    assert classify_cube_for_map(
        border,
        target_color=CubeColor.YELLOW,
        pre_zone_xy=pre_zone,
        red_cubes_xy=reds,
    ) == CubeTag.NEAR_BORDER


def test_should_detect_segment_obstacle_collision_and_clear_corridor() -> None:
    obs = (CircularObstacle(0.50, 0.35, 0.12, ObstacleKind.RED_CUBE, 9),)

    assert distance_point_to_segment((0.50, 0.35), (0.20, 0.35), (0.80, 0.35)) == pytest.approx(0.0)
    assert is_segment_clear((0.20, 0.35), (0.80, 0.35), obs) is False
    assert is_segment_clear((0.20, 0.52), (0.80, 0.52), obs, config=ArenaMapConfig()) is True


def test_should_classify_cube_near_pre_zone_x_as_reachable_when_push_targets_slot() -> None:
    cube = CubeObservation(11, CubeColor.BLUE, 0.86, 0.28, 0.95)
    pre_zone = (0.85, 0.40)

    tag = classify_cube_for_map(
        cube,
        target_color=CubeColor.BLUE,
        pre_zone_xy=pre_zone,
        red_cubes_xy=(),
    )
    goal_xy = resolve_push_goal_xy((cube.x_m, cube.y_m), pre_zone_xy=pre_zone)
    approach = compute_approach_pose((cube.x_m, cube.y_m), goal_xy)

    assert tag == CubeTag.REACHABLE
    assert approach is not None
    assert is_point_in_safe_arena((approach.x_m, approach.y_m)) is True


def test_should_fan_approach_angle_around_peer_and_flag_fully_blocked_cube() -> None:
    ferb_pose = Pose2D(0.608, 0.114, 0.0)
    angled_cube = CubeObservation(70, CubeColor.BLUE, 0.560, 0.296, 0.95)
    blocked_cube = CubeObservation(71, CubeColor.BLUE, 0.60, 0.18, 0.95)
    pre_zone = (0.85, 0.40)

    angled_tag = classify_cube_for_map(
        angled_cube,
        target_color=CubeColor.BLUE,
        pre_zone_xy=pre_zone,
        red_cubes_xy=(),
        peer_pose=ferb_pose,
    )
    angled_approach = compute_approach_pose(
        (angled_cube.x_m, angled_cube.y_m),
        pre_zone,
        peer_pose=ferb_pose,
    )
    blocked_tag = classify_cube_for_map(
        blocked_cube,
        target_color=CubeColor.BLUE,
        pre_zone_xy=pre_zone,
        red_cubes_xy=(),
        peer_pose=ferb_pose,
    )

    assert angled_tag == CubeTag.REACHABLE
    assert angled_approach is not None
    assert (
        math.hypot(angled_approach.x_m - ferb_pose.x_m, angled_approach.y_m - ferb_pose.y_m)
        >= PEER_GUARD_STOP_RADIUS_M
    )
    assert blocked_tag == CubeTag.BLOCKED_BY_PEER
