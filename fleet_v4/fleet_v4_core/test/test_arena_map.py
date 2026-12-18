"""Unit tests for fleet_v4_core.arena_map."""

import math

import pytest
from fleet_v4_core.arena_map import (
    ArenaMapConfig,
    CircularObstacle,
    choose_push_plan,
    clamp_to_safe_arena,
    classify_cube_for_map,
    compute_approach_pose,
    default_pre_zone_xy,
    distance_point_to_segment,
    is_cube_in_delivery_zone,
    is_point_in_doorway_corridor,
    is_point_in_safe_arena,
    is_robot_pose_visible,
    is_segment_clear,
    resolve_push_goal_xy,
    select_omni_approach_candidates,
    select_omni_approach_pose,
)
from fleet_v4_core.constants import (
    DIRECT_PUSH_MAX_ANGLE_RAD,
    FOOTPRINT_BORDER_STOP_M,
    PEER_GUARD_STOP_RADIUS_M,
    ZONE_MAX_Y_M,
    ZONE_MIN_Y_M,
    CubeColor,
    CubeTag,
    ObstacleKind,
    PushStrategy,
)
from fleet_v4_core.footprint_guard import min_border_gap_m
from fleet_v4_core.types import CubeObservation, Pose2D
from fleet_v4_core.zone_rotation_guard import is_scoop_in_protected_zone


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
    approach_border = compute_approach_pose((0.09, 0.31), (0.85, 0.31), standoff_m=0.14)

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
    guarded = CubeObservation(6, CubeColor.YELLOW, 0.50, 0.45, 0.95)
    border = CubeObservation(7, CubeColor.YELLOW, 0.02, 0.31, 0.95)

    assert (
        classify_cube_for_map(
            reachable,
            target_color=CubeColor.YELLOW,
            pre_zone_xy=pre_zone,
            red_cubes_xy=reds,
        )
        == CubeTag.REACHABLE
    )
    assert (
        classify_cube_for_map(
            delivered,
            target_color=CubeColor.YELLOW,
            pre_zone_xy=pre_zone,
            red_cubes_xy=reds,
        )
        == CubeTag.DELIVERED
    )
    assert (
        classify_cube_for_map(
            red_obs,
            target_color=CubeColor.YELLOW,
            pre_zone_xy=pre_zone,
            red_cubes_xy=reds,
        )
        == CubeTag.RED_OBSTACLE
    )
    assert (
        classify_cube_for_map(
            other_col,
            target_color=CubeColor.YELLOW,
            pre_zone_xy=pre_zone,
            red_cubes_xy=reds,
        )
        == CubeTag.OTHER_ROBOT
    )
    assert (
        classify_cube_for_map(
            claimed,
            target_color=CubeColor.YELLOW,
            pre_zone_xy=pre_zone,
            red_cubes_xy=reds,
            peer_target_id=5,
        )
        == CubeTag.PEER_CLAIMED
    )
    assert (
        classify_cube_for_map(
            guarded,
            target_color=CubeColor.YELLOW,
            pre_zone_xy=pre_zone,
            red_cubes_xy=reds,
        )
        == CubeTag.GUARDED_BY_RED
    )
    assert (
        classify_cube_for_map(
            border,
            target_color=CubeColor.YELLOW,
            pre_zone_xy=pre_zone,
            red_cubes_xy=reds,
        )
        == CubeTag.NEAR_BORDER
    )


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


def test_should_choose_strafe_to_lane_when_cube_is_steeply_angled_near_border() -> None:
    cube_xy = (0.72, 0.54)
    goal_xy = (0.85, 0.31)

    plan = choose_push_plan(cube_xy, goal_xy)

    assert plan is not None
    assert plan.strategy == PushStrategy.STRAFE_TO_LANE
    assert plan.approach_pose.theta_rad == pytest.approx(0.0)
    assert plan.lane_y_m == pytest.approx(0.31)


def test_should_choose_direct_push_when_cube_is_aligned_with_lane() -> None:
    cube_xy = (0.50, 0.32)
    goal_xy = (0.85, 0.31)

    plan = choose_push_plan(cube_xy, goal_xy)

    assert plan is not None
    assert plan.strategy == PushStrategy.DIRECT_PUSH


def test_should_find_360_approach_for_cube_against_left_wall_entering_from_right() -> None:
    cube_xy = (0.06, 0.31)
    goal_xy = (0.85, 0.31)

    plan = select_omni_approach_pose(cube_xy, goal_xy, own_pose=Pose2D(0.40, 0.31, math.pi))

    assert plan is not None
    assert min_border_gap_m(plan.approach_pose) >= FOOTPRINT_BORDER_STOP_M
    assert plan.approach_pose.x_m > cube_xy[0]
    assert abs(plan.approach_pose.theta_rad) > math.pi / 2.0


def test_should_find_360_approach_for_cube_in_top_left_corner_without_crossing_border() -> None:
    cube_xy = (0.10, 0.58)
    goal_xy = (0.85, 0.40)

    plan = select_omni_approach_pose(cube_xy, goal_xy, own_pose=Pose2D(0.40, 0.40, math.pi))

    assert plan is not None
    assert min_border_gap_m(plan.approach_pose) >= FOOTPRINT_BORDER_STOP_M
    assert is_robot_pose_visible(plan.approach_pose) is True


def test_should_prefer_closer_side_approach_when_rear_is_blocked_by_red_cube() -> None:
    cube_xy = (0.50, 0.35)
    goal_xy = (0.85, 0.31)
    reds = ((0.36, 0.35),)

    plan = select_omni_approach_pose(
        cube_xy,
        goal_xy,
        own_pose=Pose2D(0.50, 0.15, math.pi / 2.0),
        red_cubes_xy=reds,
    )

    assert plan is not None
    assert math.hypot(plan.approach_pose.x_m - 0.36, plan.approach_pose.y_m - 0.35) >= 0.06


def test_should_reject_approach_candidates_that_place_scoop_inside_delivery_zone() -> None:
    cube_xy = (1.12, 0.355)
    goal_xy = (1.205, 0.355)

    plan = select_omni_approach_pose(cube_xy, goal_xy, own_pose=Pose2D(0.95, 0.355, 0.0))

    assert plan is None or is_scoop_in_protected_zone(plan.approach_pose) is False


def test_should_keep_previous_approach_angle_when_alternative_is_marginally_cheaper() -> None:
    cube_xy = (0.50, 0.35)
    goal_xy = (0.85, 0.31)
    # Robot is slightly shifted so +30 deg is ~3 cm closer in travel, but 0 rad was preferred.
    own_pose = Pose2D(0.38, 0.25, 0.0)

    without_hyst = select_omni_approach_candidates(cube_xy, goal_xy, own_pose=own_pose)
    with_hyst = select_omni_approach_candidates(
        cube_xy,
        goal_xy,
        own_pose=own_pose,
        preferred_theta_rad=0.0,
    )

    assert len(without_hyst) >= 2
    assert len(with_hyst) >= 2
    assert abs(with_hyst[0].approach_pose.theta_rad) <= DIRECT_PUSH_MAX_ANGLE_RAD


def test_should_reject_approach_pose_when_robot_rear_exits_camera_bounds() -> None:
    approach = compute_approach_pose((0.24, 0.35), (0.85, 0.35), standoff_m=0.14)

    assert is_robot_pose_visible(Pose2D(0.10, 0.35, 0.0)) is False
    assert approach is None or is_robot_pose_visible(approach) is True


def test_should_accept_side_approach_pose_when_robot_rear_stays_inside_arena() -> None:
    side_pose = Pose2D(0.24, 0.21, math.pi / 2.0)

    assert is_robot_pose_visible(side_pose) is True


def test_should_choose_capture_and_pivot_for_cube_near_left_border() -> None:
    cube_xy = (0.24, 0.35)
    goal_xy = (0.85, 0.31)

    plan = choose_push_plan(cube_xy, goal_xy)

    assert plan is not None
    assert plan.strategy == PushStrategy.CAPTURE_AND_PIVOT
    assert is_robot_pose_visible(plan.approach_pose) is True
    assert abs(plan.approach_pose.theta_rad) > DIRECT_PUSH_MAX_ANGLE_RAD


def test_should_keep_direct_push_when_cube_is_in_interior() -> None:
    plan = choose_push_plan((0.55, 0.31), (0.85, 0.31))

    assert plan is not None
    assert plan.strategy == PushStrategy.DIRECT_PUSH


def test_should_find_360_approach_for_cube_against_left_wall_entering_from_right() -> None:
    cube_xy = (0.06, 0.31)
    goal_xy = (0.85, 0.31)

    plan = select_omni_approach_pose(cube_xy, goal_xy, own_pose=Pose2D(0.40, 0.31, math.pi))

    assert plan is not None
    assert min_border_gap_m(plan.approach_pose) >= FOOTPRINT_BORDER_STOP_M
    assert plan.approach_pose.x_m > cube_xy[0]
    assert abs(plan.approach_pose.theta_rad) > math.pi / 2.0


def test_should_find_360_approach_for_cube_in_top_left_corner_without_crossing_border() -> None:
    cube_xy = (0.10, 0.58)
    goal_xy = (0.85, 0.40)

    plan = select_omni_approach_pose(cube_xy, goal_xy, own_pose=Pose2D(0.40, 0.40, math.pi))

    assert plan is not None
    assert min_border_gap_m(plan.approach_pose) >= FOOTPRINT_BORDER_STOP_M
    assert is_robot_pose_visible(plan.approach_pose) is True


def test_should_prefer_closer_side_approach_when_rear_is_blocked_by_red_cube() -> None:
    cube_xy = (0.50, 0.35)
    goal_xy = (0.85, 0.31)
    reds = ((0.36, 0.35),)

    plan = select_omni_approach_pose(
        cube_xy,
        goal_xy,
        own_pose=Pose2D(0.50, 0.15, math.pi / 2.0),
        red_cubes_xy=reds,
    )

    assert plan is not None
    assert math.hypot(plan.approach_pose.x_m - 0.36, plan.approach_pose.y_m - 0.35) >= 0.06


def test_should_reject_approach_candidates_that_place_scoop_inside_delivery_zone() -> None:
    cube_xy = (1.12, 0.355)
    goal_xy = (1.205, 0.355)

    plan = select_omni_approach_pose(cube_xy, goal_xy, own_pose=Pose2D(0.95, 0.355, 0.0))

    assert plan is None or is_scoop_in_protected_zone(plan.approach_pose) is False


def test_should_keep_previous_approach_angle_when_alternative_is_marginally_cheaper() -> None:
    cube_xy = (0.50, 0.35)
    goal_xy = (0.85, 0.31)
    # Robot is slightly shifted so +30 deg is ~3 cm closer in travel, but 0 rad was preferred.
    own_pose = Pose2D(0.38, 0.25, 0.0)

    without_hyst = select_omni_approach_candidates(cube_xy, goal_xy, own_pose=own_pose)
    with_hyst = select_omni_approach_candidates(
        cube_xy,
        goal_xy,
        own_pose=own_pose,
        preferred_theta_rad=0.0,
    )

    assert len(without_hyst) >= 2
    assert len(with_hyst) >= 2
    assert abs(with_hyst[0].approach_pose.theta_rad) <= DIRECT_PUSH_MAX_ANGLE_RAD


def test_should_keep_safe_arena_open_across_delivery_doorway_when_corridor_unblocked() -> None:
    cfg = ArenaMapConfig()
    doorway_pt = (1.12, 0.355)
    zone_pt = (1.19, 0.355)

    assert is_point_in_doorway_corridor(doorway_pt, cfg) is True
    assert is_point_in_safe_arena(doorway_pt, config=cfg) is True
    assert is_point_in_safe_arena(zone_pt, allow_zone_notch=True, config=cfg) is True
    assert is_point_in_safe_arena((1.12, 0.20), allow_zone_notch=True, config=cfg) is False
    assert is_point_in_safe_arena((1.12, 0.50), allow_zone_notch=True, config=cfg) is False
    assert clamp_to_safe_arena(doorway_pt, cfg) == doorway_pt


def test_should_classify_cube_in_doorway_margin_as_reachable_when_inside_corridor() -> None:
    cfg = ArenaMapConfig()
    doorway_cube = CubeObservation(10, CubeColor.YELLOW, 1.12, 0.355, 0.95)
    border_cube = CubeObservation(11, CubeColor.YELLOW, 1.12, 0.18, 0.95)

    doorway_tag = classify_cube_for_map(
        doorway_cube,
        target_color=CubeColor.YELLOW,
        pre_zone_xy=(0.85, 0.31),
        red_cubes_xy=(),
        peer_pose=None,
        config=cfg,
    )
    border_tag = classify_cube_for_map(
        border_cube,
        target_color=CubeColor.YELLOW,
        pre_zone_xy=(0.85, 0.31),
        red_cubes_xy=(),
        peer_pose=None,
        config=cfg,
    )

    assert doorway_tag == CubeTag.REACHABLE
    assert border_tag == CubeTag.NEAR_BORDER


def test_should_accept_flared_funnel_corners_and_narrow_at_opening() -> None:
    cfg = ArenaMapConfig()

    assert is_point_in_doorway_corridor((1.12, 0.25), cfg) is True
    assert is_point_in_doorway_corridor((1.12, 0.46), cfg) is True
    assert is_point_in_safe_arena((1.12, 0.25), config=cfg) is True
    assert is_point_in_safe_arena((1.12, 0.46), config=cfg) is True
    assert is_point_in_safe_arena((1.16, 0.25), config=cfg) is False
    assert is_point_in_safe_arena((1.16, 0.46), config=cfg) is False
