"""Unit tests for guided push planning, red avoidance (D7), and transit detours."""

import math

import pytest
from fleet_core.constants import (
    ARENA_WIDTH_M,
    DEFAULT_ENABLED_OUTER_EXCURSION_M,
    RED_STRICT_RADIUS_M,
    RED_TRANSIT_RADIUS_M,
    ExtractMotion,
    PushMode,
)
from fleet_core.navigation import (
    NavigationConfig,
    build_asymmetric_bounds,
    compute_approach_pose,
    distance_point_to_segment,
    is_corridor_clear,
    is_inside_virtual_margin,
    is_rear_clear_for_camera,
    plan_push,
    plan_transit_waypoints,
)
from fleet_core.types import Pose2D


def test_should_place_approach_pose_behind_cube_facing_goal() -> None:
    cube_xy = (0.50, 0.35)
    goal_xy = (0.85, 0.35)

    approach = compute_approach_pose(cube_xy, goal_xy, offset_m=0.14)

    assert approach.x_m == pytest.approx(0.36)
    assert approach.y_m == pytest.approx(0.35)
    assert approach.theta_rad == pytest.approx(0.0)


def test_should_allow_delivery_notch_only_when_zone_entry_permitted() -> None:
    inside_notch = (1.20, 0.35)

    blocked = is_inside_virtual_margin(inside_notch, allow_zone_entry=False)
    allowed = is_inside_virtual_margin(inside_notch, allow_zone_entry=True)

    assert blocked is False
    assert allowed is True


def test_should_select_direct_push_when_corridor_is_free_of_red_cubes() -> None:
    cube_xy = (0.50, 0.35)
    goal_xy = (0.85, 0.35)
    red_cubes = ((0.65, 0.55),)

    plan = plan_push(cube_xy, goal_xy, red_cubes)

    assert plan.mode == PushMode.DIRECT
    assert plan.approach_pose is not None
    assert plan.waypoints == (goal_xy,)


def test_should_select_two_stage_break_when_red_cube_blocks_push_corridor() -> None:
    cube_xy = (0.45, 0.35)
    goal_xy = (0.85, 0.35)
    blocking_red = ((0.65, 0.35),)

    plan = plan_push(cube_xy, goal_xy, blocking_red)

    assert plan.mode == PushMode.TWO_STAGE
    assert plan.approach_pose is not None
    assert len(plan.waypoints) == 2
    assert plan.waypoints[-1] == goal_xy
    assert is_corridor_clear(
        (plan.approach_pose.x_m, plan.approach_pose.y_m),
        plan.waypoints[0],
        blocking_red,
    )


def test_should_select_border_sweep_when_direct_approach_falls_outside_margin() -> None:
    cube_near_top_margin = (0.44, 0.54)
    goal_xy = (0.85, 0.25)

    plan = plan_push(cube_near_top_margin, goal_xy, red_positions=())

    assert plan.mode == PushMode.BORDER_SWEEP
    assert plan.approach_pose is not None
    assert is_inside_virtual_margin(
        (plan.approach_pose.x_m, plan.approach_pose.y_m),
    )
    assert len(plan.waypoints) == 2
    dx = cube_near_top_margin[0] - plan.approach_pose.x_m
    dy = cube_near_top_margin[1] - plan.approach_pose.y_m
    lateral_m = -math.sin(plan.approach_pose.theta_rad) * dx + (
        math.cos(plan.approach_pose.theta_rad) * dy
    )
    assert lateral_m == pytest.approx(0.0, abs=1e-6)


def test_should_plan_border_sweep_with_pickup_margin_when_cube_near_black_tape() -> None:
    goal_xy = (0.85, 0.25)

    bottom_border_plan = plan_push((0.60, 0.13), goal_xy, red_positions=())
    top_border_plan = plan_push((0.44, 0.57), goal_xy, red_positions=())

    assert bottom_border_plan.mode == PushMode.BORDER_SWEEP
    assert bottom_border_plan.approach_pose is not None
    assert bottom_border_plan.approach_pose.y_m >= NavigationConfig().border_pickup_margin_m
    assert is_rear_clear_for_camera(bottom_border_plan.approach_pose) is True
    assert top_border_plan.mode == PushMode.BORDER_SWEEP
    assert top_border_plan.approach_pose is not None
    assert top_border_plan.approach_pose.y_m <= 0.70 - NavigationConfig().border_pickup_margin_m
    assert is_rear_clear_for_camera(top_border_plan.approach_pose) is True


def test_should_differentiate_d7_radii_when_red_cube_is_14cm_from_approach() -> None:
    cube_xy = (0.50, 0.35)
    goal_xy = (0.85, 0.35)
    # Approach is at (0.36, 0.35); red at (0.36, 0.49) is 14 cm away.
    nearby_red = ((0.36, 0.49),)
    cfg_12cm = NavigationConfig(red_transit_radius_m=RED_TRANSIT_RADIUS_M)
    cfg_17cm = NavigationConfig(red_transit_radius_m=RED_STRICT_RADIUS_M)

    plan_12cm = plan_push(cube_xy, goal_xy, nearby_red, config=cfg_12cm)
    plan_17cm = plan_push(cube_xy, goal_xy, nearby_red, config=cfg_17cm)

    assert plan_12cm.mode == PushMode.DIRECT
    assert plan_17cm.mode != PushMode.DIRECT


def test_should_detour_around_red_obstacle_when_planning_transit_waypoints() -> None:
    start_xy = (0.25, 0.35)
    goal_xy = (0.80, 0.35)
    obstacles = ((0.52, 0.35, RED_TRANSIT_RADIUS_M),)

    waypoints = plan_transit_waypoints(start_xy, goal_xy, obstacles)

    assert len(waypoints) == 2
    assert waypoints[-1] == goal_xy
    detour = waypoints[0]
    assert math.hypot(detour[0] - 0.52, detour[1] - 0.35) >= RED_TRANSIT_RADIUS_M
    assert distance_point_to_segment((0.52, 0.35), start_xy, detour) >= RED_TRANSIT_RADIUS_M


def test_should_plan_cubes_near_the_border_when_margin_is_default() -> None:
    goal_xy = (0.85, 0.25)
    near_cubes_xy = (
        (0.60, 0.15),
        (0.64, 0.58),
        (0.14, 0.31),
    )

    for cube_xy in near_cubes_xy:
        plan = plan_push(
            cube_xy,
            goal_xy,
            (),
        )

        assert plan.mode != PushMode.UNREACHABLE
        assert plan.approach_pose is not None


def test_should_plan_scoop_extract_when_cube_is_closer_to_wall_than_half_width() -> None:
    plan = plan_push(
        (0.60, 0.05),
        (0.85, 0.25),
        (),
    )

    assert plan.mode == PushMode.SCOOP_EXTRACT
    assert plan.extract_motion in (
        ExtractMotion.LATERAL_STRAFE,
        ExtractMotion.PIVOT_ROTATE,
    )
    assert plan.approach_pose is not None
    assert plan.extract_end_pose is not None
    assert is_inside_virtual_margin((plan.approach_pose.x_m, plan.approach_pose.y_m)) is True
    assert is_rear_clear_for_camera(plan.approach_pose) is True
    assert is_rear_clear_for_camera(plan.extract_end_pose) is True


def test_should_plan_scoop_extract_for_cube_tight_against_top_border_and_corner() -> None:
    top_plan = plan_push((0.60, 0.66), (0.85, 0.31), ())
    corner_plan = plan_push((0.14, 0.64), (0.85, 0.31), ())

    for plan in (top_plan, corner_plan):
        assert plan.mode == PushMode.SCOOP_EXTRACT
        assert plan.approach_pose is not None
        assert plan.extract_end_pose is not None
        assert is_rear_clear_for_camera(plan.approach_pose) is True
        assert is_rear_clear_for_camera(plan.extract_end_pose) is True


def test_should_plan_scoop_extract_when_red_cube_blocks_behind_target() -> None:
    red_cubes = ((0.48, 0.64),)

    plan = plan_push((0.60, 0.64), (0.85, 0.31), red_cubes)

    assert plan.mode == PushMode.SCOOP_EXTRACT
    assert plan.approach_pose is not None
    assert plan.extract_end_pose is not None
    assert (
        math.hypot(plan.approach_pose.x_m - 0.48, plan.approach_pose.y_m - 0.64)
        >= RED_TRANSIT_RADIUS_M
    )
    assert (
        math.hypot(plan.extract_end_pose.x_m - 0.48, plan.extract_end_pose.y_m - 0.64)
        >= RED_TRANSIT_RADIUS_M
    )


def test_should_mark_cube_unreachable_when_boxed_in_by_red_cubes() -> None:
    red_ring = (
        (0.45, 0.35),
        (0.75, 0.35),
        (0.60, 0.20),
        (0.60, 0.50),
        (0.50, 0.25),
        (0.70, 0.25),
        (0.50, 0.45),
        (0.70, 0.45),
    )

    plan = plan_push((0.60, 0.35), (0.85, 0.35), red_ring)

    assert plan.mode == PushMode.UNREACHABLE
    assert plan.approach_pose is None


def test_should_reject_rear_corners_and_right_camera_edge_in_fov_check() -> None:
    top_right_corner_clip = Pose2D(x_m=1.07, y_m=0.61, theta_rad=-3.01)
    right_edge_clip = Pose2D(x_m=1.13, y_m=0.35, theta_rad=math.pi)
    safe_mid = Pose2D(x_m=0.50, y_m=0.35, theta_rad=0.0)

    assert is_rear_clear_for_camera(top_right_corner_clip) is False
    assert is_rear_clear_for_camera(right_edge_clip) is False
    assert is_rear_clear_for_camera(safe_mid) is True


def test_should_never_push_wall_adjacent_cube_further_into_wall() -> None:
    plan = plan_push((0.015, 0.35), (0.85, 0.35), ())

    if plan.mode != PushMode.UNREACHABLE:
        assert plan.waypoints
        assert plan.waypoints[0][0] >= 0.015


def test_should_not_push_cube_118_at_7cm_into_left_wall() -> None:
    plan = plan_push((0.07, 0.35), (0.85, 0.31), ())

    if plan.mode != PushMode.UNREACHABLE:
        assert plan.waypoints
        assert plan.waypoints[0][0] >= 0.07
        assert plan.approach_pose is not None
        assert is_rear_clear_for_camera(plan.approach_pose) is True


def test_should_allow_outer_excursion_on_left_bottom_top_and_block_right_border() -> None:
    bounds = build_asymmetric_bounds(outer_excursion_m=DEFAULT_ENABLED_OUTER_EXCURSION_M)
    cfg = NavigationConfig(outer_excursion_m=DEFAULT_ENABLED_OUTER_EXCURSION_M)

    bottom_edge_plan = plan_push((0.60, 0.04), (0.85, 0.25), (), config=cfg)
    left_edge_plan = plan_push((0.04, 0.35), (0.85, 0.35), (), config=cfg)
    right_blocked_xy = (ARENA_WIDTH_M - 0.05, 0.15)
    zone_mouth_xy = (1.20, 0.35)
    detour_waypoints = plan_transit_waypoints(
        (0.40, 0.62),
        (0.80, 0.62),
        ((0.60, 0.56, RED_TRANSIT_RADIUS_M),),
        config=cfg,
    )

    assert is_inside_virtual_margin((-0.10, 0.35), bounds=bounds) is True
    assert is_inside_virtual_margin((0.60, -0.10), bounds=bounds) is True
    assert is_inside_virtual_margin((0.60, 0.80), bounds=bounds) is True
    assert is_inside_virtual_margin(right_blocked_xy, bounds=bounds) is False
    assert is_inside_virtual_margin(zone_mouth_xy, allow_zone_entry=True, bounds=bounds) is True
    assert bottom_edge_plan.mode != PushMode.UNREACHABLE
    assert bottom_edge_plan.approach_pose is not None
    assert -DEFAULT_ENABLED_OUTER_EXCURSION_M <= bottom_edge_plan.approach_pose.y_m < 0.0
    assert left_edge_plan.mode != PushMode.UNREACHABLE
    assert left_edge_plan.approach_pose is not None
    assert -DEFAULT_ENABLED_OUTER_EXCURSION_M <= left_edge_plan.approach_pose.x_m < 0.0
    assert len(detour_waypoints) == 2
    assert detour_waypoints[0][1] > 0.70
    assert detour_waypoints[0][1] <= 0.70 + DEFAULT_ENABLED_OUTER_EXCURSION_M


def test_should_never_place_rear_marker_outside_camera_for_top_right_cube_116() -> None:
    strict_cfg = NavigationConfig(outer_excursion_m=0.0)

    plan = plan_push((1.016, 0.563), (1.21, 0.355), (), config=strict_cfg)

    if plan.mode != PushMode.UNREACHABLE:
        assert plan.approach_pose is not None
        assert is_rear_clear_for_camera(plan.approach_pose) is True
