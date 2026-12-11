"""Unit tests for guided push planning, red avoidance (D7), and transit detours."""

import math

import pytest
from fleet_core.constants import (
    CUBE_SIZE_M,
    RED_STRICT_RADIUS_M,
    RED_TRANSIT_RADIUS_M,
    PushMode,
)
from fleet_core.navigation import (
    NavigationConfig,
    compute_approach_pose,
    distance_point_to_segment,
    is_corridor_clear,
    is_inside_virtual_margin,
    plan_push,
    plan_transit_waypoints,
)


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
    cube_xy = (0.30, 0.25)
    goal_xy = (0.95, 0.25)
    blocking_red = ((0.60, 0.20),)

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


def test_should_reject_left_tape_cube_when_no_collinear_two_push_stance_fits() -> None:
    # The old perpendicular sweep put this cube outside the front contact line.
    plan = plan_push((0.14, 0.35), (0.85, 0.35), red_positions=())
    assert plan.mode == PushMode.UNREACHABLE
    assert plan.approach_pose is None


def test_should_reject_direct_push_for_legacy_subphysical_red_clearance() -> None:
    cube_xy = (0.50, 0.35)
    goal_xy = (0.85, 0.35)
    # Approach is at (0.36, 0.35); red at (0.36, 0.49) is 14 cm away.
    nearby_red = ((0.36, 0.49),)
    cfg_12cm = NavigationConfig(red_transit_radius_m=RED_TRANSIT_RADIUS_M)
    cfg_17cm = NavigationConfig(red_transit_radius_m=RED_STRICT_RADIUS_M)

    plan_12cm = plan_push(cube_xy, goal_xy, nearby_red, config=cfg_12cm)
    plan_17cm = plan_push(cube_xy, goal_xy, nearby_red, config=cfg_17cm)

    assert plan_12cm.mode != PushMode.DIRECT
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


def test_should_reject_transit_goal_outside_border() -> None:
    assert plan_transit_waypoints((0.3, 0.35), (1.5, 0.35), ()) == ()


def test_should_reject_push_goal_outside_border() -> None:
    assert plan_push((0.5, 0.35), (1.5, 0.35), ()).mode == PushMode.UNREACHABLE


def test_should_never_cut_blocker_on_first_detour_segment() -> None:
    start = (0.3, 0.35)
    obstacles = ((0.4, 0.35, 0.08),)
    route = plan_transit_waypoints(start, (0.9, 0.35), obstacles)
    for end in route:
        assert distance_point_to_segment((0.4, 0.35), start, end) >= 0.08
        start = end


def test_should_reject_border_sweep_with_blocked_second_stage() -> None:
    plan = plan_push((0.14, 0.35), (0.85, 0.35), ((0.65, 0.35),))
    assert plan.mode == PushMode.UNREACHABLE


def test_should_reject_push_with_clearance_less_than_controller_tracking_tolerance() -> None:
    plan = plan_push((0.52, 0.22), (0.85, 0.25), ((0.45, 0.35),))
    assert plan.mode == PushMode.UNREACHABLE


def test_should_reject_original_central_blocker_without_tracking_clearance() -> None:
    assert plan_push((0.45, 0.35), (0.85, 0.35), ((0.65, 0.35),)).mode == PushMode.UNREACHABLE


def test_should_keep_border_sweep_approach_collinear_with_cube_and_first_push() -> None:
    cube = (0.82, 0.54)
    plan = plan_push(cube, (0.85, 0.45), ())
    assert plan.mode == PushMode.BORDER_SWEEP
    assert plan.approach_pose is not None
    pose = plan.approach_pose
    lateral = -math.sin(pose.theta_rad) * (cube[0] - pose.x_m) + math.cos(pose.theta_rad) * (
        cube[1] - pose.y_m
    )
    assert abs(lateral) < 1e-9


def test_should_find_three_collinear_pushes_around_rear_cube_when_two_stages_fail() -> None:
    obstacles = ((0.42297, 0.53559), (0.82286, 0.15907), (0.06, 0.35))
    cube = (0.82260, 0.54363)
    plan = plan_push(cube, (0.85, 0.45), obstacles)
    assert plan.mode != PushMode.UNREACHABLE
    assert len(plan.waypoints) >= 3
    start = cube
    for end in plan.waypoints:
        stance = compute_approach_pose(start, end)
        assert is_inside_virtual_margin((stance.x_m, stance.y_m))
        assert is_corridor_clear(
            (stance.x_m, stance.y_m),
            end,
            obstacles,
            half_width_m=NavigationConfig().corridor_half_width_m,
        )
        start = end


def test_should_reject_three_push_chain_when_released_cube_blocks_reapproach() -> None:
    obstacles = ((0.42297, 0.53559), (0.41591, 0.16402), (0.82286, 0.15907), (0.06, 0.35))
    plan = plan_push((0.82260, 0.54363), (0.85, 0.45), obstacles)
    assert plan.mode == PushMode.UNREACHABLE


def test_should_find_mirrored_three_push_chain_beyond_shortest_rejected_candidates() -> None:
    cube = (0.8228589605659412, 0.15906679665461035)
    plan = plan_push(
        cube,
        (0.85, 0.25),
        ((0.41591274034646114, 0.16402492436597554), (0.06, 0.35)),
    )
    assert plan.mode == PushMode.BORDER_SWEEP
    assert len(plan.waypoints) == 3
    assert plan.waypoints[-1] == (0.85, 0.25)


def test_should_reserve_stage_arrival_error_before_reapproach() -> None:
    obstacles = ((0.4198395777, 0.1612608897), (0.06, 0.35))
    config = NavigationConfig(stage_arrival_reserve_m=CUBE_SIZE_M / 2.0)
    plan = plan_push((0.8212112183, 0.162072776), (0.85, 0.25), obstacles, config=config)
    assert plan.mode != PushMode.UNREACHABLE
    for intermediate, following in zip(plan.waypoints, plan.waypoints[1:], strict=False):
        for index in range(16):
            angle = 2.0 * math.pi * index / 16
            observed = (
                intermediate[0] + CUBE_SIZE_M / 2.0 * math.cos(angle),
                intermediate[1] + CUBE_SIZE_M / 2.0 * math.sin(angle),
            )
            approach = compute_approach_pose(observed, following, offset_m=config.approach_offset_m)
            assert is_inside_virtual_margin(
                (approach.x_m, approach.y_m), margin_m=config.border_margin_m
            )
            assert is_corridor_clear(
                (approach.x_m, approach.y_m),
                following,
                obstacles,
                half_width_m=config.corridor_half_width_m,
            )


def test_should_label_full_arrival_disk_mode_stricter_than_nominal_proposal() -> None:
    obstacles = ((0.42297, 0.53559), (0.82286, 0.15907), (0.06, 0.35))
    nominal = plan_push((0.82260, 0.54363), (0.85, 0.45), obstacles)
    robust = plan_push(
        (0.82260, 0.54363),
        (0.85, 0.45),
        obstacles,
        config=NavigationConfig(stage_arrival_reserve_m=CUBE_SIZE_M / 2.0),
    )
    assert nominal.mode != PushMode.UNREACHABLE
    assert robust.mode == PushMode.UNREACHABLE
