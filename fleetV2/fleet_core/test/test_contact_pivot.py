"""Unit tests for unified contact-first and in-place pivot planning."""

import math

from fleet_core.constants import (
    DEFAULT_PIVOT_HEADING_TOL_RAD,
    ExtractMotion,
    PushMode,
)
from fleet_core.contact_pivot import (
    best_safe_pivot_delta,
    find_stage_pivot,
    plan_contact_and_pivot,
)
from fleet_core.math_utils import wrap_angle
from fleet_core.navigation import (
    NavigationConfig,
    is_rear_clear_for_camera,
)
from fleet_core.types import Pose2D


def test_should_pick_direct_contact_and_pivot_when_robot_is_opposite_goal() -> None:
    cfg = NavigationConfig()

    plan = plan_contact_and_pivot(
        (0.90, 0.35),
        (0.50, 0.35),
        (0.85, 0.35),
        red_positions=(),
        config=cfg,
    )

    assert plan.mode == PushMode.DIRECT
    assert plan.approach_pose is not None
    assert plan.approach_pose.x_m > 0.50
    assert plan.pivot_target_theta_rad is not None
    assert plan.pivot_direction in (-1, 1)
    assert plan.extract_motion == ExtractMotion.PIVOT_ROTATE


def test_should_skip_pivot_when_robot_starts_aligned_behind_cube() -> None:
    cfg = NavigationConfig()

    plan = plan_contact_and_pivot(
        (0.20, 0.35),
        (0.50, 0.35),
        (0.85, 0.35),
        red_positions=(),
        config=cfg,
    )

    assert plan.mode == PushMode.DIRECT
    assert plan.approach_pose is not None
    assert plan.approach_pose.x_m < 0.50
    assert abs(plan.approach_pose.theta_rad) <= DEFAULT_PIVOT_HEADING_TOL_RAD
    assert plan.pivot_target_theta_rad is None
    assert plan.pivot_direction == 0


def test_should_plan_camera_safe_contact_and_two_stage_pivot_near_left_wall() -> None:
    cfg = NavigationConfig()

    plan = plan_contact_and_pivot(
        (0.40, 0.35),
        (0.05, 0.35),
        (0.85, 0.35),
        red_positions=(),
        config=cfg,
    )

    assert plan.mode == PushMode.TWO_STAGE
    assert plan.approach_pose is not None
    assert is_rear_clear_for_camera(plan.approach_pose)
    assert plan.pivot_target_theta_rad is not None
    assert len(plan.waypoints) == 2
    assert plan.waypoints[0][0] > 0.05


def test_should_take_long_arc_around_red_obstacle_during_in_place_pivot() -> None:
    cfg = NavigationConfig()
    engage_pose = Pose2D(x_m=0.50, y_m=0.35, theta_rad=0.0)
    # Place red at -45 deg radial distance 0.19 m: start (0 deg) and end (-90 deg) are 0.136 m
    # away (> 0.12 m), while mid-CW (-45 deg) is 0.08 m (< 0.12 m), forcing +270 deg CCW.
    red_obs = ((0.634, 0.216, cfg.red_transit_radius_m),)

    pivot = best_safe_pivot_delta(
        engage_pose,
        -math.pi / 2.0,
        red_obs=red_obs,
        config=cfg,
    )

    assert pivot is not None
    delta_rad, direction = pivot
    assert delta_rad > math.pi
    assert direction == 1


def test_should_return_unreachable_when_cube_is_ringed_by_red_cubes() -> None:
    cfg = NavigationConfig()
    reds = (
        (0.45, 0.35),
        (0.75, 0.35),
        (0.60, 0.20),
        (0.60, 0.50),
        (0.50, 0.25),
        (0.70, 0.25),
        (0.50, 0.45),
        (0.70, 0.45),
    )

    plan = plan_contact_and_pivot(
        (0.25, 0.35),
        (0.60, 0.35),
        (0.85, 0.35),
        red_positions=reds,
        config=cfg,
    )

    assert plan.mode == PushMode.UNREACHABLE


def test_should_find_stage_pivot_when_corridor_is_clear_and_reject_when_blocked() -> None:
    cfg = NavigationConfig()
    pose = Pose2D(x_m=0.50, y_m=0.30, theta_rad=-math.pi / 2.0)

    clear_pivot = find_stage_pivot(
        pose,
        (0.85, 0.31),
        red_positions=(),
        config=cfg,
    )
    blocked_pivot = find_stage_pivot(
        pose,
        (0.85, 0.31),
        red_positions=((0.68, 0.305),),
        config=cfg,
    )

    assert clear_pivot is not None
    target_theta, pivot_dir = clear_pivot
    assert abs(wrap_angle(target_theta - math.atan2(0.01, 0.35))) < 1e-6
    assert pivot_dir == 1
    assert blocked_pivot is None
