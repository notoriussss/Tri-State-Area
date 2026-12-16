"""Unit tests for fleet_v4_core.path_planner (2D A* + string-pulling)."""

import time

from fleet_v4_core.arena_map import (
    distance_point_to_segment,
    is_point_in_safe_arena,
)
from fleet_v4_core.constants import (
    RED_STOP_RADIUS_M,
    ROBOT_SAFETY_RADIUS_M,
    CubeColor,
    PlannerState,
)
from fleet_v4_core.path_planner import (
    plan_arena_path,
    plan_cube_push_waypoints,
    plan_preview_to_best_cube,
)
from fleet_v4_core.types import (
    CubeObservation,
    PlanSnapshot,
    Pose2D,
)


def test_should_return_direct_two_point_path_when_arena_is_clear() -> None:
    path = plan_arena_path((0.22, 0.25), (0.85, 0.40))

    assert path.is_valid is True
    assert path.waypoints == ((0.22, 0.25), (0.85, 0.40))
    assert path.length_m > 0.60


def test_should_detour_around_red_cube_keeping_at_least_12cm_and_015m_border_margin() -> None:
    red_cube = CubeObservation(10, CubeColor.RED, 0.55, 0.35, 0.95)
    t0 = time.perf_counter()

    path = plan_arena_path(
        (0.22, 0.35),
        (0.88, 0.35),
        cubes=(red_cube,),
    )
    elapsed_ms = (time.perf_counter() - t0) * 1000.0

    assert path.is_valid is True
    assert len(path.waypoints) >= 3
    assert elapsed_ms < 25.0
    for wp in path.waypoints:
        assert is_point_in_safe_arena(wp) is True
    for idx in range(1, len(path.waypoints)):
        seg_dist_m = distance_point_to_segment(
            (red_cube.x_m, red_cube.y_m),
            path.waypoints[idx - 1],
            path.waypoints[idx],
        )
        assert seg_dist_m >= RED_STOP_RADIUS_M


def test_should_detour_around_peer_robot_and_avoid_peer_planned_corridor() -> None:
    peer_pose = Pose2D(0.55, 0.35, 0.0)
    peer_path = ((0.30, 0.46), (0.85, 0.46))

    path = plan_arena_path(
        (0.22, 0.36),
        (0.88, 0.36),
        peer_pose=peer_pose,
        peer_path=peer_path,
    )

    assert path.is_valid is True
    for idx in range(1, len(path.waypoints)):
        peer_dist_m = distance_point_to_segment(
            (peer_pose.x_m, peer_pose.y_m),
            path.waypoints[idx - 1],
            path.waypoints[idx],
        )
        assert peer_dist_m >= ROBOT_SAFETY_RADIUS_M
    # Because upper lane y=0.46 has peer_path penalty, A* routes below peer (y < 0.35).
    assert min(wp[1] for wp in path.waypoints) < 0.30


def test_should_reject_goal_outside_safe_margin_unless_zone_notch_is_enabled() -> None:
    blocked_notch = plan_arena_path((0.85, 0.355), (1.20, 0.355), allow_zone_notch=False)
    allowed_notch = plan_arena_path((0.85, 0.355), (1.20, 0.355), allow_zone_notch=True)
    border_goal = plan_arena_path((0.50, 0.35), (0.50, 0.05))

    assert blocked_notch.is_valid is False
    assert allowed_notch.is_valid is True
    assert border_goal.is_valid is False


def test_should_escape_into_safe_arena_when_robot_starts_slightly_outside_margin() -> None:
    path = plan_arena_path((0.11, 0.35), (0.60, 0.35))

    assert path.is_valid is True
    assert path.waypoints[-1] == (0.60, 0.35)
    assert is_point_in_safe_arena(path.waypoints[-1]) is True


def test_should_select_lowest_cost_reachable_cube_and_skip_peer_claimed_cube() -> None:
    own_pose = Pose2D(0.22, 0.31, 0.0)
    cubes = (
        CubeObservation(1, CubeColor.YELLOW, 0.45, 0.31, 0.95),
        CubeObservation(2, CubeColor.YELLOW, 0.62, 0.35, 0.95),
        CubeObservation(3, CubeColor.RED, 0.45, 0.50, 0.95),
    )
    peer_plan = PlanSnapshot(
        name="phineas",
        state=PlannerState.GO_TO_APPROACH,
        target_cube_id=1,
        target_pose=Pose2D(0.31, 0.31, 0.0),
        path=((0.25, 0.40), (0.31, 0.31)),
        received_at_s=1.0,
    )

    cube_id, approach, planned = plan_preview_to_best_cube(
        own_pose,
        cubes,
        target_color=CubeColor.YELLOW,
        pre_zone_xy=(0.85, 0.31),
        peer_plan=peer_plan,
    )

    assert cube_id == 2
    assert approach is not None
    assert planned.is_valid is True


def test_should_plan_two_stage_cube_push_waypoints_around_red_obstacle() -> None:
    cubes = (
        CubeObservation(1, CubeColor.YELLOW, 0.42, 0.31, 0.95),
        CubeObservation(2, CubeColor.RED, 0.62, 0.31, 0.95),
    )

    path = plan_cube_push_waypoints(
        (0.42, 0.31),
        (0.85, 0.31),
        cubes=cubes,
        excluded_cube_id=1,
    )

    assert path.is_valid is True
    assert len(path.waypoints) >= 3
    for idx in range(1, len(path.waypoints)):
        seg_dist_m = distance_point_to_segment(
            (0.62, 0.31),
            path.waypoints[idx - 1],
            path.waypoints[idx],
        )
        assert seg_dist_m >= RED_STOP_RADIUS_M
