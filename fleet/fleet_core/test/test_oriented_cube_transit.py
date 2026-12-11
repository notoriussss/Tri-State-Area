"""Full-edge fixed-yaw chassis/cube planning without circular-body false blockage."""

import math

import pytest
from fleet_core.constants import CubeColor
from fleet_core.oriented_cube_transit import (
    is_fixed_yaw_cube_edge_clear,
    plan_fixed_yaw_cube_transit,
)
from fleet_core.types import CubeObservation, Pose2D

START = Pose2D(0.22, 0.35, 0.0)
GOAL = Pose2D(0.82, 0.35, 0.0)
CUBES = (
    CubeObservation(1, CubeColor.BLUE, 0.52, 0.2, 1.0),
    CubeObservation(2, CubeColor.YELLOW, 0.52, 0.5, 1.0),
)


def test_should_plan_straight_corridor_with_thirty_mm_reserve() -> None:
    assert plan_fixed_yaw_cube_transit(START, GOAL, cubes=CUBES) == ((0.82, 0.35),)


def test_should_reject_rotated_body_without_reducing_reserve() -> None:
    start = Pose2D(START.x_m, START.y_m, math.pi / 4)
    goal = Pose2D(GOAL.x_m, GOAL.y_m, math.pi / 4)
    assert not is_fixed_yaw_cube_edge_clear(start, goal, cubes=CUBES)
    assert not plan_fixed_yaw_cube_transit(start, goal, cubes=CUBES)


def test_should_keep_peer_circles_conservative() -> None:
    assert not plan_fixed_yaw_cube_transit(
        START, GOAL, cubes=CUBES, peer_obstacles=((0.52, 0.35, 0.34),)
    )


def test_should_detect_mid_edge_cube_with_clear_endpoints() -> None:
    cubes = (CubeObservation(1, CubeColor.RED, 0.52, 0.35, 1.0),)
    assert is_fixed_yaw_cube_edge_clear(START, START, cubes=cubes)
    assert is_fixed_yaw_cube_edge_clear(GOAL, GOAL, cubes=cubes)
    assert not is_fixed_yaw_cube_edge_clear(START, GOAL, cubes=cubes)
    route = plan_fixed_yaw_cube_transit(START, GOAL, cubes=cubes)
    assert route and route != ((GOAL.x_m, GOAL.y_m),)
    previous = START
    for x, y in route:
        following = Pose2D(x, y, START.theta_rad)
        assert is_fixed_yaw_cube_edge_clear(previous, following, cubes=cubes)
        previous = following


@pytest.mark.parametrize("start,goal,reserve", [
    (Pose2D(float("nan"), 0.35, 0), GOAL, 0.03),
    (START, Pose2D(0.82, float("inf"), 0), 0.03),
    (START, GOAL, float("nan")),
    (START, GOAL, 0.029),
    (START, Pose2D(0.82, 0.35, 0.1), 0.03),
    (Pose2D(0.1, 0.35, 0), GOAL, 0.03),
])
def test_should_reject_invalid_or_outside_reserved_geometry(start, goal, reserve) -> None:
    assert not plan_fixed_yaw_cube_transit(start, goal, cubes=(), reserve_m=reserve)


def test_should_reject_nonfinite_cube_or_peer_geometry() -> None:
    invalid = (CubeObservation(1, CubeColor.RED, float("nan"), 0.2, 1),)
    assert not plan_fixed_yaw_cube_transit(START, GOAL, cubes=invalid)
    assert not plan_fixed_yaw_cube_transit(
        START, GOAL, cubes=(), peer_obstacles=((0.5, 0.4, -0.1),)
    )


def test_should_not_treat_zero_peer_radius_as_zero_body_extent() -> None:
    assert not is_fixed_yaw_cube_edge_clear(
        START, GOAL, cubes=(), peer_obstacles=((0.52, 0.35, 0.0),)
    )
