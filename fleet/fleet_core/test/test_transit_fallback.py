"""Exercises feasible multi-bend transit that a single greedy detour misses."""

import math

from fleet_core.navigation import (
    NavigationConfig,
    distance_point_to_segment,
    is_inside_virtual_margin,
    plan_transit_waypoints,
)


def test_should_find_clear_multibend_transit_between_separated_cube_lanes() -> None:
    config = NavigationConfig()
    start = (0.22, 0.54)
    goal = (0.8645095221382527, 0.3963201390624825)
    obstacles = tuple(
        (x, y, config.red_transit_radius_m)
        for x, y in ((0.42, 0.54), (0.42, 0.16), (0.82, 0.16), (0.06, 0.35))
    )

    route = plan_transit_waypoints(start, goal, obstacles, config=config)

    assert route
    assert route[-1] == goal
    assert all(is_inside_virtual_margin(p, margin_m=config.border_margin_m) for p in route)
    assert all(
        distance_point_to_segment((x, y), a, b) >= radius
        for a, b in zip((start,) + route, route, strict=False)
        for x, y, radius in obstacles
    )
    assert sum(math.dist(a, b) for a, b in zip((start,) + route, route, strict=False)) < 1.1


def test_should_keep_blocked_transit_empty_when_goal_is_inside_obstacle() -> None:
    assert plan_transit_waypoints((0.2, 0.35), (0.8, 0.35), ((0.8, 0.35, 0.17),)) == ()
