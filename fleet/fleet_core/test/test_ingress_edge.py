"""Pure ingress edge extraction equivalence and no-search regressions."""

import math
import random

import pytest
from fleet_core.constants import CubeColor
from fleet_core.cube_guard import CubeEnvelopeConfig, is_cube_motion_safe, is_cube_pose_clear
from fleet_core.footprint import is_swept_footprint_inside
from fleet_core.navigation import distance_point_to_segment
from fleet_core.oriented_transit import is_fixed_yaw_ingress_edge_clear, plan_fixed_yaw_ingress
from fleet_core.types import CubeObservation, Pose2D, VelocityCmd

TARGET = CubeObservation(1, CubeColor.BLUE, 0.6, 0.35, 1.0)


def original_predicate(start, end, *, target, obstacles):
    a = (start.x_m, start.y_m)
    if any(distance_point_to_segment((x, y), a, end) < r for x, y, r in obstacles):
        return False
    c, s = math.cos(start.theta_rad), math.sin(start.theta_rad)
    dx, dy = end[0] - start.x_m, end[1] - start.y_m
    cmd = VelocityCmd(c * dx + s * dy, -s * dx + c * dy, 0)
    if not is_swept_footprint_inside(start, cmd, 1.0):
        return False
    config = CubeEnvelopeConfig(0.093, 0.0805)
    if a == end:
        return is_cube_pose_clear(start, cubes=(target,), config=config)
    return is_cube_motion_safe(start, cmd, 1.0, cubes=(target,), config=config)


def test_should_match_existing_whole_edge_predicate_for_finite_geometry() -> None:
    rng = random.Random(771)
    for _ in range(300):
        start = Pose2D(rng.uniform(0.1, 1.1), rng.uniform(0.1, 0.6), rng.uniform(-3, 3))
        end = (rng.uniform(0.1, 1.1), rng.uniform(0.1, 0.6))
        obstacles = ((rng.uniform(0.1, 1.1), rng.uniform(0.1, 0.6), 0.17),)
        assert is_fixed_yaw_ingress_edge_clear(
            start, end, target=TARGET, obstacles=obstacles
        ) == original_predicate(start, end, target=TARGET, obstacles=obstacles)


def test_should_check_static_occupancy_and_whole_target_crossing_without_search(monkeypatch):
    def forbidden(*args, **kwargs):
        raise AssertionError("An edge predicate must not search")

    monkeypatch.setattr("fleet_core.oriented_transit.search_grid_transit", forbidden)
    assert not is_fixed_yaw_ingress_edge_clear(
        Pose2D(0.6, 0.35, 0), (0.6, 0.35), target=TARGET, obstacles=()
    )
    assert not is_fixed_yaw_ingress_edge_clear(
        Pose2D(0.3, 0.35, 0), (0.9, 0.35), target=TARGET, obstacles=()
    )
    assert is_fixed_yaw_ingress_edge_clear(
        Pose2D(0.3, 0.15, 0), (0.8, 0.15), target=TARGET, obstacles=()
    )


@pytest.mark.parametrize("start,end,obstacles", [
    (Pose2D(0.3, 0.15, float("inf")), (0.8, 0.15), ()),
    (Pose2D(0.3, 0.15, 0), (float("nan"), 0.15), ()),
    (Pose2D(0.3, 0.15, 0), (0.8, 0.15), ((float("nan"), 0.2, 0.1),)),
    (Pose2D(0.3, 0.15, 0), (0.8, 0.15), ((0.5, 0.2, -0.1),)),
])
def test_should_fail_closed_for_nonfinite_or_negative_geometry(start, end, obstacles):
    assert not is_fixed_yaw_ingress_edge_clear(start, end, target=TARGET, obstacles=obstacles)


def test_should_keep_original_direct_planner_route() -> None:
    assert plan_fixed_yaw_ingress(
        Pose2D(0.3, 0.15, 0), Pose2D(0.8, 0.15, 0), target=TARGET,
        obstacles=(), border_margin_m=0.11,
    ) == ((0.8, 0.15),)
