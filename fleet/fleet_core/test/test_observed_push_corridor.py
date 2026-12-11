"""Observed next-push geometry must preserve every requested safety reserve."""

import math
import random

import pytest
from fleet_core.constants import (
    ARENA_HEIGHT_M,
    ARENA_WIDTH_M,
    CUBE_SIZE_M,
    ROBOT_CHASSIS_LENGTH_M,
    ROBOT_CHASSIS_WIDTH_M,
    CubeColor,
)
from fleet_core.navigation import NavigationConfig, is_stage_reapproach_clear
from fleet_core.observed_push_corridor import (
    NOMINAL_CONTACT_OFFSET_M,
    is_observed_push_corridor_safe,
)
from fleet_core.types import CubeObservation


def scene():
    cube = CubeObservation(4, CubeColor.YELLOW, 0.5605129508735012, 0.2980892672435013, 1.0)
    others = (
        CubeObservation(3, CubeColor.YELLOW, 0.41591274034646114, 0.16402492436597554, 1.0),
        CubeObservation(5, CubeColor.RED, 0.06, 0.35, 1.0),
    )
    return cube, (0.85, 0.25), others


def test_observed_mirror_push_passes_body_cargo_despite_circle_rejection():
    cube, goal, others = scene()
    assert not is_stage_reapproach_clear(
        (cube.x_m, cube.y_m),
        goal,
        tuple((c.x_m, c.y_m) for c in others),
        config=NavigationConfig(),
        arrival_tolerance_m=0.0,
    )
    assert is_observed_push_corridor_safe(
        cube, goal, other_cubes=others, approach_offset_m=0.14, reserve_m=0.03
    )


@pytest.mark.parametrize("reserve", [0.08, 0.15])
def test_larger_requested_non_target_reserve_is_not_dropped(reserve):
    cube, goal, others = scene()
    assert not is_observed_push_corridor_safe(
        cube, goal, other_cubes=others, approach_offset_m=0.14, reserve_m=reserve
    )


@pytest.mark.parametrize("arrival", [-0.01, 0.001, 0.0125, float("nan")])
def test_unsupported_arrival_region_fails_closed(arrival):
    cube, goal, others = scene()
    assert not is_observed_push_corridor_safe(
        cube,
        goal,
        other_cubes=others,
        approach_offset_m=0.14,
        reserve_m=0.03,
        arrival_reserve_m=arrival,
    )


@pytest.mark.parametrize("obstacle", [(0.7, 0.28), (0.47, 0.32), (0.85, 0.25)])
def test_whole_body_or_cargo_collision_rejects(obstacle):
    cube, goal, others = scene()
    blocker = CubeObservation(99, CubeColor.RED, *obstacle, 1.0)
    assert not is_observed_push_corridor_safe(
        cube, goal, other_cubes=(*others, blocker), approach_offset_m=0.14, reserve_m=0.03
    )


@pytest.mark.parametrize("goal", [(0.85, 0.69), (1.2, 0.25), (float("nan"), 0.25)])
def test_floor_or_nonfinite_goal_rejects(goal):
    cube, _, others = scene()
    assert not is_observed_push_corridor_safe(
        cube, goal, other_cubes=others, approach_offset_m=0.14, reserve_m=0.03
    )


def test_invalid_identity_reserve_and_approach_fail_closed():
    cube, goal, others = scene()
    for offset, reserve in (
        (0.05, 0.03),
        (0.14, 0.029),
        (float("nan"), 0.03),
        (0.14, float("inf")),
    ):
        assert not is_observed_push_corridor_safe(
            cube, goal, other_cubes=others, approach_offset_m=offset, reserve_m=reserve
        )
    assert not is_observed_push_corridor_safe(
        cube, goal, other_cubes=(*others, cube), approach_offset_m=0.14, reserve_m=0.03
    )


def test_seeded_accepted_corridors_have_no_independent_body_cargo_or_floor_violation():

    rng = random.Random(7103)
    radius = math.sqrt(2) * CUBE_SIZE_M / 2
    half_length = ROBOT_CHASSIS_LENGTH_M / 2
    half_width = ROBOT_CHASSIS_WIDTH_M / 2
    accepted = 0
    for _ in range(300):
        cube = CubeObservation(
            1, CubeColor.BLUE, rng.uniform(0.2, 0.85), rng.uniform(0.15, 0.55), 1.0
        )
        goal = (rng.uniform(0.2, 1.0), rng.uniform(0.12, 0.58))
        obstacles = tuple(
            CubeObservation(i, CubeColor.RED, rng.uniform(0.05, 1.1), rng.uniform(0.05, 0.65), 1.0)
            for i in (2, 3)
        )
        if not is_observed_push_corridor_safe(
            cube, goal, other_cubes=obstacles, approach_offset_m=0.14, reserve_m=0.03
        ):
            continue
        accepted += 1
        length = math.hypot(goal[0] - cube.x_m, goal[1] - cube.y_m)
        heading = math.atan2(goal[1] - cube.y_m, goal[0] - cube.x_m)
        cosine, sine = math.cos(heading), math.sin(heading)
        travel = length + 0.14 - NOMINAL_CONTACT_OFFSET_M
        for index in range(101):
            distance = travel * index / 100
            x = cube.x_m - 0.14 * cosine + distance * cosine
            y = cube.y_m - 0.14 * sine + distance * sine
            for sx in (-1, 1):
                for sy in (-1, 1):
                    corner_x = x + sx * half_length * cosine - sy * half_width * sine
                    corner_y = y + sx * half_length * sine + sy * half_width * cosine
                    assert -1e-12 <= corner_x <= ARENA_WIDTH_M + 1e-12
                    assert -1e-12 <= corner_y <= ARENA_HEIGHT_M + 1e-12
            for other in obstacles:
                dx, dy = other.x_m - x, other.y_m - y
                local_x = abs(dx * cosine + dy * sine)
                local_y = abs(-dx * sine + dy * cosine)
                gap = math.hypot(max(local_x - half_length, 0), max(local_y - half_width, 0))
                assert gap >= radius + 0.03 - 1e-12
                cargo_x = cube.x_m + (goal[0] - cube.x_m) * index / 100
                cargo_y = cube.y_m + (goal[1] - cube.y_m) * index / 100
                assert (
                    math.hypot(other.x_m - cargo_x, other.y_m - cargo_y)
                    >= 2 * radius + 0.03 - 1e-12
                )
    assert accepted >= 20
