"""Unit tests for obstacle and safety circle construction."""

import math

import pytest
from overhead_core.constants import (
    CARRY_EXTENSION_M,
    CUBE_SAFETY_M,
    RED_CUBE_SAFETY_M,
    ROBOT_FOOTPRINT_CIRCLE_COUNT,
    ROBOT_FOOTPRINT_RADIUS_M,
    ROBOT_REAR_REACH_M,
    ROBOT_SCOOP_REACH_M,
    CubeColor,
    ObstacleKind,
    RobotName,
)
from overhead_core.obstacles import (
    ObstacleConfig,
    build_obstacles_for,
    robot_footprint_circles,
)
from overhead_core.types import RobotPose


def _default_config(
    *,
    zone_occupant: str | None = None,
    is_gate_closed: bool = False,
    carrying_robots: frozenset[str] = frozenset(),
) -> ObstacleConfig:
    return ObstacleConfig(
        arena_width_m=1.20,
        arena_height_m=0.80,
        zone_rect=(1.20, 0.25, 1.35, 0.45),
        zone_occupant=zone_occupant,
        is_gate_closed=is_gate_closed,
        carrying_robots=carrying_robots,
    )


def test_should_assign_red_and_normal_safety_radii_when_cubes_present() -> None:
    cubes = [
        (1, CubeColor.RED, 0.30, 0.20, 0.9),
        (2, CubeColor.BLUE, 0.50, 0.40, 0.9),
        (3, CubeColor.YELLOW, 0.70, 0.60, 0.8),
    ]

    obstacle_set = build_obstacles_for(
        RobotName.PHINEAS,
        cubes=cubes,
        robots=[],
        velocities={},
        config=_default_config(),
    )

    assert len(obstacle_set.circles) == 3
    by_id = {c.obstacle_id: c for c in obstacle_set.circles}
    assert by_id[1].kind == ObstacleKind.RED_CUBE
    assert math.isclose(
        by_id[1].radius_m,
        RED_CUBE_SAFETY_M,
    )
    assert by_id[2].kind == ObstacleKind.CUBE
    assert math.isclose(
        by_id[2].radius_m,
        CUBE_SAFETY_M,
    )
    assert by_id[3].kind == ObstacleKind.CUBE
    assert math.isclose(
        by_id[3].radius_m,
        CUBE_SAFETY_M,
    )


def test_should_span_rear_to_scoop_reach_when_theta_is_zero() -> None:
    pose = RobotPose(
        name=RobotName.PHINEAS,
        x=0.40,
        y=0.30,
        theta=0.0,
        confidence=1.0,
    )

    circles = robot_footprint_circles(pose)

    assert len(circles) == ROBOT_FOOTPRINT_CIRCLE_COUNT
    assert [r for _x, _y, r in circles] == pytest.approx(
        [ROBOT_FOOTPRINT_RADIUS_M] * ROBOT_FOOTPRINT_CIRCLE_COUNT
    )
    assert [y for _x, y, _r in circles] == pytest.approx([pose.y] * ROBOT_FOOTPRINT_CIRCLE_COUNT)
    assert max(x + r for x, _y, r in circles) == pytest.approx(pose.x + ROBOT_SCOOP_REACH_M)
    assert min(x - r for x, _y, r in circles) == pytest.approx(pose.x - ROBOT_REAR_REACH_M)


def test_should_align_footprint_along_positive_y_when_theta_is_half_pi() -> None:
    pose = RobotPose(
        name=RobotName.PHINEAS,
        x=0.40,
        y=0.30,
        theta=math.pi / 2.0,
        confidence=1.0,
    )

    circles = robot_footprint_circles(pose)

    assert len(circles) == ROBOT_FOOTPRINT_CIRCLE_COUNT
    assert [x for x, _y, _r in circles] == pytest.approx([pose.x] * ROBOT_FOOTPRINT_CIRCLE_COUNT)
    assert max(y + r for _x, y, r in circles) == pytest.approx(pose.y + ROBOT_SCOOP_REACH_M)
    assert min(y - r for _x, y, r in circles) == pytest.approx(pose.y - ROBOT_REAR_REACH_M)


def test_should_advance_front_edge_by_carry_extension_when_carrying() -> None:
    pose = RobotPose(
        name=RobotName.PHINEAS,
        x=0.40,
        y=0.30,
        theta=0.0,
        confidence=1.0,
    )

    circles = robot_footprint_circles(
        pose,
        is_carrying=True,
    )

    assert len(circles) == ROBOT_FOOTPRINT_CIRCLE_COUNT
    assert max(x + r for x, _y, r in circles) == pytest.approx(
        pose.x + ROBOT_SCOOP_REACH_M + CARRY_EXTENSION_M
    )
    assert min(x - r for x, _y, r in circles) == pytest.approx(pose.x - ROBOT_REAR_REACH_M)


def test_should_exclude_self_and_include_other_robot_velocity_when_building_obstacles() -> None:
    ferb = RobotPose(
        name=RobotName.FERB,
        x=0.80,
        y=0.50,
        theta=1.0,
        confidence=0.9,
    )
    robots = [
        RobotPose(
            name=RobotName.PHINEAS,
            x=0.20,
            y=0.30,
            theta=0.0,
            confidence=1.0,
        ),
        ferb,
    ]
    velocities = {
        RobotName.PHINEAS: (0.10, 0.0),
        RobotName.FERB: (-0.25, 0.15),
    }

    obstacle_set = build_obstacles_for(
        RobotName.PHINEAS,
        cubes=[],
        robots=robots,
        velocities=velocities,
        config=_default_config(),
    )

    assert len(obstacle_set.circles) == ROBOT_FOOTPRINT_CIRCLE_COUNT
    expected_circles = robot_footprint_circles(ferb)
    for obstacle, (exp_x, exp_y, exp_r) in zip(
        obstacle_set.circles,
        expected_circles,
        strict=True,
    ):
        assert obstacle.kind == ObstacleKind.ROBOT
        assert obstacle.obstacle_id == 0
        assert obstacle.x_m == pytest.approx(exp_x)
        assert obstacle.y_m == pytest.approx(exp_y)
        assert obstacle.radius_m == pytest.approx(exp_r)
        assert obstacle.vx_mps == -0.25
        assert obstacle.vy_mps == 0.15


def test_should_extend_footprint_when_other_robot_is_carrying_cube() -> None:
    phineas = RobotPose(
        name=RobotName.PHINEAS,
        x=0.20,
        y=0.30,
        theta=0.0,
        confidence=1.0,
    )
    robots = [
        phineas,
        RobotPose(
            name=RobotName.FERB,
            x=0.80,
            y=0.50,
            theta=0.0,
            confidence=1.0,
        ),
    ]

    obstacle_set = build_obstacles_for(
        RobotName.FERB,
        cubes=[],
        robots=robots,
        velocities={},
        config=_default_config(
            carrying_robots=frozenset({RobotName.PHINEAS}),
        ),
    )

    assert len(obstacle_set.circles) == ROBOT_FOOTPRINT_CIRCLE_COUNT
    assert {c.obstacle_id for c in obstacle_set.circles} == {1}
    assert max(c.x_m + c.radius_m for c in obstacle_set.circles) == pytest.approx(
        phineas.x + ROBOT_SCOOP_REACH_M + CARRY_EXTENSION_M
    )


def test_should_build_four_arena_wall_segments_when_config_given() -> None:
    obstacle_set = build_obstacles_for(
        RobotName.PHINEAS,
        cubes=[],
        robots=[],
        velocities={},
        config=_default_config(
            zone_occupant=RobotName.PHINEAS,
            is_gate_closed=False,
        ),
    )

    wall_segments = [w for w in obstacle_set.walls if w.kind == ObstacleKind.WALL]
    assert len(wall_segments) == 4
    expected_coords = {
        (0.0, 0.0, 1.20, 0.0),
        (1.20, 0.0, 1.20, 0.80),
        (1.20, 0.80, 0.0, 0.80),
        (0.0, 0.80, 0.0, 0.0),
    }
    actual_coords = {(w.x0_m, w.y0_m, w.x1_m, w.y1_m) for w in wall_segments}
    assert actual_coords == expected_coords


def test_should_include_zone_segments_only_for_non_occupant_when_gate_open() -> None:
    config = _default_config(
        zone_occupant=RobotName.PHINEAS,
        is_gate_closed=False,
    )

    occupant_set = build_obstacles_for(
        RobotName.PHINEAS,
        cubes=[],
        robots=[],
        velocities={},
        config=config,
    )
    non_occupant_set = build_obstacles_for(
        RobotName.FERB,
        cubes=[],
        robots=[],
        velocities={},
        config=config,
    )

    occupant_zone = [w for w in occupant_set.walls if w.kind == ObstacleKind.ZONE]
    non_occupant_zone = [w for w in non_occupant_set.walls if w.kind == ObstacleKind.ZONE]
    assert len(occupant_zone) == 0
    assert len(non_occupant_zone) == 4


def test_should_include_zone_segments_for_everyone_when_gate_closed() -> None:
    config = _default_config(
        zone_occupant=RobotName.PHINEAS,
        is_gate_closed=True,
    )

    occupant_set = build_obstacles_for(
        RobotName.PHINEAS,
        cubes=[],
        robots=[],
        velocities={},
        config=config,
    )
    non_occupant_set = build_obstacles_for(
        RobotName.FERB,
        cubes=[],
        robots=[],
        velocities={},
        config=config,
    )

    occupant_zone = [w for w in occupant_set.walls if w.kind == ObstacleKind.ZONE]
    non_occupant_zone = [w for w in non_occupant_set.walls if w.kind == ObstacleKind.ZONE]
    assert len(occupant_zone) == 4
    assert len(non_occupant_zone) == 4
