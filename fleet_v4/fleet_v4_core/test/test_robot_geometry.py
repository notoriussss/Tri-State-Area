"""Unit tests for fleet_v4_core.robot_geometry and its injection into the guards."""

import pytest

from fleet_v4_core.border_guard import limit_reverse_near_border
from fleet_v4_core.constants import (
    ARENA_CENTER_X_M,
    PIVOT_CLEARANCE_RADIUS_M,
    REVERSE_BORDER_STOP_M,
    ROBOT_SCOOP_REACH_M,
    RobotName,
)
from fleet_v4_core.footprint_guard import min_border_gap_m, robot_footprint_points
from fleet_v4_core.robot_geometry import (
    MODEL_GEOMETRY,
    RobotGeometry,
    measured_geometry_for,
)
from fleet_v4_core.types import ArenaMapConfig, Pose2D, VelocityCmd

MM_M = 0.001
ORIGIN_POSE = Pose2D(0.0, 0.0, 0.0)
# Ruler values from docs/robot-geometry-phase-1.md: (body front to blade, body front to wing tip).
RULER_SCOOPS_M = [
    (RobotName.FERB.value, 0.015, 0.040),
    (RobotName.PHINEAS.value, 0.020, 0.075),
]


def test_should_keep_tuned_reach_when_using_model_geometry() -> None:
    assert MODEL_GEOMETRY.scoop_tip_x_m == pytest.approx(ROBOT_SCOOP_REACH_M)
    assert MODEL_GEOMETRY.scoop_sweep_radius_m == pytest.approx(PIVOT_CLEARANCE_RADIUS_M)


def test_should_default_to_model_geometry_when_config_omits_it() -> None:
    assert ArenaMapConfig().geometry == MODEL_GEOMETRY


@pytest.mark.parametrize(("robot_name", "blade_gap_m", "scoop_reach_m"), RULER_SCOOPS_M)
def test_should_match_ruler_when_geometry_is_measured(
    robot_name: str,
    blade_gap_m: float,
    scoop_reach_m: float,
) -> None:
    geometry = measured_geometry_for(robot_name)

    front_x_m = geometry.body_front_x_m
    assert front_x_m + geometry.rear_reach_m == pytest.approx(0.19, abs=MM_M)
    assert geometry.body_width_m == pytest.approx(0.15, abs=MM_M)
    assert geometry.blade_x_m - front_x_m == pytest.approx(blade_gap_m, abs=MM_M)
    assert geometry.scoop_tip_x_m - front_x_m == pytest.approx(scoop_reach_m, abs=MM_M)


def test_should_fall_back_to_model_when_robot_is_unknown() -> None:
    assert measured_geometry_for("unknown") == MODEL_GEOMETRY


@pytest.mark.parametrize("robot_name", [RobotName.FERB.value, RobotName.PHINEAS.value])
def test_should_span_injected_geometry_when_building_footprint(robot_name: str) -> None:
    geometry = measured_geometry_for(robot_name)

    points = robot_footprint_points(ORIGIN_POSE, geometry=geometry)

    assert max(x for x, _ in points) == pytest.approx(geometry.scoop_tip_x_m)
    assert min(x for x, _ in points) == pytest.approx(-geometry.rear_reach_m)


def test_should_use_injected_geometry_when_guards_measure_the_border() -> None:
    long_rear = RobotGeometry(
        body_length_m=0.30,
        body_width_m=0.15,
        rear_reach_m=0.25,
        blade_gap_m=0.02,
        scoop_reach_m=0.07,
        scoop_width_m=0.15,
    )
    config = ArenaMapConfig(geometry=long_rear)
    pose = Pose2D(long_rear.rear_reach_m + REVERSE_BORDER_STOP_M / 2.0, 0.35, 0.0)
    reverse = VelocityCmd(-0.10, 0.0, 0.0)

    assert limit_reverse_near_border(reverse, pose, config=config).vx_mps == 0.0
    assert limit_reverse_near_border(reverse, pose).vx_mps < 0.0
    assert min_border_gap_m(pose, config=config) < min_border_gap_m(pose)


def test_should_give_ferb_more_room_than_phineas_when_facing_a_border() -> None:
    facing_border = Pose2D(ARENA_CENTER_X_M, 0.15, -1.5708)
    ferb = ArenaMapConfig(geometry=measured_geometry_for(RobotName.FERB.value))
    phineas = ArenaMapConfig(geometry=measured_geometry_for(RobotName.PHINEAS.value))

    ferb_gap_m = min_border_gap_m(facing_border, config=ferb)
    phineas_gap_m = min_border_gap_m(facing_border, config=phineas)

    assert ferb_gap_m - phineas_gap_m == pytest.approx(0.035, abs=MM_M)
