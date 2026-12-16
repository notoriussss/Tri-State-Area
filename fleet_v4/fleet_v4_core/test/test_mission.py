"""Unit tests for fleet_v4_core.mission."""

from fleet_v4_core.constants import CubeColor, RobotName
from fleet_v4_core.mission import (
    default_mission_config,
    find_tracked_cube,
    is_cube_in_scoop,
    select_mission_target,
)
from fleet_v4_core.types import CubeObservation, Pose2D


def test_should_select_lowest_cost_reachable_cube_and_skip_border_and_guarded() -> None:
    cfg = default_mission_config(RobotName.FERB.value)
    own_pose = Pose2D(0.25, 0.31, 0.0)
    cubes = (
        CubeObservation(1, CubeColor.YELLOW, 0.02, 0.31, 0.95),  # near border
        CubeObservation(2, CubeColor.YELLOW, 0.45, 0.48, 0.95),  # guarded by red #3
        CubeObservation(3, CubeColor.RED, 0.48, 0.48, 0.95),
        CubeObservation(4, CubeColor.YELLOW, 0.55, 0.31, 0.95),  # clean reachable
        CubeObservation(5, CubeColor.BLUE, 0.40, 0.31, 0.95),  # wrong color
    )

    target = select_mission_target(own_pose, cubes, config=cfg)

    assert target is not None
    assert target.cube.cube_id == 4
    assert target.approach_path.is_valid is True


def test_should_keep_current_target_with_hysteresis_unless_strictly_better() -> None:
    cfg = default_mission_config(RobotName.FERB.value)
    own_pose = Pose2D(0.25, 0.31, 0.0)
    # Cube #11 sits on the y=0.31 lane (slightly shorter); #10 is slightly off-lane (<0.20 m delta).
    cubes = (
        CubeObservation(10, CubeColor.YELLOW, 0.55, 0.44, 0.95),
        CubeObservation(11, CubeColor.YELLOW, 0.55, 0.31, 0.95),
    )

    without_hysteresis = select_mission_target(own_pose, cubes, config=cfg, current_target_id=0)
    with_hysteresis = select_mission_target(own_pose, cubes, config=cfg, current_target_id=10)

    assert without_hysteresis is not None and without_hysteresis.cube.cube_id == 11
    assert with_hysteresis is not None and with_hysteresis.cube.cube_id == 10


def test_should_reidentify_cube_by_nearest_same_color_when_overhead_changes_id() -> None:
    cubes = (
        CubeObservation(99, CubeColor.YELLOW, 0.52, 0.32, 0.95),
        CubeObservation(100, CubeColor.BLUE, 0.50, 0.31, 0.95),
    )

    found = find_tracked_cube(
        cubes,
        target_id=7,
        target_color=CubeColor.YELLOW,
        last_xy=(0.50, 0.31),
    )

    assert found is not None
    assert found.cube_id == 99


def test_should_classify_cube_inside_or_outside_scoop_capture_box() -> None:
    pose = Pose2D(0.40, 0.31, 0.0)

    assert is_cube_in_scoop(pose, (0.52, 0.31)) is True
    assert is_cube_in_scoop(pose, (0.52, 0.44)) is False
    assert is_cube_in_scoop(pose, (0.30, 0.31)) is False


def test_should_reidentify_zone_cube_only_when_allow_in_zone_is_true() -> None:
    cubes = (
        CubeObservation(42, CubeColor.BLUE, 1.21, 0.35, 0.95),
    )

    hidden = find_tracked_cube(
        cubes,
        target_id=9,
        target_color=CubeColor.BLUE,
        last_xy=(1.15, 0.35),
    )
    found = find_tracked_cube(
        cubes,
        target_id=9,
        target_color=CubeColor.BLUE,
        last_xy=(1.15, 0.35),
        allow_in_zone=True,
    )

    assert hidden is None
    assert found is not None and found.cube_id == 42
