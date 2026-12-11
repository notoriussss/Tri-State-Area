"""Scheduled arrivals reject impossible injection instead of relocating or hiding cargo."""

from fleet_core.constants import CubeColor
from fleet_core.types import Pose2D
from sim_core.arena_sim import ArenaSimulator, SimCube
from sim_core.arrivals import inject_cubes


def test_should_inject_clear_unique_cargo_without_aliasing_input() -> None:
    arena = ArenaSimulator({"phineas": Pose2D(0.2, 0.5, 0)}, [])
    cube = SimCube(7, CubeColor.BLUE, 0.5, 0.5)
    assert inject_cubes(arena, [cube]) == ()
    arena.cubes[0].x_m = 0.6
    assert cube.x_m == 0.5


def test_should_reject_entire_arrival_if_any_cube_overlaps_robot() -> None:
    arena = ArenaSimulator({"phineas": Pose2D(0.2, 0.5, 0)}, [])
    reasons = inject_cubes(
        arena, [SimCube(7, CubeColor.BLUE, 0.5, 0.5), SimCube(8, CubeColor.YELLOW, 0.2, 0.5)]
    )
    assert reasons
    assert arena.cubes == []


def test_should_reject_cube_overlap_border_and_duplicate_identity() -> None:
    arena = ArenaSimulator({}, [SimCube(1, CubeColor.BLUE, 0.5, 0.5)])
    assert inject_cubes(arena, [SimCube(2, CubeColor.YELLOW, 0.51, 0.5)])
    assert inject_cubes(arena, [SimCube(2, CubeColor.YELLOW, 0.001, 0.5)])
    assert inject_cubes(arena, [SimCube(1, CubeColor.YELLOW, 0.8, 0.5)])
    assert len(arena.cubes) == 1
