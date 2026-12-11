"""Atomic geometry validation for explicitly scheduled offline cargo arrivals."""

from dataclasses import replace
from itertools import combinations

from sim_core.arena_sim import ArenaSimulator, SimCube
from sim_core.audit_geometry import CUBE_HALF_SIDE_M, chassis_overlaps_cube, inside_arena

CUBE_SIDE_M = 2 * CUBE_HALF_SIDE_M


def inject_cubes(arena: ArenaSimulator, arrivals: list[SimCube]) -> tuple[str, ...]:
    """Adds copied cargo only if every new cube has unique identity and clear geometry.

    Rejection preserves the original world. No hidden relocation or delayed retry occurs.
    """
    reasons = []
    seen = {cube.cube_id for cube in arena.cubes}
    for cube in arrivals:
        if cube.cube_id in seen:
            reasons.append(f"duplicate_id:{cube.cube_id}")
        seen.add(cube.cube_id)
        corners = (
            (cube.x_m + dx, cube.y_m + dy)
            for dx in (-CUBE_HALF_SIDE_M, CUBE_HALF_SIDE_M)
            for dy in (-CUBE_HALF_SIDE_M, CUBE_HALF_SIDE_M)
        )
        if not all(inside_arena(point) for point in corners):
            reasons.append(f"cube_outside:{cube.cube_id}")
        for robot, pose in arena.robots.items():
            if chassis_overlaps_cube(pose, (cube.x_m, cube.y_m)):
                reasons.append(f"robot_overlap:{robot}:{cube.cube_id}")
    arrival_ids = {id(cube) for cube in arrivals}
    for first, second in combinations([*arena.cubes, *arrivals], 2):
        if id(first) not in arrival_ids and id(second) not in arrival_ids:
            continue
        if (
            abs(first.x_m - second.x_m) <= CUBE_SIDE_M
            and abs(first.y_m - second.y_m) <= CUBE_SIDE_M
        ):
            reasons.append(f"cube_overlap:{first.cube_id}:{second.cube_id}")
    if not reasons:
        arena.cubes.extend(replace(cube) for cube in arrivals)
    return tuple(reasons)
