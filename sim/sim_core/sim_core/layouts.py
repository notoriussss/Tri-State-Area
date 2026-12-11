"""Seeded initial geometry screens, independent of mission/planner completion."""

import math
import random
from dataclasses import dataclass

from fleet_core.types import Pose2D

from sim_core.audit_geometry import chassis_corners, chassis_overlaps_cube, inside_arena

MAX_CUBES_PER_COLOR = 4
MAX_LAYOUT_ATTEMPTS = 5000
MIN_CUBE_SPACING_M = 0.09
APPROACH_DISTANCE_M = 0.16
APPROACH_DIRECTIONS = 16
EASY_LANE_FIRST_X_M = 0.43
EASY_LANE_SPACING_M = 0.13
EASY_JITTER_M = 0.01


@dataclass(frozen=True)
class Layout:
    """Immutable reproducible layout; accessibility is not a mission feasibility proof."""

    seed: int
    difficulty: int
    robots: tuple[tuple[str, float, float, float], ...]
    cubes: tuple[tuple[int, str, float, float], ...]
    attempts: int = 0


def screen_layout(layout: Layout) -> tuple[str, ...]:
    """Checks initial separation and at least one collision-free local stance per cargo."""
    reasons = []
    for index, (cube_id, color, x_m, y_m) in enumerate(layout.cubes):
        if not inside_arena((x_m, y_m)):
            reasons.append(f"cube_{cube_id}_outside")
        for other in layout.cubes[index + 1 :]:
            if math.dist((x_m, y_m), other[2:]) < MIN_CUBE_SPACING_M:
                reasons.append(f"cube_pair_{cube_id}_{other[0]}")
        for name, rx, ry, heading in layout.robots:
            if chassis_overlaps_cube(Pose2D(rx, ry, heading), (x_m, y_m)):
                reasons.append(f"initial_body_contact_{name}_{cube_id}")
        if color == "red":
            continue
        if not _has_local_stance(layout, cube_id, x_m=x_m, y_m=y_m):
            reasons.append(f"no_local_stance_{cube_id}")
    return tuple(reasons)


def _has_local_stance(layout: Layout, cube_id: int, *, x_m: float, y_m: float) -> bool:
    for direction in range(APPROACH_DIRECTIONS):
        theta = math.tau * direction / APPROACH_DIRECTIONS
        stance = Pose2D(
            x_m - APPROACH_DISTANCE_M * math.cos(theta),
            y_m - APPROACH_DISTANCE_M * math.sin(theta),
            theta,
        )
        if not all(inside_arena(corner) for corner in chassis_corners(stance)):
            continue
        if not any(
            chassis_overlaps_cube(stance, other[2:])
            for other in layout.cubes
            if other[0] != cube_id
        ):
            return True
    return False


def generate_layout(seed: int, *, cubes_per_color: int, difficulty: int) -> Layout:
    """Samples bounded separated layouts, never filtering by controller success.

    Level zero separates color lanes, level one broadens them, level two mixes colors.
    The screen proves initial geometry/local stance only, not reachable delivery routes.
    """
    if not 1 <= cubes_per_color <= MAX_CUBES_PER_COLOR:
        raise ValueError("Requested cube count exceeds bounded generator capacity")
    if difficulty not in (0, 1, 2):
        raise ValueError("Difficulty must be zero, one or two")
    rng = random.Random(seed)
    robots = (("phineas", 0.18, 0.54, 0.0), ("ferb", 0.18, 0.16, 0.0))
    for attempt in range(MAX_LAYOUT_ATTEMPTS):
        cubes = []
        for color in ("blue", "yellow"):
            for index in range(cubes_per_color):
                if difficulty == 0:
                    bounds = (0.51, 0.53) if color == "blue" else (0.17, 0.19)
                elif difficulty == 1:
                    bounds = (0.37, 0.57) if color == "blue" else (0.13, 0.33)
                else:
                    bounds = (0.13, 0.57)
                x_m = (
                    EASY_LANE_FIRST_X_M
                    + index * EASY_LANE_SPACING_M
                    + rng.uniform(-EASY_JITTER_M, EASY_JITTER_M)
                    if difficulty == 0
                    else rng.uniform(0.40, 0.90)
                )
                cubes.append((len(cubes) + 1, color, x_m, rng.uniform(*bounds)))
        cubes.append((len(cubes) + 1, "red", 0.95, 0.10))
        layout = Layout(seed, difficulty, robots, tuple(cubes), attempt + 1)
        if not screen_layout(layout):
            return layout
    raise ValueError(f"No geometry-screened layout within {MAX_LAYOUT_ATTEMPTS} attempts")
