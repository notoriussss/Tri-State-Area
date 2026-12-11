"""Constructive cube-access templates, not proof of joint delivery or Perry capacity."""

import math
import random
from typing import TypedDict

from sim_core.audit_geometry import (
    CHASSIS_HALF_LENGTH_M,
    CHASSIS_HALF_WIDTH_M,
    CUBE_HALF_SIDE_M,
    path_error_m,
)
from sim_core.layouts import Layout

CORRIDOR_Y_M = 0.35
CORRIDOR_ENTRY_X_M = 0.24
CORRIDOR_ROBOT_X_M = 0.22
CORRIDOR_LANES_M = (0.54, 0.16)
CORRIDOR_CUBE_X_M = (0.42, 0.82)
CORRIDOR_JITTER_M = 0.005
ACCESS_OFFSET_M = 0.16
ACCESS_RESERVE_M = 0.03
BODY_RADIUS_M = math.hypot(CHASSIS_HALF_LENGTH_M, CHASSIS_HALF_WIDTH_M)
CUBE_INFLATION_M = BODY_RADIUS_M + math.sqrt(2) * CUBE_HALF_SIDE_M + ACCESS_RESERVE_M


class AccessWitness(TypedDict):
    """Reports conservative stationary-cube access only, not controller feasibility."""

    valid: bool
    minimum_cube_clearance_m: float
    minimum_wall_clearance_m: float
    paths: dict[str, tuple[tuple[float, float], ...]]
    scope: str


def generate_corridor_layout(seed: int, *, cubes_per_color: int) -> Layout:
    """Constructs distinct spaced lanes with reserved center access and fixed off-route red."""
    if cubes_per_color not in (1, 2):
        raise ValueError("Constructive template supports only one or two cubes per color")
    rng = random.Random(seed)
    robots = tuple(
        (name, CORRIDOR_ROBOT_X_M, y_m, 0.0)
        for name, y_m in zip(("phineas", "ferb"), CORRIDOR_LANES_M, strict=True)
    )
    cubes = []
    for color, lane in zip(("blue", "yellow"), CORRIDOR_LANES_M, strict=True):
        for x_m in CORRIDOR_CUBE_X_M[:cubes_per_color]:
            cubes.append(
                (
                    len(cubes) + 1,
                    color,
                    x_m + rng.uniform(-CORRIDOR_JITTER_M, CORRIDOR_JITTER_M),
                    lane + rng.uniform(-CORRIDOR_JITTER_M, CORRIDOR_JITTER_M),
                )
            )
    cubes.append((len(cubes) + 1, "red", 0.06, CORRIDOR_Y_M))
    return Layout(seed, -1, robots, tuple(cubes), 1)


def corridor_access_witness(layout: Layout) -> AccessWitness:
    """Checks frontmost-cargo stance access against all other stationary cubes and walls.

    Circumcircle plus3cm reserve bounds any chassis heading on the access path. Target
    contact and simultaneous peer motion are excluded; this is not a full mission proof.
    """
    minimum_cube = math.inf
    minimum_wall = math.inf
    paths = {}
    for name, robot_x, robot_y, _ in layout.robots:
        color = "blue" if name == "phineas" else "yellow"
        target = max((cube for cube in layout.cubes if cube[1] == color), key=lambda c: c[2])
        stance = (target[2] - ACCESS_OFFSET_M, target[3])
        path = (
            (robot_x, robot_y),
            (CORRIDOR_ENTRY_X_M, robot_y),
            (CORRIDOR_ENTRY_X_M, CORRIDOR_Y_M),
            (stance[0], CORRIDOR_Y_M),
            stance,
        )
        paths[name] = path
        for cube in layout.cubes:
            if cube[0] != target[0]:
                clearance = path_error_m(cube[2:], path) - CUBE_INFLATION_M
                minimum_cube = min(minimum_cube, clearance)
        for x_m, y_m in path:
            clearance = min(x_m, 1.165 - x_m, y_m, 0.70 - y_m) - BODY_RADIUS_M - ACCESS_RESERVE_M
            minimum_wall = min(minimum_wall, clearance)
    return AccessWitness(
        valid=minimum_cube > 0 and minimum_wall > 0,
        minimum_cube_clearance_m=minimum_cube,
        minimum_wall_clearance_m=minimum_wall,
        paths=paths,
        scope="Frontmost access against stationary non-target cubes/walls only; "
        "target contact, peer coordination and delivery capacity not proven",
    )
