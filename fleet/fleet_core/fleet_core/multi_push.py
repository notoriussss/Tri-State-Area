"""Bounded three-push lattice search; no global completeness or optimality claim."""

import math
from collections.abc import Callable

Point = tuple[float, float]
PUSH_GRID_STEP_M = 0.025
MAX_REAPPROACH_CANDIDATES = 64
MAX_PUSH_GRID_NODES = 800


def search_three_pushes(
    start: Point,
    goal: Point,
    *,
    bounds: tuple[float, float, float, float],
    edge_is_safe: Callable[[Point, Point], bool],
    transition_is_safe: Callable[[Point, Point, Point], bool],
) -> tuple[Point, ...]:
    """Checks finite three-edge paths, including release/reapproach transitions."""
    low_x, high_x, low_y, high_y = bounds
    columns = int((high_x - low_x) / PUSH_GRID_STEP_M) + 1
    rows = int((high_y - low_y) / PUSH_GRID_STEP_M) + 1
    if columns <= 0 or rows <= 0 or columns * rows > MAX_PUSH_GRID_NODES:
        return ()
    nodes = tuple(
        (low_x + ix * PUSH_GRID_STEP_M, low_y + iy * PUSH_GRID_STEP_M)
        for ix in range(columns)
        for iy in range(rows)
    )
    firsts = tuple(node for node in nodes if edge_is_safe(start, node))
    lasts = tuple(node for node in nodes if edge_is_safe(node, goal))
    candidates = sorted(
        (math.dist(start, first) + math.dist(first, last) + math.dist(last, goal), first, last)
        for first in firsts
        for last in lasts
        if first != last and edge_is_safe(first, last)
    )
    for _, first, last in candidates[:MAX_REAPPROACH_CANDIDATES]:
        if transition_is_safe(start, first, last) and transition_is_safe(first, last, goal):
            return first, last, goal
    return ()
