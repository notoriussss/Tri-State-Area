"""Bounded deterministic grid fallback with full-segment visibility checks."""

import heapq
import math
from collections.abc import Callable

from fleet_core.constants import ARENA_HEIGHT_M, ARENA_WIDTH_M, TRANSIT_GRID_STEP_M

Point = tuple[float, float]
SegmentCheck = Callable[[Point, Point], bool]
NEIGHBOR_OFFSETS = ((-1, -1), (-1, 0), (-1, 1), (0, -1), (0, 1), (1, -1), (1, 0), (1, 1))
MAX_GRID_NODES = (math.ceil(ARENA_WIDTH_M / TRANSIT_GRID_STEP_M) + 1) * (
    math.ceil(ARENA_HEIGHT_M / TRANSIT_GRID_STEP_M) + 1
)


def search_grid_transit(
    start: Point,
    goal: Point,
    *,
    lower: Point,
    upper: Point,
    segment_clear: SegmentCheck,
) -> tuple[Point, ...]:
    """Finds an A* route on a finite grid, then removes visible redundant bends.

    All coordinates and the fixed grid step are meters. Every edge, including
    start/goal connectors and shortcuts, is independently checked. Failure means
    no sampled route was found, not proof of geometric infeasibility. The result
    is not claimed globally optimal or dynamically executable.
    """
    if (
        not _valid_bounds(start, goal, lower=lower, upper=upper)
        or not segment_clear(start, start)
        or not segment_clear(goal, goal)
    ):
        return ()
    counts = tuple(
        max(1, math.ceil((hi - lo) / TRANSIT_GRID_STEP_M))
        for lo, hi in zip(lower, upper, strict=True)
    )
    nodes = {
        (i, j): (
            lower[0] + (upper[0] - lower[0]) * i / counts[0],
            lower[1] + (upper[1] - lower[1]) * j / counts[1],
        )
        for i in range(counts[0] + 1)
        for j in range(counts[1] + 1)
    }
    nodes = {key: point for key, point in nodes.items() if segment_clear(point, point)}
    start_key, goal_key = (-1, -1), (-2, -2)
    nodes[start_key], nodes[goal_key] = start, goal
    costs = {start_key: 0.0}
    previous = {}
    queue = [(math.dist(start, goal), 0.0, start_key)]
    while queue:
        _, cost, key = heapq.heappop(queue)
        if cost != costs[key]:
            continue
        if key == goal_key:
            route = [goal]
            while key != start_key:
                key = previous[key]
                route.append(nodes[key])
            return _simplify(tuple(reversed(route)), segment_clear)
        neighbors = (
            tuple(nodes)
            if key == start_key
            else tuple((key[0] + di, key[1] + dj) for di, dj in NEIGHBOR_OFFSETS) + (goal_key,)
        )
        for other in neighbors:
            if other not in nodes or other == start_key:
                continue
            candidate = cost + math.dist(nodes[key], nodes[other])
            if candidate >= costs.get(other, math.inf):
                continue
            if not segment_clear(nodes[key], nodes[other]):
                continue
            costs[other], previous[other] = candidate, key
            heapq.heappush(queue, (candidate + math.dist(nodes[other], goal), candidate, other))
    return ()


def _valid_bounds(start: Point, goal: Point, *, lower: Point, upper: Point) -> bool:
    if not all(math.isfinite(value) for point in (start, goal, lower, upper) for value in point):
        return False
    if not all(
        lo <= point[axis] <= hi
        for axis, (lo, hi) in enumerate(zip(lower, upper, strict=True))
        for point in (start, goal)
    ):
        return False
    spans = tuple(hi - lo for lo, hi in zip(lower, upper, strict=True))
    if not all(math.isfinite(span) and 0.0 <= span <= ARENA_WIDTH_M for span in spans):
        return False
    counts = tuple(max(1, math.ceil(span / TRANSIT_GRID_STEP_M)) + 1 for span in spans)
    return counts[0] * counts[1] <= MAX_GRID_NODES


def _simplify(route: tuple[Point, ...], segment_clear: SegmentCheck) -> tuple[Point, ...]:
    selected = []
    anchor = 0
    while anchor < len(route) - 1:
        last = len(route) - 1
        while not segment_clear(route[anchor], route[last]):
            last -= 1
        selected.append(route[last])
        anchor = last
    return tuple(selected)
