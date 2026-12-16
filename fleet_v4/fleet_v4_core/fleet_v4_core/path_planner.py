"""Grid-based 2D A* trajectory planner with line-of-sight string-pulling.

Plans collision-free waypoint trajectories on a 2.5 cm arena grid (52 x 28 cells)
around red cubes (>= 0.12 m clearance), loose cubes, virtual border margins
(0.15 m), and the peer robot's pose and planned path corridor.
"""

import heapq
import math
from dataclasses import dataclass, field

from fleet_v4_core.arena_map import (
    ArenaMapConfig,
    CircularObstacle,
    build_transit_obstacles,
    clamp_to_safe_arena,
    classify_cube_for_map,
    compute_approach_pose,
    distance_point_to_segment,
    is_point_in_safe_arena,
    is_segment_clear,
    resolve_push_goal_xy,
)
from fleet_v4_core.constants import (
    GRID_CELL_SIZE_M,
    PEER_CORRIDOR_PENALTY_COST,
    PEER_CORRIDOR_RADIUS_M,
    POINT_EPSILON_M,
    RED_PREFERRED_RADIUS_M,
    RED_STOP_RADIUS_M,
    ROBOT_SAFETY_RADIUS_M,
    CubeColor,
    CubeTag,
)
from fleet_v4_core.math_utils import clamp
from fleet_v4_core.types import CubeObservation, PlanSnapshot, Point2D, Pose2D

GridCell = tuple[int, int]
DIAG_COST: float = math.sqrt(2.0)
GRID_BUFFER_RATIO: float = 0.55
NEIGHBORS_8: tuple[tuple[int, int, float], ...] = (
    (1, 0, 1.0),
    (-1, 0, 1.0),
    (0, 1, 1.0),
    (0, -1, 1.0),
    (1, 1, DIAG_COST),
    (1, -1, DIAG_COST),
    (-1, 1, DIAG_COST),
    (-1, -1, DIAG_COST),
)


@dataclass(frozen=True)
class PathPlannerConfig:
    """Grid resolution, clearance tiers, and peer-corridor soft penalty weights."""

    cell_size_m: float = GRID_CELL_SIZE_M
    preferred_red_radius_m: float = RED_PREFERRED_RADIUS_M
    min_red_radius_m: float = RED_STOP_RADIUS_M
    strict_peer_radius_m: float = ROBOT_SAFETY_RADIUS_M
    peer_corridor_radius_m: float = PEER_CORRIDOR_RADIUS_M
    peer_corridor_penalty: float = PEER_CORRIDOR_PENALTY_COST
    arena: ArenaMapConfig = field(default_factory=ArenaMapConfig)


@dataclass(frozen=True)
class PlannedPath:
    """Smoothed collision-free waypoint sequence in arena coordinates."""

    waypoints: tuple[Point2D, ...]
    length_m: float
    is_valid: bool


EMPTY_PATH = PlannedPath(waypoints=(), length_m=0.0, is_valid=False)


def plan_arena_path(
    start_xy: Point2D,
    goal_xy: Point2D,
    *,
    cubes: tuple[CubeObservation, ...] = (),
    peer_pose: Pose2D | None = None,
    peer_path: tuple[Point2D, ...] = (),
    excluded_cube_id: int = 0,
    allow_zone_notch: bool = False,
    config: PathPlannerConfig | None = None,
) -> PlannedPath:
    """Plans a collision-free smoothed waypoint path from start_xy to goal_xy."""
    cfg = config or PathPlannerConfig()
    if not is_point_in_safe_arena(goal_xy, allow_zone_notch=allow_zone_notch, config=cfg.arena):
        return EMPTY_PATH

    pref_obs = build_transit_obstacles(
        cubes,
        peer_pose=peer_pose,
        excluded_cube_id=excluded_cube_id,
        red_radius_m=cfg.preferred_red_radius_m,
        include_non_target_cubes=True,
        config=cfg.arena,
    )
    path = _plan_with_obstacles(
        start_xy,
        goal_xy,
        pref_obs,
        peer_path=peer_path,
        allow_zone_notch=allow_zone_notch,
        config=cfg,
    )
    if path.is_valid:
        return path

    strict_obs = build_transit_obstacles(
        cubes,
        peer_pose=peer_pose,
        excluded_cube_id=excluded_cube_id,
        red_radius_m=cfg.min_red_radius_m,
        peer_radius_m=cfg.strict_peer_radius_m,
        include_non_target_cubes=False,
        config=cfg.arena,
    )
    return _plan_with_obstacles(
        start_xy,
        goal_xy,
        strict_obs,
        peer_path=peer_path,
        allow_zone_notch=allow_zone_notch,
        config=cfg,
    )


def plan_cube_push_waypoints(
    cube_xy: Point2D,
    push_goal_xy: Point2D,
    *,
    cubes: tuple[CubeObservation, ...] = (),
    peer_pose: Pose2D | None = None,
    excluded_cube_id: int = 0,
    config: PathPlannerConfig | None = None,
) -> PlannedPath:
    """Plans A* extraction/push waypoints around red cubes and borders toward the goal."""
    red_cubes = tuple(c for c in cubes if c.color == CubeColor.RED)
    return plan_arena_path(
        cube_xy,
        push_goal_xy,
        cubes=red_cubes,
        peer_pose=None,
        excluded_cube_id=excluded_cube_id,
        config=config,
    )


def plan_preview_to_best_cube(
    own_pose: Pose2D,
    cubes: tuple[CubeObservation, ...],
    *,
    target_color: CubeColor,
    pre_zone_xy: Point2D,
    peer_pose: Pose2D | None = None,
    peer_plan: PlanSnapshot | None = None,
    config: PathPlannerConfig | None = None,
) -> tuple[int, Pose2D | None, PlannedPath]:
    """Selects the lowest-cost reachable target cube and returns its planned approach path."""
    cfg = config or PathPlannerConfig()
    red_xy = tuple((c.x_m, c.y_m) for c in cubes if c.color == CubeColor.RED)
    peer_target_id = peer_plan.target_cube_id if peer_plan is not None else 0
    peer_path = peer_plan.path if peer_plan is not None else ()
    own_xy = (own_pose.x_m, own_pose.y_m)
    best: tuple[float, int, Pose2D | None, PlannedPath] = (math.inf, 0, None, EMPTY_PATH)

    for cube in cubes:
        tag = classify_cube_for_map(
            cube,
            target_color=target_color,
            pre_zone_xy=pre_zone_xy,
            red_cubes_xy=red_xy,
            peer_target_id=peer_target_id,
            peer_pose=peer_pose,
            config=cfg.arena,
        )
        if tag != CubeTag.REACHABLE:
            continue
        push_goal_xy = resolve_push_goal_xy(
            (cube.x_m, cube.y_m),
            pre_zone_xy=pre_zone_xy,
        )
        approach = compute_approach_pose(
            (cube.x_m, cube.y_m),
            push_goal_xy,
            red_cubes_xy=red_xy,
            peer_pose=peer_pose,
            config=cfg.arena,
        )
        if approach is None:
            continue
        cand = plan_arena_path(
            own_xy,
            (approach.x_m, approach.y_m),
            cubes=cubes,
            peer_pose=peer_pose,
            peer_path=peer_path,
            excluded_cube_id=cube.cube_id,
            config=cfg,
        )
        if not cand.is_valid:
            continue
        cost = cand.length_m + math.hypot(pre_zone_xy[0] - cube.x_m, pre_zone_xy[1] - cube.y_m)
        if cost < best[0]:
            best = (cost, cube.cube_id, approach, cand)

    return best[1], best[2], best[3]


def polyline_length(waypoints: tuple[Point2D, ...]) -> float:
    """Computes total Euclidean arc length of a waypoint sequence in meters."""
    if len(waypoints) < 2:
        return 0.0
    return sum(
        math.hypot(waypoints[i][0] - waypoints[i - 1][0], waypoints[i][1] - waypoints[i - 1][1])
        for i in range(1, len(waypoints))
    )


def _plan_with_obstacles(
    start_xy: Point2D,
    goal_xy: Point2D,
    obstacles: tuple[CircularObstacle, ...],
    *,
    peer_path: tuple[Point2D, ...],
    allow_zone_notch: bool,
    config: PathPlannerConfig,
) -> PlannedPath:
    if _point_inside_obstacle(goal_xy, obstacles):
        return EMPTY_PATH
    if math.hypot(goal_xy[0] - start_xy[0], goal_xy[1] - start_xy[1]) <= POINT_EPSILON_M:
        return PlannedPath(waypoints=(start_xy,), length_m=0.0, is_valid=True)

    is_start_safe = is_point_in_safe_arena(
        start_xy,
        allow_zone_notch=allow_zone_notch,
        config=config.arena,
    )
    is_direct_ok = _is_direct_segment_ok(
        start_xy,
        goal_xy,
        obstacles,
        is_start_safe=is_start_safe,
        peer_path=peer_path,
        allow_zone_notch=allow_zone_notch,
        config=config,
    )
    if is_direct_ok:
        pts = (start_xy, goal_xy)
        return PlannedPath(waypoints=pts, length_m=polyline_length(pts), is_valid=True)

    entry_xy = start_xy if is_start_safe else clamp_to_safe_arena(start_xy, config.arena)
    raw_cells = _astar_grid(
        entry_xy,
        goal_xy,
        obstacles,
        peer_path=peer_path,
        allow_zone_notch=allow_zone_notch,
        config=config,
    )
    if not raw_cells:
        return EMPTY_PATH

    mid_pts = [_cell_center(cell, config.cell_size_m) for cell in raw_cells[1:-1]]
    smoothed = _smooth_waypoints(
        (entry_xy, *mid_pts, goal_xy),
        obstacles,
        allow_zone_notch=allow_zone_notch,
        config=config.arena,
    )
    if not is_start_safe and start_xy != smoothed[0]:
        smoothed = (start_xy, *smoothed)
    return PlannedPath(waypoints=smoothed, length_m=polyline_length(smoothed), is_valid=True)


def _astar_grid(
    start_xy: Point2D,
    goal_xy: Point2D,
    obstacles: tuple[CircularObstacle, ...],
    *,
    peer_path: tuple[Point2D, ...],
    allow_zone_notch: bool,
    config: PathPlannerConfig,
) -> list[GridCell]:
    cell_m = config.cell_size_m
    cols = math.ceil(config.arena.zone_max_x_m / cell_m)
    rows = math.ceil(config.arena.height_m / cell_m)
    start_cell = _xy_to_cell(start_xy, cell_m, bounds=(cols, rows))
    goal_cell = _xy_to_cell(goal_xy, cell_m, bounds=(cols, rows))
    blocked = _build_blocked_cells(
        (cols, rows),
        (start_cell, goal_cell),
        obstacles,
        allow_zone_notch=allow_zone_notch,
        config=config,
    )
    if goal_cell in blocked:
        return []

    open_heap: list[tuple[float, GridCell]] = [(0.0, start_cell)]
    g_score: dict[GridCell, float] = {start_cell: 0.0}
    came_from: dict[GridCell, GridCell] = {}

    while open_heap:
        _, cur = heapq.heappop(open_heap)
        if cur == goal_cell:
            return _reconstruct_cells(came_from, cur)
        for dc, dr, mult in NEIGHBORS_8:
            nxt = (cur[0] + dc, cur[1] + dr)
            if not _is_neighbor_traversable(cur, nxt, (cols, rows), blocked=blocked):
                continue
            near_peer = _point_near_polyline(
                _cell_center(nxt, cell_m),
                peer_path,
                config.peer_corridor_radius_m,
            )
            penalty = config.peer_corridor_penalty if near_peer else 0.0
            cand_g = g_score[cur] + mult * cell_m * (1.0 + penalty)
            if cand_g < g_score.get(nxt, math.inf):
                came_from[nxt] = cur
                g_score[nxt] = cand_g
                heapq.heappush(open_heap, (cand_g + _octile_h(nxt, goal_cell, cell_m), nxt))
    return []


def _is_direct_segment_ok(
    start_xy: Point2D,
    goal_xy: Point2D,
    obstacles: tuple[CircularObstacle, ...],
    *,
    is_start_safe: bool,
    peer_path: tuple[Point2D, ...],
    allow_zone_notch: bool,
    config: PathPlannerConfig,
) -> bool:
    if not is_start_safe:
        return False
    if _touches_peer_corridor(
        start_xy,
        goal_xy,
        peer_path=peer_path,
        radius_m=config.peer_corridor_radius_m,
    ):
        return False
    return is_segment_clear(
        start_xy,
        goal_xy,
        obstacles,
        allow_zone_notch=allow_zone_notch,
        config=config.arena,
    )


def _is_neighbor_traversable(
    cur: GridCell,
    nxt: GridCell,
    bounds: tuple[int, int],
    *,
    blocked: set[GridCell],
) -> bool:
    cols, rows = bounds
    if not (0 <= nxt[0] < cols and 0 <= nxt[1] < rows) or nxt in blocked:
        return False
    if nxt[0] != cur[0] and nxt[1] != cur[1]:
        return (nxt[0], cur[1]) not in blocked and (cur[0], nxt[1]) not in blocked
    return True


def _build_blocked_cells(
    bounds: tuple[int, int],
    endpoints: tuple[GridCell, GridCell],
    obstacles: tuple[CircularObstacle, ...],
    *,
    allow_zone_notch: bool,
    config: PathPlannerConfig,
) -> set[GridCell]:
    cols, rows = bounds
    start_cell, goal_cell = endpoints
    pad_m = GRID_BUFFER_RATIO * config.cell_size_m
    blocked: set[GridCell] = set()
    for col in range(cols):
        for row in range(rows):
            cell = (col, row)
            if cell == start_cell:
                continue
            xy = _cell_center(cell, config.cell_size_m)
            is_safe = is_point_in_safe_arena(
                xy,
                allow_zone_notch=allow_zone_notch,
                config=config.arena,
            )
            extra = 0.0 if cell == goal_cell else pad_m
            if not is_safe or _point_inside_obstacle(xy, obstacles, extra_m=extra):
                blocked.add(cell)
    return blocked


def _smooth_waypoints(
    points: tuple[Point2D, ...],
    obstacles: tuple[CircularObstacle, ...],
    *,
    allow_zone_notch: bool,
    config: ArenaMapConfig,
) -> tuple[Point2D, ...]:
    if len(points) <= 2:
        return points
    result: list[Point2D] = [points[0]]
    idx = 0
    while idx < len(points) - 1:
        nxt = idx + 1
        for probe in range(len(points) - 1, idx + 1, -1):
            if is_segment_clear(
                points[idx],
                points[probe],
                obstacles,
                allow_zone_notch=allow_zone_notch,
                config=config,
            ):
                nxt = probe
                break
        result.append(points[nxt])
        idx = nxt
    return tuple(result)


def _xy_to_cell(xy: Point2D, cell_m: float, *, bounds: tuple[int, int]) -> GridCell:
    return (
        int(clamp(math.floor(xy[0] / cell_m), 0, bounds[0] - 1)),
        int(clamp(math.floor(xy[1] / cell_m), 0, bounds[1] - 1)),
    )


def _cell_center(cell: GridCell, cell_m: float) -> Point2D:
    return ((cell[0] + 0.5) * cell_m, (cell[1] + 0.5) * cell_m)


def _octile_h(cell_a: GridCell, cell_b: GridCell, cell_m: float) -> float:
    dx, dy = abs(cell_a[0] - cell_b[0]), abs(cell_a[1] - cell_b[1])
    return cell_m * (max(dx, dy) + (DIAG_COST - 1.0) * min(dx, dy))


def _reconstruct_cells(came_from: dict[GridCell, GridCell], cur: GridCell) -> list[GridCell]:
    cells = [cur]
    while cur in came_from:
        cur = came_from[cur]
        cells.append(cur)
    cells.reverse()
    return cells


def _point_inside_obstacle(
    xy: Point2D,
    obstacles: tuple[CircularObstacle, ...],
    *,
    extra_m: float = 0.0,
) -> bool:
    return any(math.hypot(xy[0] - o.x_m, xy[1] - o.y_m) < o.radius_m + extra_m for o in obstacles)


def _point_near_polyline(xy: Point2D, path: tuple[Point2D, ...], radius_m: float) -> bool:
    if len(path) < 2 or radius_m <= 0.0:
        return False
    return any(
        distance_point_to_segment(xy, path[i - 1], path[i]) < radius_m
        for i in range(1, len(path))
    )


def _touches_peer_corridor(
    seg_a: Point2D,
    seg_b: Point2D,
    *,
    peer_path: tuple[Point2D, ...],
    radius_m: float,
) -> bool:
    if len(peer_path) < 2 or radius_m <= 0.0:
        return False
    steps = max(2, math.ceil(math.hypot(seg_b[0] - seg_a[0], seg_b[1] - seg_a[1]) / radius_m))
    for idx in range(steps + 1):
        frac = idx / steps
        xy = (seg_a[0] + frac * (seg_b[0] - seg_a[0]), seg_a[1] + frac * (seg_b[1] - seg_a[1]))
        if _point_near_polyline(xy, peer_path, radius_m):
            return True
    return False
