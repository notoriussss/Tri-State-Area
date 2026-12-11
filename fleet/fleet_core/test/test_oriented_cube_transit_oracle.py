"""Independent exact convex sweep oracle for reserved, fixed-yaw translations."""

import math
import random

from fleet_core.constants import CubeColor
from fleet_core.oriented_cube_transit import is_fixed_yaw_cube_edge_clear
from fleet_core.types import CubeObservation, Pose2D

CHASSIS_HALF_LENGTH = 0.093
CHASSIS_HALF_WIDTH = 0.0805
CUBE_HALF_SIDE = 0.0125
RESERVE = 0.03


def cross(a, b, c):
    return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])


def hull(points):
    ordered = sorted(set(points))
    lower, upper = [], []
    for point in ordered:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], point) <= 0:
            lower.pop()
        lower.append(point)
    for point in reversed(ordered):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], point) <= 0:
            upper.pop()
        upper.append(point)
    return lower[:-1] + upper[:-1]


def point_edge_distance(point, a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    t = max(0.0, min(1.0, ((point[0] - a[0]) * dx + (point[1] - a[1]) * dy)
                     / (dx * dx + dy * dy)))
    return math.hypot(point[0] - a[0] - t * dx, point[1] - a[1] - t * dy)


def polygon_distance(a, b):
    edges_a = list(zip(a, a[1:] + a[:1], strict=True))
    edges_b = list(zip(b, b[1:] + b[:1], strict=True))
    separated = False
    for first, second in edges_a + edges_b:
        axis = (second[1] - first[1], first[0] - second[0])
        pa = [x * axis[0] + y * axis[1] for x, y in a]
        pb = [x * axis[0] + y * axis[1] for x, y in b]
        separated |= max(pa) < min(pb) or max(pb) < min(pa)
    if not separated:
        return 0.0
    return min(
        [point_edge_distance(p, x, y) for p in a for x, y in edges_b]
        + [point_edge_distance(p, x, y) for p in b for x, y in edges_a]
    )


def swept_body(start, goal):
    c, s = math.cos(start.theta_rad), math.sin(start.theta_rad)
    return hull([
        (pose.x_m + c * x - s * y, pose.y_m + s * x + c * y)
        for pose in (start, goal)
        for x in (-CHASSIS_HALF_LENGTH, CHASSIS_HALF_LENGTH)
        for y in (-CHASSIS_HALF_WIDTH, CHASSIS_HALF_WIDTH)
    ])


def test_should_keep_all_accepted_continuous_sweeps_clear_in_seeded_oracle() -> None:
    rng = random.Random(1984)
    accepted = 0
    for _ in range(300):
        theta = rng.uniform(-math.pi, math.pi)
        start = Pose2D(rng.uniform(0.2, 0.95), rng.uniform(0.18, 0.52), theta)
        goal = Pose2D(rng.uniform(0.2, 0.95), rng.uniform(0.18, 0.52), theta)
        cubes = tuple(
            CubeObservation(i, CubeColor.BLUE, rng.uniform(0.1, 1.05), rng.uniform(0.1, 0.6), 1)
            for i in range(3)
        )
        if not is_fixed_yaw_cube_edge_clear(start, goal, cubes=cubes):
            continue
        accepted += 1
        body = swept_body(start, goal)
        assert all(RESERVE <= x <= 1.165 - RESERVE for x, _ in body)
        assert all(RESERVE <= y <= 0.7 - RESERVE for _, y in body)
        for cube in cubes:
            square = hull([
                (cube.x_m + dx, cube.y_m + dy)
                for dx in (-CUBE_HALF_SIDE, CUBE_HALF_SIDE)
                for dy in (-CUBE_HALF_SIDE, CUBE_HALF_SIDE)
            ])
            assert polygon_distance(body, square) >= RESERVE - 1e-12
    assert accepted >= 10
