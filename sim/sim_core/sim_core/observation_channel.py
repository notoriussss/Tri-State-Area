"""Explicit synthetic capture latency with local receipt-clock semantics."""

import math
import random
from collections import deque
from dataclasses import replace

from fleet_core.types import VirtualSensorsSnapshot, WorldSnapshot

Frame = tuple[WorldSnapshot, VirtualSensorsSnapshot]
DEADLINE_ROUNDOFF_S = 1e-12


class ObservationChannel:
    """Delays captured geometry; does not invent a source timestamp absent from contract."""

    def __init__(
        self,
        *,
        latency_s: float = 0.0,
        position_noise_m: float = 0.0,
        heading_noise_rad: float = 0.0,
        seed: int = 0,
    ) -> None:
        """Creates a nonnegative latency queue with bounded time-based retention."""
        if not all(
            math.isfinite(value) and value >= 0
            for value in (
                latency_s,
                position_noise_m,
                heading_noise_rad,
            )
        ):
            raise ValueError("Latency must be nonnegative")
        self.latency_s = latency_s
        self.position_noise_m = position_noise_m
        self.heading_noise_rad = heading_noise_rad
        self._rng = random.Random(seed)
        self._pending: deque[tuple[float, Frame]] = deque()

    def deliver(
        self,
        frame: Frame,
        *,
        now_s: float,
        hidden_robot: str = "",
    ) -> Frame | None:
        """Returns latest due capture with local receipt time, optionally hiding one marker."""
        self._pending.append((now_s + self.latency_s, self._noisy_frame(frame)))
        latest = None
        while self._pending and self._pending[0][0] <= now_s + DEADLINE_ROUNDOFF_S:
            _, latest = self._pending.popleft()
        if latest is None:
            return None
        world, sensors = latest
        return (
            replace(
                world,
                received_at_s=now_s,
                robots=tuple(r for r in world.robots if r.name != hidden_robot),
            ),
            replace(
                sensors,
                received_at_s=now_s,
                per_robot={k: v for k, v in sensors.per_robot.items() if k != hidden_robot},
            ),
        )

    def _noisy_frame(self, frame: Frame) -> Frame:
        world, sensors = frame
        robots = []
        cubes = []
        for robot in world.robots:
            dx_m, dy_m = self._position_offset()
            robots.append(
                replace(
                    robot,
                    x_m=robot.x_m + dx_m,
                    y_m=robot.y_m + dy_m,
                    theta_rad=robot.theta_rad
                    + self._rng.uniform(
                        -self.heading_noise_rad,
                        self.heading_noise_rad,
                    ),
                )
            )
        for cube in world.cubes:
            dx_m, dy_m = self._position_offset()
            cubes.append(replace(cube, x_m=cube.x_m + dx_m, y_m=cube.y_m + dy_m))
        return replace(world, robots=tuple(robots), cubes=tuple(cubes)), sensors

    def _position_offset(self) -> tuple[float, float]:
        radius_m = self.position_noise_m * math.sqrt(self._rng.random())
        angle_rad = self._rng.uniform(0.0, math.tau)
        return radius_m * math.cos(angle_rad), radius_m * math.sin(angle_rad)
