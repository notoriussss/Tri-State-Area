"""Explicit bounded mock delivery-zone service; never represents a verified real arm."""

from sim_core.arena_sim import ArenaSimulator


class DeliveryService:
    """Keeps no-removal default or removes verified cargo after a declared service delay."""

    def __init__(self, *, delay_s: float | None = None) -> None:
        """Creates a disabled service unless a nonnegative delay is specified."""
        if delay_s is not None and delay_s < 0:
            raise ValueError("Service delay must be nonnegative")
        self.delay_s = delay_s
        self._pending: dict[int, float] = {}

    @property
    def gate_closed(self) -> bool:
        """Returns whether any verified delivery is still being serviced."""
        return bool(self._pending)

    def schedule(self, cube_id: int, *, now_s: float, verified_exit: bool) -> bool:
        """Schedules only independently verified cargo after accepted chassis exit."""
        if self.delay_s is None or not verified_exit or cube_id in self._pending:
            return False
        self._pending[cube_id] = now_s + self.delay_s
        return True

    def tick(self, arena: ArenaSimulator, *, now_s: float) -> tuple[int, ...]:
        """Removes only the scheduled identities whose explicit delay has elapsed."""
        due = tuple(cube_id for cube_id, deadline in self._pending.items() if now_s >= deadline)
        arena.cubes = [cube for cube in arena.cubes if cube.cube_id not in due]
        for cube_id in due:
            del self._pending[cube_id]
        return due
