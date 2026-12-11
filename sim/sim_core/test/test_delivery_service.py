"""Tests explicit simulated Perry service assumptions, not real arm behavior."""

from fleet_core.constants import CubeColor
from sim_core.arena_sim import ArenaSimulator, SimCube
from sim_core.delivery_service import DeliveryService


def test_should_close_gate_then_remove_only_confirmed_delivery_after_delay() -> None:
    arena = ArenaSimulator(
        {}, [SimCube(1, CubeColor.BLUE, 1.17, 0.35), SimCube(2, CubeColor.YELLOW, 0.5, 0.2)]
    )
    service = DeliveryService(delay_s=2.0)
    assert not service.schedule(1, now_s=1.0, verified_exit=False)
    assert service.schedule(1, now_s=1.0, verified_exit=True)
    assert service.tick(arena, now_s=2.9) == ()
    assert service.gate_closed
    assert service.tick(arena, now_s=3.0) == (1,)
    assert not service.gate_closed
    assert [cube.cube_id for cube in arena.cubes] == [2]


def test_should_preserve_all_cubes_when_service_disabled() -> None:
    arena = ArenaSimulator({}, [SimCube(1, CubeColor.BLUE, 1.17, 0.35)])
    service = DeliveryService(delay_s=None)
    assert not service.schedule(1, now_s=1.0, verified_exit=True)
    assert service.tick(arena, now_s=100.0) == ()
    assert len(arena.cubes) == 1
