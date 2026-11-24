"""Unit tests for the pure PerrySimulator state machine and zone arbiter."""

import pytest
from overhead_core.constants import (
    NO_ZONE_OCCUPANT,
    PERRY_ROBOT_NAME,
    PERRY_SIM_DROP_S,
    PERRY_SIM_EVENT_LOG_MAXLEN,
    PERRY_SIM_LEASE_S,
    PERRY_SIM_PICK_S,
    PERRY_SIM_QUEUE_TTL_S,
    CubeColor,
    PerryEventKind,
    PerrySimMode,
    PerryState,
    RobotName,
)
from overhead_core.perry_sim import (
    PerrySimConfig,
    PerrySimulator,
)


@pytest.mark.parametrize(
    ("state", "parked_ok", "expected"),
    [
        (PerryState.FREE, True, NO_ZONE_OCCUPANT),
        (PerryState.FREE, False, PERRY_ROBOT_NAME),
        (PerryState.STOP, True, PERRY_ROBOT_NAME),
        (PerryState.SCANNING, True, PERRY_ROBOT_NAME),
        (PerryState.PICKING, True, PERRY_ROBOT_NAME),
        (PerryState.DROPPING, True, PERRY_ROBOT_NAME),
        (PerryState.BLOCKED, True, PERRY_ROBOT_NAME),
    ],
)
def test_should_return_expected_occupant_msg_when_in_non_receiving_state(
    state: PerryState,
    parked_ok: bool,
    expected: str,
) -> None:
    sim = PerrySimulator(
        initial_state=state,
        parked_ok=parked_ok,
    )

    occupant = sim.occupant_msg(10.0)

    assert occupant == expected


def test_should_return_holder_in_occupant_msg_when_receiving() -> None:
    sim = PerrySimulator()
    sim.request_zone(
        RobotName.PHINEAS.value,
        10.0,
    )

    occupant = sim.occupant_msg(10.5)

    assert occupant == RobotName.PHINEAS.value


def test_should_grant_renew_and_deny_other_robot_when_zone_is_held() -> None:
    sim = PerrySimulator()

    granted_1, holder_1, lease_1 = sim.request_zone(
        RobotName.PHINEAS.value,
        10.0,
    )
    granted_2, holder_2, lease_2 = sim.request_zone(
        RobotName.FERB.value,
        15.0,
    )
    granted_renew, holder_renew, lease_renew = sim.request_zone(
        RobotName.PHINEAS.value,
        20.0,
    )

    assert (granted_1, holder_1, lease_1) == (
        True,
        RobotName.PHINEAS.value,
        PERRY_SIM_LEASE_S,
    )
    assert granted_2 is False
    assert holder_2 == RobotName.PHINEAS.value
    assert lease_2 == pytest.approx(PERRY_SIM_LEASE_S - 5.0)
    assert (granted_renew, holder_renew, lease_renew) == (
        True,
        RobotName.PHINEAS.value,
        PERRY_SIM_LEASE_S,
    )


def test_should_enforce_fifo_queue_with_ttl_when_robots_contend() -> None:
    sim = PerrySimulator()
    sim.request_zone(
        RobotName.PHINEAS.value,
        0.0,
    )
    sim.request_zone(
        RobotName.FERB.value,
        1.0,
    )
    sim.release_zone(
        RobotName.PHINEAS.value,
        False,
        "",
        now_s=2.0,
    )

    denied_phineas, holder_p, _ = sim.request_zone(
        RobotName.PHINEAS.value,
        2.5,
    )
    granted_ferb, holder_f, _ = sim.request_zone(
        RobotName.FERB.value,
        3.0,
    )

    assert denied_phineas is False
    assert holder_p == PERRY_ROBOT_NAME
    assert granted_ferb is True
    assert holder_f == RobotName.FERB.value


def test_should_drop_expired_waiter_from_queue_when_ttl_elapses() -> None:
    sim = PerrySimulator()
    sim.request_zone(
        RobotName.PHINEAS.value,
        0.0,
    )
    sim.request_zone(
        RobotName.FERB.value,
        1.0,
    )
    sim.release_zone(
        RobotName.PHINEAS.value,
        False,
        "",
        now_s=2.0,
    )

    after_ttl_s = 1.0 + PERRY_SIM_QUEUE_TTL_S + 0.1
    granted, holder, _ = sim.request_zone(
        RobotName.PHINEAS.value,
        after_ttl_s,
    )

    assert granted is True
    assert holder == RobotName.PHINEAS.value


def test_should_expire_lease_and_return_to_free_when_lease_elapses() -> None:
    sim = PerrySimulator()
    sim.request_zone(
        RobotName.PHINEAS.value,
        10.0,
    )

    occupant_before = sim.occupant_msg(10.0 + PERRY_SIM_LEASE_S - 0.1)
    occupant_at_expiry = sim.occupant_msg(10.0 + PERRY_SIM_LEASE_S)

    assert occupant_before == RobotName.PHINEAS.value
    assert occupant_at_expiry == NO_ZONE_OCCUPANT
    assert sim.state == PerryState.FREE
    assert sim.holder == NO_ZONE_OCCUPANT
    assert sim.events[-1].kind == PerryEventKind.LEASE_EXPIRED


def test_should_close_gate_and_deny_request_when_zone_is_full_or_stopped() -> None:
    sim = PerrySimulator()

    sim.set_zone_cubes(
        2,
        1.0,
    )
    granted_full, _, _ = sim.request_zone(
        RobotName.PHINEAS.value,
        2.0,
    )

    assert sim.gate_closed is True
    assert granted_full is False

    sim.set_zone_cubes(
        0,
        3.0,
    )
    assert sim.gate_closed is False

    sim.set_state(
        PerryState.BLOCKED,
        4.0,
    )
    assert sim.gate_closed is True

    sim.set_state(
        PerryState.STOP,
        5.0,
    )
    assert sim.gate_closed is True


def test_should_run_full_auto_pick_drop_cycle_when_released_with_delivery() -> None:
    sim = PerrySimulator()
    sim.set_zone_cubes(
        1,
        0.0,
    )
    sim.request_zone(
        RobotName.PHINEAS.value,
        10.0,
    )

    ok, total = sim.release_zone(
        RobotName.PHINEAS.value,
        True,
        CubeColor.BLUE.value,
        now_s=12.0,
    )

    assert ok is True
    assert total == 1
    assert sim.state == PerryState.PICKING
    assert sim.carrying is False
    assert sim.occupant_msg(12.0) == PERRY_ROBOT_NAME

    pick_end_s = 12.0 + PERRY_SIM_PICK_S
    assert sim.occupant_msg(pick_end_s - 0.1) == PERRY_ROBOT_NAME
    assert sim.state == PerryState.PICKING

    assert sim.occupant_msg(pick_end_s) == PERRY_ROBOT_NAME
    assert sim.state == PerryState.DROPPING
    assert sim.carrying is True

    drop_end_s = pick_end_s + PERRY_SIM_DROP_S
    assert sim.occupant_msg(drop_end_s - 0.1) == PERRY_ROBOT_NAME
    assert sim.state == PerryState.DROPPING

    assert sim.occupant_msg(drop_end_s) == NO_ZONE_OCCUPANT
    assert sim.state == PerryState.FREE
    assert sim.carrying is False
    assert sim.zone_cubes == 0
    assert sim.delivered_by_color == {
        CubeColor.BLUE.value: 1,
        CubeColor.YELLOW.value: 0,
        CubeColor.RED.value: 0,
    }


def test_should_return_immediately_to_free_when_released_without_delivery() -> None:
    sim = PerrySimulator()
    sim.request_zone(
        RobotName.FERB.value,
        1.0,
    )

    ok, total = sim.release_zone(
        RobotName.FERB.value,
        False,
        "",
        now_s=2.0,
    )

    assert ok is True
    assert total == 0
    assert sim.state == PerryState.FREE
    assert sim.occupant_msg(2.0) == NO_ZONE_OCCUPANT


def test_should_reject_release_when_called_by_non_holder() -> None:
    sim = PerrySimulator()
    sim.request_zone(
        RobotName.PHINEAS.value,
        1.0,
    )

    ok, total = sim.release_zone(
        RobotName.FERB.value,
        True,
        CubeColor.RED.value,
        now_s=2.0,
    )

    assert ok is False
    assert total == 0
    assert sim.state == PerryState.RECEIVING
    assert sim.holder == RobotName.PHINEAS.value


def test_should_only_change_state_explicitly_when_in_manual_mode() -> None:
    sim = PerrySimulator(mode=PerrySimMode.MANUAL)

    granted, holder, _ = sim.request_zone(
        RobotName.PHINEAS.value,
        1.0,
    )
    assert granted is False
    assert holder == PERRY_ROBOT_NAME
    assert sim.state == PerryState.FREE

    sim.force_grant(
        RobotName.PHINEAS.value,
        2.0,
    )
    assert sim.state == PerryState.RECEIVING
    assert sim.holder == RobotName.PHINEAS.value
    assert sim.occupant_msg(2.0) == RobotName.PHINEAS.value

    ok_rel, _ = sim.release_zone(
        RobotName.PHINEAS.value,
        True,
        CubeColor.YELLOW.value,
        now_s=3.0,
    )
    assert ok_rel is False
    assert sim.state == PerryState.RECEIVING

    assert sim.occupant_msg(100.0) == RobotName.PHINEAS.value
    assert sim.state == PerryState.RECEIVING

    sim.force_release(101.0)
    assert sim.state == PerryState.FREE
    assert sim.holder == NO_ZONE_OCCUPANT

    sim.set_state(
        PerryState.PICKING,
        102.0,
    )
    assert sim.occupant_msg(200.0) == PERRY_ROBOT_NAME
    assert sim.state == PerryState.PICKING

    total_after_add = sim.add_delivery(
        CubeColor.RED,
        201.0,
    )
    assert total_after_add == 1
    assert sim.delivered_by_color[CubeColor.RED.value] == 1


def test_should_bound_event_log_to_configured_maxlen_when_many_events_occur() -> None:
    sim = PerrySimulator(
        config=PerrySimConfig(event_log_maxlen=PERRY_SIM_EVENT_LOG_MAXLEN),
    )

    for step in range(PERRY_SIM_EVENT_LOG_MAXLEN + 25):
        sim.add_delivery(
            CubeColor.BLUE,
            float(step),
        )

    assert len(sim.events) == PERRY_SIM_EVENT_LOG_MAXLEN
    assert sim.events[0].timestamp == pytest.approx(25.0)
    assert sim.events[-1].timestamp == pytest.approx(float(PERRY_SIM_EVENT_LOG_MAXLEN + 24))
    assert sim.delivered_total == PERRY_SIM_EVENT_LOG_MAXLEN + 25


def test_should_raise_value_error_when_manual_inputs_are_invalid() -> None:
    sim = PerrySimulator()

    with pytest.raises(ValueError):
        sim.set_zone_cubes(
            -1,
            0.0,
        )

    with pytest.raises(ValueError):
        sim.add_delivery(
            "green",
            0.0,
        )

    with pytest.raises(ValueError):
        sim.force_grant(
            "   ",
            0.0,
        )
