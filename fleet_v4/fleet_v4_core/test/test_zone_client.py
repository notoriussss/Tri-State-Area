"""Unit tests for fleet_v4_core.zone_client."""

from fleet_v4_core.constants import CubeColor
from fleet_v4_core.types import CubeObservation
from fleet_v4_core.zone_client import (
    ZoneClient,
    ZoneHeartbeat,
    is_call_expired,
    select_free_delivery_slot,
)


def test_should_select_nearest_center_slot_and_skip_occupied_slots() -> None:
    empty_slot = select_free_delivery_slot(())
    occupied_center = (
        CubeObservation(1, CubeColor.YELLOW, 1.205, 0.355, 1.0),
    )
    next_slot = select_free_delivery_slot(occupied_center)

    assert empty_slot == (1.205, 0.355)
    assert next_slot is not None
    assert next_slot != (1.205, 0.355)


def test_should_manage_lease_grant_renewal_and_release_cleanly() -> None:
    hb = ZoneHeartbeat(timeout_s=2.0)
    zc = ZoneClient("ferb", renew_period_s=20.0, request_retry_period_s=1.0)
    hb.beat(1.0)
    zc.update(want=True)

    assert zc.should_request(1.0) is True
    zc.note_requested(1.0)
    assert zc.should_request(1.5) is False
    assert zc.should_request(2.1) is True

    zc.update(occupant="ferb")
    assert zc.is_granted(hb, 2.2) is True
    zc.request_release(CubeColor.YELLOW)
    assert zc.should_release() is True
    delivered, color = zc.pop_release()
    assert delivered is True
    assert color == "yellow"
    assert is_call_expired(1.0, 4.1, timeout_s=3.0) is True


def test_should_ignore_stale_own_occupant_echo_after_release_is_acknowledged() -> None:
    zc = ZoneClient("ferb")
    zc.update(want=True)
    zc.accept_grant()
    zc.request_release(CubeColor.YELLOW)
    zc.pop_release()

    zc.acknowledge_release()
    zc.update(occupant="ferb")

    assert zc.holds_zone is False
    assert zc.should_release() is False


def test_should_trust_own_occupant_again_after_occupant_changes() -> None:
    zc = ZoneClient("ferb")
    zc.accept_grant()
    zc.acknowledge_release()

    zc.update(occupant="perry")
    zc.update(occupant="ferb")

    assert zc.holds_zone is True


def test_should_hold_zone_when_new_request_is_granted_after_release() -> None:
    zc = ZoneClient("ferb")
    zc.accept_grant()
    zc.acknowledge_release()

    zc.accept_grant()

    assert zc.holds_zone is True
