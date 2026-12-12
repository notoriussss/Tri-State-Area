"""Unit tests for fleet_v3_core.zone_client."""

from fleet_v3_core.constants import CubeColor
from fleet_v3_core.types import CubeObservation
from fleet_v3_core.zone_client import (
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
