"""Exercises generation invalidation without networking or hardware."""

import pytest
from fleet_core.stop_gate import StopGate


def make_gate():

    calls = []
    gate = StopGate(
        on_stop=lambda: calls.append("stop"),
        on_mode=calls.append,
        on_cmd=lambda *values: calls.append(values),
    )
    return gate, calls


def test_should_reject_queued_requests_when_stopped():
    gate, calls = make_gate()
    token = gate.mode(False, gate.status()["control_token"])["control_token"]
    gate.stop()
    with pytest.raises(PermissionError):
        gate.command(1, 0, 0, token=token)
    with pytest.raises(PermissionError):
        gate.mode(True, token)
    assert calls[-1] == "stop"
    assert gate.status()["stop_latched"]


def test_should_require_explicit_mode_when_status_is_refreshed():
    gate, _ = make_gate()
    token = gate.stop()["control_token"]
    with pytest.raises(PermissionError):
        gate.command(1, 0, 0, token=token)
    token = gate.mode(False, token)["control_token"]
    gate.command(1, 0, 0, token=token)


def test_should_remain_latched_when_zero_write_fails():

    def fail():
        raise OSError("Injected failure")

    gate = StopGate(on_stop=fail, on_mode=lambda _: None, on_cmd=lambda *args: None)
    with pytest.raises(OSError):
        gate.stop()
    assert gate.status()["stop_latched"]


def test_should_reject_rearm_when_token_is_missing():
    gate, _ = make_gate()
    with pytest.raises(PermissionError):
        gate.mode(True, None)
