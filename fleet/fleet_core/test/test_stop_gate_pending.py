"""Deferred mode requests must not authorize commands before owner validation."""
import pytest
from fleet_core.stop_gate import StopGate


def test_pending_mode_stays_latched_until_matching_owner_commit():
    gate = StopGate(on_stop=lambda: None, on_mode=lambda auto: 1, on_cmd=lambda *a: None)
    status = gate.mode(True, gate.status()['control_token'])
    assert status['stop_latched']
    assert status['mode_pending']
    with pytest.raises(PermissionError):
        gate.command(.1, 0, 0, token=status['control_token'])
    assert gate.complete_mode(1, lambda: True)
    assert not gate.status()['stop_latched']


def test_stop_discards_late_mode_commit_without_calling_it():
    gate = StopGate(on_stop=lambda: None, on_mode=lambda auto: 1, on_cmd=lambda *a: None)
    gate.mode(True, gate.status()['control_token'])
    gate.stop()
    calls = []
    assert not gate.complete_mode(1, lambda: calls.append('unsafe') or True)
    assert not calls
    assert gate.status()['stop_latched']


def test_rejected_owner_commit_is_consumed_and_cannot_retry():
    gate = StopGate(on_stop=lambda: None, on_mode=lambda auto: 3, on_cmd=lambda *a: None)
    gate.mode(True, gate.status()['control_token'])
    assert not gate.complete_mode(3, lambda: False)
    assert not gate.complete_mode(3, lambda: True)
    assert gate.status()['stop_latched']
