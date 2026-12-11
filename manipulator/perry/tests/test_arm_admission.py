"""Arm-session admission must precede asynchronous callback execution."""
import sys
import threading
from pathlib import Path
from unittest.mock import MagicMock

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
import audit_web  # noqa: E402
from audit_web import S  # noqa: E402
from zone_arbiter import PerryState  # noqa: E402

from .test_audit_web import MockHTTPHandler  # noqa: E402
from .test_manual_zone_clearance import state as _state_fixture  # noqa: E402

state = _state_fixture
WAIT_S = 3.0


def test_start_cannot_open_arm_while_manual_parking_is_active(state, monkeypatch):
    """Actual Start callback cannot acquire a second serial session."""
    entered, release = threading.Event(), threading.Event()

    def park(*args):
        entered.set()
        assert release.wait(WAIT_S)
        return True

    monkeypatch.setattr(audit_web, 'ensure_parked', park)
    monkeypatch.setattr(audit_web, 'sort_loop', lambda *args, **kwargs: None)
    manual = MockHTTPHandler('POST', '/enable_zone')
    worker = threading.Thread(target=manual.do_POST)
    worker.start()
    try:
        assert entered.wait(WAIT_S)
        start = MockHTTPHandler('POST', '/start', b'run')
        start.do_POST()
        assert start.responses == [409]
        assert state.call_count == 1
    finally:
        release.set()
        worker.join(WAIT_S)


def test_stop_revokes_success_but_keeps_admission_until_close(state, monkeypatch):
    """Operator Stop cannot expose the arm to a competing operation."""
    token = S.arbiter.begin_manual_enable()
    stop = MockHTTPHandler('POST', '/block_zone')
    stop.do_POST()
    assert not S.arbiter.finish_manual_enable(token)
    assert S.arbiter.begin_manual_enable() is None
    assert S.arbiter.begin_arm_cycle() is None
    S.arbiter.cancel_manual_enable(token)
    assert S.arbiter.begin_arm_cycle() is not None


def test_failed_thread_start_releases_reserved_operation(state, monkeypatch):
    """Scheduler failure cannot leak admission or open a serial device."""
    thread = MagicMock()
    thread.start.side_effect = RuntimeError('cannot start thread')
    monkeypatch.setattr(audit_web.threading, 'Thread', lambda **kwargs: thread)
    start = MockHTTPHandler('POST', '/start', b'run')
    start.do_POST()
    assert start.responses == [500]
    state.assert_not_called()
    assert S.arbiter.begin_manual_enable() is not None


def test_cycle_reservation_blocks_manual_and_peer_until_actual_end(state):
    """Even a premature FREE state does not grant a peer during arm access."""
    token = S.arbiter.begin_arm_cycle()
    assert token is not None
    assert S.arbiter.begin_manual_enable() is None
    S.arbiter.set_state(PerryState.FREE, parked_ok=True)
    assert not S.arbiter.request_zone('ferb')[0]
    S.arbiter.end_arm_operation(token)
    assert S.arbiter.request_zone('ferb')[0]


def test_automatic_cycle_blocks_enable_after_operator_stop_until_close(state, monkeypatch):
    """Actual automatic callback retains session ownership while cancellation drains."""
    entered, release = threading.Event(), threading.Event()

    def sort(*args, **kwargs):
        entered.set()
        assert release.wait(WAIT_S)

    monkeypatch.setattr(audit_web, 'sort_loop', sort)
    worker = threading.Thread(target=audit_web.run_cycle, args=('run',))
    worker.start()
    try:
        assert entered.wait(WAIT_S)
        stop = MockHTTPHandler('POST', '/block_zone')
        stop.do_POST()
        manual = MockHTTPHandler('POST', '/enable_zone')
        manual.do_POST()
        assert manual.responses == [400]
        assert state.call_count == 1
        assert S.arbiter.begin_manual_enable() is None
        assert S.arbiter.begin_arm_cycle() is None
        assert not S.arbiter.request_zone('ferb')[0]
    finally:
        release.set()
        worker.join(WAIT_S)
    state.return_value.close.assert_called_once()
    assert S.arbiter.begin_manual_enable() is not None


def test_stop_before_scheduled_cycle_runs_prevents_arm_open(state, monkeypatch):
    """A queued callback cannot erase Stop and arm after scheduling was revoked."""
    scheduled = {}

    def thread(**kwargs):
        scheduled.update(kwargs)
        return MagicMock()

    monkeypatch.setattr(audit_web.threading, 'Thread', thread)
    MockHTTPHandler('POST', '/start', b'run').do_POST()
    MockHTTPHandler('POST', '/stop').do_POST()
    scheduled['target'](*scheduled['args'])
    state.assert_not_called()
    assert S.stop.is_set()
    assert S.arbiter.begin_manual_enable() is not None
