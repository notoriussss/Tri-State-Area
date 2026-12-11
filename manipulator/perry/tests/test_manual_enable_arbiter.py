"""Atomic manual-enable transitions must not steal collector or arm ownership."""

import sys
import threading
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from zone_arbiter import PerryState, ZoneArbiter  # noqa: E402


def test_begin_and_collector_grant_are_mutually_exclusive() -> None:
    """A simultaneous request and verification cannot both acquire permission."""
    for _ in range(30):
        arbiter = ZoneArbiter(initial_state=PerryState.FREE)
        arbiter.set_parked_ok(True)
        barrier = threading.Barrier(2)
        results = {}

        def request(
            barrier: threading.Barrier = barrier,
            results: dict[str, bool] = results,
            arbiter: ZoneArbiter = arbiter,
        ) -> None:
            barrier.wait()
            results["grant"] = arbiter.request_zone("ferb")[0]

        worker = threading.Thread(target=request)
        worker.start()
        barrier.wait()
        token = arbiter.begin_manual_enable()
        worker.join(1.0)
        assert not worker.is_alive()
        assert not (results["grant"] and token is not None)
        if results["grant"]:
            assert arbiter.holder == "ferb"
            assert arbiter.state is PerryState.RECEIVING
        else:
            assert token is not None
            assert arbiter.state is PerryState.STOP


def test_completion_cannot_overwrite_intervening_arm_state() -> None:
    """Even a later STOP error revokes the prior verification token."""
    arbiter = ZoneArbiter()
    token = arbiter.begin_manual_enable()
    arbiter.set_state(PerryState.SCANNING)
    arbiter.set_state(PerryState.STOP)
    assert not arbiter.finish_manual_enable(token)
    assert arbiter.state is PerryState.STOP
