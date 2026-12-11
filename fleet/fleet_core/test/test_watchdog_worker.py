"""ROS-free lifecycle tests for the isolated watchdog worker."""

import threading

from fleet_core.watchdog_worker import WatchdogWorker


def test_should_run_callback_independently_and_join_before_returning() -> None:
    called = threading.Event()

    def tick() -> float:
        called.set()
        return 0.05

    worker = WatchdogWorker(tick, on_error=lambda error: None)
    worker.start()
    assert called.wait(1.0)
    assert worker.close(timeout_s=1.0)
    assert not worker.is_alive


def test_should_report_blocked_callback_without_claiming_joined() -> None:
    entered = threading.Event()
    release = threading.Event()

    def tick() -> float:
        entered.set()
        release.wait(2.0)
        return 0.05

    worker = WatchdogWorker(tick, on_error=lambda error: None)
    worker.start()
    try:
        assert entered.wait(1.0)
        assert not worker.close(timeout_s=0.01)
        assert worker.is_alive
    finally:
        release.set()
        assert worker.close(timeout_s=1.0)


def test_should_retry_when_tick_and_error_reporter_both_fail() -> None:
    recovered = threading.Event()
    attempts = []

    def tick() -> float:
        attempts.append(True)
        if len(attempts) == 1:
            raise OSError("Injected tick failure")
        recovered.set()
        return 0.05

    def fail_reporter(error: Exception) -> None:
        raise RuntimeError("Injected error reporter failure")

    worker = WatchdogWorker(tick, on_error=fail_reporter)
    worker.start()
    try:
        assert recovered.wait(0.3)
    finally:
        assert worker.close(timeout_s=1.0)
