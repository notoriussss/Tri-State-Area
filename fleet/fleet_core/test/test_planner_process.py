"""Real Windows-spawn tests for isolated, bounded planning execution."""

import multiprocessing
import os
import threading
import time
from dataclasses import replace
from functools import partial
from queue import Empty
from types import SimpleNamespace

import pytest
from fleet_core.navigation import NavigationConfig
from fleet_core.planner_broker import (
    PlannerBroker,
    PlanningKind,
    PlanningScene,
    PlanningStatus,
    TransitQuery,
)
from fleet_core.planner_dispatcher import execute_planning_request
from fleet_core.planner_process import ExecutionStatus, ProcessPlanningExecutor
from fleet_core.types import Pose2D


def make_request():
    navigation = NavigationConfig()
    scene = PlanningScene(
        1, 1, navigation, "phineas", Pose2D(0.22, 0.5, 0), Pose2D(0.8, 0.4, 0),
        (), (), None, 0,
        query=TransitQuery((0.22, 0.5), (0.8, 0.4), (), navigation),
    )
    return PlannerBroker().submit(
        scene, kind=PlanningKind.TRANSIT, observed_at_s=0, now_s=0, deadline_s=1
    )


def wait_result(executor):
    until = time.monotonic() + 5.0
    while time.monotonic() < until:
        result = executor.poll()
        if result is not None:
            return result
        time.sleep(0.01)
    pytest.fail("Spawned planner did not complete")


def slow_dispatch(request):
    time.sleep(0.3)
    return execute_planning_request(request)


def dying_dispatch(request):
    os._exit(7)


def error_dispatch(request):
    raise RuntimeError("Injected worker failure")


def test_should_spawn_only_explicitly_and_match_pure_dispatch() -> None:
    executor = ProcessPlanningExecutor()
    request = make_request()
    assert not executor.is_alive
    assert not executor.submit(request)
    executor.start()
    try:
        assert executor.submit(request)
        assert not executor.submit(request)
        outcome = wait_result(executor)
        assert outcome.status is ExecutionStatus.RESULT
        assert outcome.result == execute_planning_request(request)
    finally:
        assert executor.close(timeout_s=1.0)


def test_should_not_block_control_or_resurrect_cancelled_result() -> None:
    executor = ProcessPlanningExecutor(_handler=slow_dispatch)
    executor.start()
    try:
        request = make_request()
        assert executor.submit(request)
        executor.invalidate()
        for _ in range(100):
            assert executor.poll() is None
        assert executor.busy
        assert not executor.submit(replace(request, epoch=1, generation=2))
        outcome = wait_result(executor)
        assert outcome.status is ExecutionStatus.CANCELLED
        assert outcome.result.status is PlanningStatus.FAILED
        assert outcome.result.value is None
        assert not executor.submit(request)
        assert executor.submit(replace(request, epoch=1, generation=2))
    finally:
        assert executor.close(timeout_s=1.0)


@pytest.mark.parametrize("handler,status,error", [
    (dying_dispatch, ExecutionStatus.PROCESS_DIED, "PlanningProcessDied"),
    (error_dispatch, ExecutionStatus.RESULT, "RuntimeError"),
])
def test_should_distinguish_worker_failure_from_unreachable(handler, status, error) -> None:
    executor = ProcessPlanningExecutor(_handler=handler)
    executor.start()
    try:
        assert executor.submit(make_request())
        outcome = wait_result(executor)
        assert outcome.status is status
        assert outcome.result.status is PlanningStatus.FAILED
        assert outcome.result.error_type == error
    finally:
        assert executor.close(timeout_s=1.0)


def test_should_bound_shutdown_of_busy_worker() -> None:
    executor = ProcessPlanningExecutor(_handler=slow_dispatch)
    executor.start()
    assert executor.submit(make_request())
    started = time.monotonic()
    assert executor.close(timeout_s=0.2)
    assert time.monotonic() - started < 1.0
    assert not executor.is_alive
    assert not executor.submit(make_request())


def blocked_dispatch(request, *, entered, release):
    entered.set()
    release.wait(10.0)
    return execute_planning_request(request)


def test_should_acknowledge_cancel_only_after_actual_blocked_work_returns() -> None:
    context = multiprocessing.get_context("spawn")
    entered, release = context.Event(), context.Event()
    executor = ProcessPlanningExecutor(
        _handler=partial(blocked_dispatch, entered=entered, release=release)
    )
    broker = PlannerBroker()
    sample = make_request()
    request = broker.submit(
        sample.scene, kind=sample.kind, observed_at_s=0, now_s=0, deadline_s=1
    )
    assert broker.take(now_s=0) == request
    executor.start()
    try:
        assert executor.submit(request)
        assert entered.wait(3.0)
        broker.invalidate()
        executor.invalidate()
        assert executor.poll() is None
        assert executor.busy
        release.set()
        outcome = wait_result(executor)
        assert outcome.status is ExecutionStatus.CANCELLED
        assert not broker.complete(outcome.result)
        newer = broker.submit(
            sample.scene, kind=sample.kind, observed_at_s=0, now_s=0, deadline_s=1
        )
        assert broker.take(now_s=0) == newer
        assert executor.submit(newer)
    finally:
        release.set()
        assert executor.close(timeout_s=1.0)


def test_should_not_read_partial_pipe_message_on_control_side() -> None:
    executor = ProcessPlanningExecutor()
    entered, release = threading.Event(), threading.Event()

    class PartialPipe:
        def get(self, **kwargs):
            entered.set()
            release.wait(2.0)
            raise Empty

    executor._results = PartialPipe()
    executor._process = SimpleNamespace(is_alive=lambda: True)
    executor._active = make_request()
    executor._start_reader()
    try:
        assert entered.wait(1.0)
        assert executor.poll() is None
        assert executor.busy
    finally:
        executor._reader_stop.set()
        release.set()
        executor._reader.join(1.0)
    assert not executor._reader.is_alive()
