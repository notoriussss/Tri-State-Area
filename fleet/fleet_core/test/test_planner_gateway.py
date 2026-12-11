"""Fake executor tests for control-owned nonblocking planning lifecycle."""

from dataclasses import replace

import pytest
from fleet_core.navigation import NavigationConfig
from fleet_core.planner_broker import (
    PlanningKind,
    PlanningResult,
    PlanningScene,
    PlanningStatus,
    TransitQuery,
)
from fleet_core.planner_gateway import PlanningGateway
from fleet_core.planner_process import ExecutionOutcome, ExecutionStatus
from fleet_core.types import Pose2D


class FakeExecutor:
    def __init__(self):
        self.requests = []
        self.outcome = None
        self.accept = True
        self.cancellations = 0
        self.invalidations = 0

    def submit(self, request):
        self.requests.append(request)
        return self.accept

    def poll(self):
        outcome, self.outcome = self.outcome, None
        return outcome

    def cancel(self):
        self.cancellations += 1

    def invalidate(self):
        self.invalidations += 1


def scene():
    nav = NavigationConfig()
    query = TransitQuery((0.2, 0.5), (0.8, 0.4), (), nav)
    return PlanningScene(
        1, 1, nav, "phineas", Pose2D(0.2, 0.5, 0), Pose2D(0.8, 0.4, 0), (), (), 1, 0, query=query
    )


def request(gateway, value=None):
    return gateway.request(
        value or scene(),
        kind=PlanningKind.TRANSIT,
        observed_at_s=0,
        now_s=0,
        deadline_s=1,
        max_age_s=0.5,
    )


def complete(executor, status=ExecutionStatus.RESULT):
    req = executor.requests[-1]
    result = (
        PlanningResult(req, PlanningStatus.FEASIBLE, ((0.8, 0.4),))
        if status == ExecutionStatus.RESULT
        else PlanningResult(req, PlanningStatus.FAILED, None, "PlanningProcessDied")
    )
    executor.outcome = ExecutionOutcome(status, result)


def test_should_hold_pending_without_restarting_frozen_request_clock() -> None:
    executor = FakeExecutor()
    gateway = PlanningGateway(executor)
    assert request(gateway).status == PlanningStatus.PENDING
    for now in (0.05, 0.1, 0.15):
        assert gateway.poll(scene(), now_s=now, max_age_s=0.5).status == PlanningStatus.PENDING
    assert len(executor.requests) == 1
    assert executor.requests[0].requested_at_s == 0
    complete(executor)
    assert gateway.poll(scene(), now_s=0.2, max_age_s=0.5).status == PlanningStatus.FEASIBLE


def test_should_release_broker_ownership_when_executor_rejects_submission() -> None:
    executor = FakeExecutor()
    executor.accept = False
    gateway = PlanningGateway(executor)
    assert request(gateway).status == PlanningStatus.FAILED
    executor.accept = True
    assert request(gateway).status == PlanningStatus.PENDING
    assert len(executor.requests) == 2
    complete(executor)
    assert gateway.poll(scene(), now_s=0.1, max_age_s=0.5).status == PlanningStatus.FEASIBLE


def test_should_keep_latest_pending_until_old_work_really_completes() -> None:
    executor = FakeExecutor()
    gateway = PlanningGateway(executor)
    request(gateway)
    changed = replace(scene(), revision=2)
    assert request(gateway, changed).status == PlanningStatus.PENDING
    assert len(executor.requests) == 1
    complete(executor)
    assert gateway.poll(changed, now_s=0.1, max_age_s=0.5).status == PlanningStatus.PENDING
    assert len(executor.requests) == 2
    assert executor.requests[-1].scene == changed


def test_should_reject_late_success_after_stop_invalidation() -> None:
    executor = FakeExecutor()
    gateway = PlanningGateway(executor)
    request(gateway)
    gateway.invalidate()
    complete(executor)
    assert gateway.poll(scene(), now_s=0.1, max_age_s=0.5).status == PlanningStatus.CANCELLED
    assert executor.invalidations == 1


def test_should_surface_process_death_as_failure_not_unreachable() -> None:
    executor = FakeExecutor()
    gateway = PlanningGateway(executor)
    request(gateway)
    complete(executor, ExecutionStatus.PROCESS_DIED)
    outcome = gateway.poll(scene(), now_s=0.1, max_age_s=0.5)
    assert outcome.status == PlanningStatus.FAILED
    assert outcome.execution_status == ExecutionStatus.PROCESS_DIED


def test_should_cancel_stale_result_without_publishing_a_plan() -> None:
    executor = FakeExecutor()
    gateway = PlanningGateway(executor)
    request(gateway)
    complete(executor)
    outcome = gateway.poll(scene(), now_s=0.6, max_age_s=0.5)
    assert outcome.status == PlanningStatus.STALE
    assert outcome.result is None


def test_should_preserve_running_ownership_if_new_request_validation_raises() -> None:
    executor = FakeExecutor()
    gateway = PlanningGateway(executor)
    request(gateway)
    with pytest.raises(ValueError):
        gateway.request(
            scene(),
            kind=PlanningKind.TRANSIT,
            observed_at_s=0,
            now_s=0.1,
            deadline_s=0.05,
            max_age_s=0.5,
        )
    assert len(executor.requests) == 1
    complete(executor)
    assert gateway.poll(scene(), now_s=0.2, max_age_s=0.5).status == PlanningStatus.FEASIBLE


def test_should_hold_timeout_until_late_acknowledgement_then_allow_new_intent() -> None:
    executor = FakeExecutor()
    gateway = PlanningGateway(executor)
    request(gateway)
    assert gateway.poll(scene(), now_s=1.1, max_age_s=2).status == PlanningStatus.TIMED_OUT
    assert executor.cancellations > 0
    complete(executor)
    assert gateway.poll(scene(), now_s=1.2, max_age_s=2).status == PlanningStatus.TIMED_OUT
    outcome = gateway.request(
        scene(),
        kind=PlanningKind.TRANSIT,
        observed_at_s=1.2,
        now_s=1.2,
        deadline_s=2,
        max_age_s=0.5,
    )
    assert outcome.status == PlanningStatus.PENDING
    assert len(executor.requests) == 2
