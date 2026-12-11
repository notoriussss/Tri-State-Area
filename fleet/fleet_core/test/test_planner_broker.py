"""Contracts for a single-owner planner mailbox; no executor or FSM is involved."""

from dataclasses import FrozenInstanceError, replace

import pytest
from fleet_core.navigation import NavigationConfig
from fleet_core.planner_broker import (
    PlannerBroker,
    PlanningKind,
    PlanningResult,
    PlanningScene,
    PlanningStatus,
)
from fleet_core.types import Pose2D


def scene() -> PlanningScene:
    return PlanningScene(
        revision=1,
        config_revision=1,
        navigation=NavigationConfig(),
        robot_name="phineas",
        start=Pose2D(0.2, 0.5, 0),
        goal=Pose2D(0.8, 0.4, 0),
        cubes=(),
        robots=(),
        target_id=1,
        stage_index=0,
    )


def submit(broker: PlannerBroker, value: PlanningScene | None = None):
    return broker.submit(
        value or scene(), kind=PlanningKind.TRANSIT, observed_at_s=0, now_s=0, deadline_s=1
    )


def result(request, status=PlanningStatus.FEASIBLE):
    return PlanningResult(
        request, status, ((0.8, 0.4),) if status == PlanningStatus.FEASIBLE else None
    )


def test_should_keep_pending_distinct_from_unreachable() -> None:
    broker = PlannerBroker()
    request = submit(broker)
    assert broker.poll(scene(), now_s=0.1, max_age_s=0.5).status == PlanningStatus.PENDING
    assert broker.take(now_s=0.1) == request
    broker.complete(result(request, PlanningStatus.UNREACHABLE))
    assert broker.poll(scene(), now_s=0.2, max_age_s=0.5).status == PlanningStatus.UNREACHABLE


def test_should_bound_latest_wins_to_one_running_and_one_pending() -> None:
    broker = PlannerBroker()
    first = submit(broker)
    assert broker.take(now_s=0) == first
    for revision in range(2, 102):
        latest = submit(broker, replace(scene(), revision=revision))
    assert broker.take(now_s=0.1) is None
    assert not broker.complete(result(first))
    assert broker.take(now_s=0.1) == latest
    assert broker.take(now_s=0.1) is None


def test_should_reject_late_result_after_stop_epoch_even_with_same_scene() -> None:
    broker = PlannerBroker()
    first = submit(broker)
    broker.take(now_s=0)
    broker.invalidate()
    next_request = submit(broker)
    assert next_request.epoch > first.epoch
    assert not broker.complete(result(first))
    assert broker.poll(scene(), now_s=0.1, max_age_s=0.5).status == PlanningStatus.PENDING
    assert broker.take(now_s=0.1) == next_request


def test_should_not_revive_cancelled_request() -> None:
    broker = PlannerBroker()
    first = submit(broker)
    broker.take(now_s=0)
    broker.cancel()
    assert not broker.complete(result(first))
    assert broker.poll(scene(), now_s=0.1, max_age_s=0.5).status == PlanningStatus.CANCELLED


def test_should_reject_stale_scene_and_not_recover_without_new_request() -> None:
    broker = PlannerBroker()
    request = submit(broker)
    broker.take(now_s=0)
    broker.complete(result(request))
    changed = replace(scene(), target_id=2)
    assert broker.poll(changed, now_s=0.1, max_age_s=0.5).status == PlanningStatus.STALE
    assert broker.poll(scene(), now_s=0.2, max_age_s=0.5).status == PlanningStatus.STALE


def test_should_not_refresh_observation_age_when_worker_finishes() -> None:
    broker = PlannerBroker()
    request = submit(broker)
    broker.take(now_s=0)
    broker.complete(result(request))
    assert broker.poll(scene(), now_s=0.6, max_age_s=0.5).status == PlanningStatus.STALE


def test_should_timeout_without_dispatching_pending_work_or_accepting_late_result() -> None:
    broker = PlannerBroker()
    request = submit(broker)
    assert broker.take(now_s=1.1) is None
    assert broker.poll(scene(), now_s=1.1, max_age_s=2).status == PlanningStatus.TIMED_OUT
    assert not broker.complete(result(request))


def test_should_reuse_only_exact_scene_and_configuration() -> None:
    broker = PlannerBroker()
    first = submit(broker)
    broker.take(now_s=0)
    broker.complete(result(first))
    second = broker.submit(
        scene(), kind=PlanningKind.TRANSIT, observed_at_s=0.1, now_s=0.1, deadline_s=1.1
    )
    assert second.generation > first.generation
    assert broker.take(now_s=0.1) is None
    assert broker.poll(scene(), now_s=0.2, max_age_s=0.5).status == PlanningStatus.FEASIBLE
    changed = replace(scene(), config_revision=2)
    submit(broker, changed)
    assert broker.take(now_s=0.2) is not None


def test_should_freeze_snapshot_and_reject_invalid_times() -> None:
    value = scene()
    with pytest.raises(FrozenInstanceError):
        value.target_id = 2
    broker = PlannerBroker()
    with pytest.raises(ValueError):
        broker.submit(
            value, kind=PlanningKind.TRANSIT, observed_at_s=0, now_s=0, deadline_s=float("nan")
        )


def test_should_not_restart_identical_inflight_scene_for_each_new_frame() -> None:
    broker = PlannerBroker()
    first = submit(broker)
    broker.take(now_s=0)
    same = broker.submit(
        scene(), kind=PlanningKind.TRANSIT, observed_at_s=0.05, now_s=0.05, deadline_s=1.05
    )
    assert same == first
    assert broker.complete(result(first))
    assert broker.poll(scene(), now_s=0.1, max_age_s=0.2).status == PlanningStatus.FEASIBLE


def test_should_reject_mutable_result_paths() -> None:
    request = submit(PlannerBroker())
    with pytest.raises(ValueError):
        PlanningResult(request, PlanningStatus.FEASIBLE, [[0.8, 0.4]])


def test_should_reject_nonfinite_scene_geometry() -> None:
    with pytest.raises(ValueError):
        replace(scene(), start=Pose2D(float("nan"), 0.5, 0))


def test_should_reject_result_with_nonfinite_path() -> None:
    request = submit(PlannerBroker())
    with pytest.raises(ValueError):
        PlanningResult(request, PlanningStatus.FEASIBLE, ((float("inf"), 0.4),))


def test_should_reject_regressed_clock_before_request_time() -> None:
    broker = PlannerBroker()
    request = broker.submit(
        scene(), kind=PlanningKind.TRANSIT, observed_at_s=0, now_s=0.5, deadline_s=1
    )
    broker.take(now_s=0.5)
    broker.complete(result(request))
    assert broker.poll(scene(), now_s=0.4, max_age_s=1).status == PlanningStatus.STALE


@pytest.mark.parametrize("path", [(), ((0.8,),), ((0.8, 0.4, 0.2),)])
def test_should_reject_malformed_feasible_path(path) -> None:
    with pytest.raises(ValueError):
        PlanningResult(submit(PlannerBroker()), PlanningStatus.FEASIBLE, path)


def test_should_not_dispatch_before_request_clock() -> None:
    broker = PlannerBroker()
    broker.submit(scene(), kind=PlanningKind.TRANSIT, observed_at_s=0, now_s=0.5, deadline_s=1)
    assert broker.take(now_s=0.4) is None
    assert broker.poll(scene(), now_s=0.5, max_age_s=1).status == PlanningStatus.STALE


def test_should_reject_result_payload_for_wrong_query_kind() -> None:
    broker = PlannerBroker()
    request = broker.submit(
        scene(), kind=PlanningKind.MISSION, observed_at_s=0, now_s=0, deadline_s=1
    )
    with pytest.raises(ValueError):
        PlanningResult(request, PlanningStatus.FEASIBLE, ((0.8, 0.4),))


@pytest.mark.parametrize(
    "field,value",
    [
        ("epoch", -1),
        ("epoch", True),
        ("generation", 0),
        ("generation", float("nan")),
        ("kind", "unknown"),
        ("deadline_s", float("inf")),
        ("observed_at_s", 2),
    ],
)
def test_should_validate_direct_request_identity_and_time(field, value) -> None:
    request = submit(PlannerBroker())
    with pytest.raises(ValueError):
        replace(request, **{field: value})


@pytest.mark.parametrize(
    "field,value",
    [
        ("revision", 1.5),
        ("config_revision", True),
        ("stage_index", -1),
    ],
)
def test_should_require_integer_nonnegative_scene_identifiers(field, value) -> None:
    with pytest.raises(ValueError):
        replace(scene(), **{field: value})
