"""Verifies explicit reapproach proposals cross the real immutable worker boundary."""

import time
from dataclasses import FrozenInstanceError, replace

import pytest
from fleet_core.constants import CubeColor
from fleet_core.navigation import NavigationConfig
from fleet_core.planner_broker import (
    PlannerBroker,
    PlanningKind,
    PlanningResult,
    PlanningScene,
    PlanningStatus,
    ReapproachQuery,
)
from fleet_core.planner_dispatcher import execute_planning_request
from fleet_core.planner_process import ExecutionStatus, ProcessPlanningExecutor
from fleet_core.reapproach_transition import ReapproachPlan, plan_reapproach_transition
from fleet_core.types import CubeObservation, Pose2D

START = Pose2D(0.6, 0.35, 0)
TARGET = CubeObservation(1, CubeColor.BLUE, 0.711, 0.35, 1)
GOAL = Pose2D(0.571, 0.35, 0)


def query():
    return ReapproachQuery(START, TARGET, GOAL, (), (), 0.03, 0.12)


def request(q):
    scene = PlanningScene(
        1, 1, NavigationConfig(), "phineas", START, GOAL, (TARGET,), (), 1, 0, query=q
    )
    return PlannerBroker().submit(
        scene, kind=PlanningKind.REAPPROACH, observed_at_s=0, now_s=0, deadline_s=1
    )


def test_should_dispatch_exact_reapproach_inputs_as_distinct_plan():
    q = query()
    result = execute_planning_request(request(q))
    direct = plan_reapproach_transition(
        q.start,
        q.target,
        q.next_approach,
        other_cubes=q.other_cubes,
        peer_obstacles=q.peer_obstacles,
        reserve_m=q.reserve_m,
        backoff_distance_m=q.backoff_distance_m,
    )
    assert result.status == PlanningStatus.FEASIBLE
    assert result.value == ReapproachPlan(direct)
    assert result.value.stages
    with pytest.raises(FrozenInstanceError):
        q.backoff_distance_m = 0


@pytest.mark.parametrize(
    "changes",
    [
        {"reserve_m": 0.029},
        {"backoff_distance_m": -0.01},
        {"backoff_distance_m": float("nan")},
        {"other_cubes": (TARGET,)},
        {"other_cubes": (replace(TARGET, cube_id=2), replace(TARGET, cube_id=2))},
    ],
)
def test_should_reject_invalid_reapproach_contract(changes):
    with pytest.raises(ValueError):
        replace(query(), **changes)


def test_should_reject_xy_payload_and_no_mission_for_reapproach():
    req = request(query())
    with pytest.raises(ValueError):
        PlanningResult(req, PlanningStatus.FEASIBLE, ((0.5, 0.35),))
    with pytest.raises(ValueError):
        PlanningResult(req, PlanningStatus.NO_MISSION, None)


def test_should_roundtrip_typed_reapproach_through_actual_spawn_process():
    executor = ProcessPlanningExecutor()
    req = request(query())
    executor.start()
    try:
        assert executor.submit(req)
        deadline = time.monotonic() + 5
        result = None
        while time.monotonic() < deadline and result is None:
            result = executor.poll()
            if result is None:
                time.sleep(0.01)
        assert result is not None
        assert result.status == ExecutionStatus.RESULT
        assert isinstance(result.result.value, ReapproachPlan)
        assert result.result == execute_planning_request(req)
    finally:
        assert executor.close(timeout_s=1)
