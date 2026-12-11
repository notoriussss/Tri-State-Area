"""Compares immutable worker dispatch against the actual pure planner calls."""

from dataclasses import replace

import pytest
from fleet_core.constants import CubeColor
from fleet_core.mission import default_mission_config, select_target_cube
from fleet_core.navigation import NavigationConfig, plan_push, plan_transit_waypoints
from fleet_core.oriented_transit import plan_fixed_yaw_ingress
from fleet_core.planner_broker import (
    MissionQuery,
    OrientedIngressQuery,
    PlannerBroker,
    PlanningKind,
    PlanningResult,
    PlanningScene,
    PlanningStatus,
    PushQuery,
    TransitQuery,
)
from fleet_core.planner_dispatcher import execute_planning_request
from fleet_core.types import CubeObservation, Pose2D

START = Pose2D(0.22, 0.5, 0)
GOAL = Pose2D(0.8, 0.4, 0)
CUBE = CubeObservation(1, CubeColor.BLUE, 0.52, 0.48, 1)
NAVIGATION = NavigationConfig()


def request(kind, query):
    scene = PlanningScene(1, 1, NAVIGATION, "phineas", START, GOAL, (CUBE,), (), 1, 0, query=query)
    return PlannerBroker().submit(scene, kind=kind, observed_at_s=0, now_s=0, deadline_s=1)


def test_should_match_direct_transit_and_keep_input_immutable() -> None:
    query = TransitQuery((0.22, 0.5), (0.8, 0.4), (), NAVIGATION)
    req = request(PlanningKind.TRANSIT, query)
    result = execute_planning_request(req)
    assert result.status == PlanningStatus.FEASIBLE
    assert result.value == plan_transit_waypoints(
        query.start_xy, query.goal_xy, query.obstacles, config=NAVIGATION
    )
    assert result.request == req
    assert execute_planning_request(req) == result


def test_should_match_direct_push() -> None:
    query = PushQuery((0.52, 0.48), (0.85, 0.45), (), NAVIGATION)
    result = execute_planning_request(request(PlanningKind.PUSH, query))
    assert result.value == plan_push(query.cube_xy, query.goal_xy, (), config=NAVIGATION)


def test_should_match_direct_mission_with_actual_configuration() -> None:
    config = replace(default_mission_config("phineas"), hysteresis_bonus_m=0.25)
    query = MissionQuery(START, (CUBE,), 0, config, 1, None, frozenset())
    result = execute_planning_request(request(PlanningKind.MISSION, query))
    assert result.value == select_target_cube(
        START,
        (CUBE,),
        0,
        config=config,
        current_target_id=1,
        peer_plan=None,
        excluded_ids=frozenset(),
    )


def test_should_match_direct_oriented_ingress() -> None:
    query = OrientedIngressQuery(START, Pose2D(0.38, 0.48, 0), CUBE, (), 0.11)
    result = execute_planning_request(request(PlanningKind.ORIENTED_INGRESS, query))
    expected = plan_fixed_yaw_ingress(
        query.start, query.goal, target=CUBE, obstacles=(), border_margin_m=0.11
    )
    assert result.value == expected
    assert result.status == PlanningStatus.FEASIBLE


def test_should_distinguish_no_mission_from_geometric_unreachable() -> None:
    query = MissionQuery(
        START, (CUBE,), 0, default_mission_config("phineas"), None, None, frozenset({1})
    )
    assert execute_planning_request(request(PlanningKind.MISSION, query)).status == (
        PlanningStatus.NO_MISSION
    )
    blocked = TransitQuery((-0.1, 0.5), (0.8, 0.4), (), NAVIGATION)
    result = execute_planning_request(request(PlanningKind.TRANSIT, blocked))
    assert result.status == PlanningStatus.UNREACHABLE
    assert result.value is None


def test_should_reject_missing_or_mismatched_kind_inputs() -> None:
    with pytest.raises(ValueError):
        execute_planning_request(request(PlanningKind.TRANSIT, None))
    with pytest.raises(ValueError):
        execute_planning_request(
            request(PlanningKind.PUSH, TransitQuery((0.2, 0.5), (0.8, 0.4), (), NAVIGATION))
        )


def test_should_not_label_planner_exception_as_unreachable(monkeypatch) -> None:
    def fail(*args, **kwargs):
        raise RuntimeError("unexpected search failure")

    monkeypatch.setattr("fleet_core.planner_dispatcher.plan_transit_waypoints", fail)
    query = TransitQuery((0.22, 0.5), (0.8, 0.4), (), NAVIGATION)
    result = execute_planning_request(request(PlanningKind.TRANSIT, query))
    assert result.status == PlanningStatus.FAILED
    assert result.error_type == "RuntimeError"


def test_should_reject_mutable_query_obstacles() -> None:
    with pytest.raises(ValueError):
        TransitQuery((0.22, 0.5), (0.8, 0.4), [], NAVIGATION)


def test_should_reject_duplicate_mission_target_identities() -> None:
    with pytest.raises(ValueError):
        MissionQuery(
            START, (CUBE, CUBE), 0, default_mission_config("phineas"), None, None, frozenset()
        )


@pytest.mark.parametrize("obstacles", [((0.4, 0.4, -0.1),), ((0.4, 0.4),)])
def test_should_reject_invalid_prepared_obstacle_radii(obstacles) -> None:
    with pytest.raises(ValueError):
        TransitQuery((0.2, 0.5), (0.8, 0.4), obstacles, NAVIGATION)


def test_should_reject_no_mission_for_nonmission_query() -> None:

    query = TransitQuery((0.2, 0.5), (0.8, 0.4), (), NAVIGATION)
    with pytest.raises(ValueError):
        PlanningResult(request(PlanningKind.TRANSIT, query), PlanningStatus.NO_MISSION, None)


def test_should_preserve_failed_actual_stage_two_oriented_snapshot() -> None:
    start = Pose2D(0.6758316042120472, 0.5112765485613642, 0.19857061284946464)
    goal = Pose2D(0.3529921529659932, 0.33492155442513255, 0.22753290665519899)
    target = CubeObservation(2, CubeColor.BLUE, 0.48938377520461473, 0.3665020133058575, 1)
    obstacles = (
        (0.4229665096795997, 0.5355862623274804, 0.170678685785628),
        (0.8228589605659412, 0.15906679665461035, 0.170678685785628),
        (0.06, 0.35, 0.170678685785628),
        (0.14273206870278343, 0.13760841589780556, 0.2760020325119287),
    )
    query = OrientedIngressQuery(start, goal, target, obstacles, 0.11)
    direct = plan_fixed_yaw_ingress(
        start, goal, target=target, obstacles=obstacles, border_margin_m=0.11
    )
    assert direct == ()
    dispatched = execute_planning_request(request(PlanningKind.ORIENTED_INGRESS, query))
    assert dispatched.status == PlanningStatus.UNREACHABLE
    assert dispatched.value is None


def test_should_reject_dispatcher_result_after_stop_and_not_cache_worker_failure(
    monkeypatch,
) -> None:
    query = TransitQuery((0.22, 0.5), (0.8, 0.4), (), NAVIGATION)
    req = request(PlanningKind.TRANSIT, query)
    broker = PlannerBroker()
    submitted = broker.submit(req.scene, kind=req.kind, observed_at_s=0, now_s=0, deadline_s=1)
    broker.take(now_s=0)
    computed = execute_planning_request(submitted)
    broker.invalidate()
    assert not broker.complete(computed)
    assert broker.poll(req.scene, now_s=0.1, max_age_s=0.5).status == PlanningStatus.CANCELLED


@pytest.mark.parametrize(
    "factory",
    [
        lambda: TransitQuery((0.2,), (0.8, 0.4), (), NAVIGATION),
        lambda: PushQuery((0.5, 0.4), (0.8, 0.4), ((0.4,),), NAVIGATION),
        lambda: MissionQuery(START, (CUBE,), 0, NAVIGATION, None, None, frozenset()),
        lambda: OrientedIngressQuery(START, GOAL, None, (), 0.11),
        lambda: OrientedIngressQuery(START, GOAL, CUBE, (), -0.1),
    ],
)
def test_should_reject_incomplete_kind_specific_geometry_or_configuration(factory) -> None:
    with pytest.raises(ValueError):
        factory()
