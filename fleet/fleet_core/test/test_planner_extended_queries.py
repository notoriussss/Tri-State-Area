"""Checks complete immutable inputs for holding and all-cube worker searches."""

from fleet_core.constants import PlannerState
from fleet_core.cooperative_holding import select_cooperative_hold
from fleet_core.navigation import NavigationConfig
from fleet_core.oriented_cube_transit import plan_fixed_yaw_cube_transit
from fleet_core.planner_broker import (
    CooperativeHoldQuery,
    CubeTransitQuery,
    PlannerBroker,
    PlanningKind,
    PlanningScene,
    PlanningStatus,
)
from fleet_core.planner_dispatcher import execute_planning_request
from fleet_core.types import PlanSnapshot, Pose2D

NAV = NavigationConfig()
START = Pose2D(0.22, 0.35, 0)
GOAL = Pose2D(0.82, 0.35, 0)


def execute(kind, query):
    scene = PlanningScene(0, 0, NAV, "phineas", START, GOAL, (), (), None, 0, query=query)
    request = PlannerBroker().submit(scene, kind=kind, observed_at_s=0, now_s=0, deadline_s=1)
    return execute_planning_request(request)


def test_should_match_all_cube_transit_with_explicit_reserve() -> None:
    query = CubeTransitQuery(START, GOAL, (), (), 0.03)
    result = execute(PlanningKind.CUBE_TRANSIT, query)
    assert result.status == PlanningStatus.FEASIBLE
    assert result.value == plan_fixed_yaw_cube_transit(
        START, GOAL, cubes=(), peer_obstacles=(), reserve_m=0.03
    )


def test_should_match_holding_with_exact_peer_intent() -> None:
    peer = PlanSnapshot("ferb", PlannerState.GO_TO_APPROACH, 1, GOAL, (), 0)
    current = Pose2D(0.135501, 0.135501, 0)
    query = CooperativeHoldQuery(START, current, GOAL, peer, (), NAV, 0)
    result = execute(PlanningKind.COOPERATIVE_HOLD, query)
    assert result.status == PlanningStatus.FEASIBLE
    assert result.value == select_cooperative_hold(
        START, current, peer_pose=GOAL, peer_plan=peer, cubes=(), navigation=NAV, now_s=0
    )
