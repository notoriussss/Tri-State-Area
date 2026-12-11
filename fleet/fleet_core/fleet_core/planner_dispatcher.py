"""Executes captured pure planning queries without FSM, ROS or clock access.

This synchronous function belongs behind a future executor, never on the control
callback. It creates no threads/processes and returns no actuation authority.
"""

from fleet_core.constants import PushMode
from fleet_core.cooperative_holding import select_cooperative_hold
from fleet_core.mission import is_cube_in_delivery_zone, select_target_cube
from fleet_core.navigation import plan_push, plan_transit_waypoints
from fleet_core.oriented_cube_transit import plan_fixed_yaw_cube_transit
from fleet_core.oriented_transit import plan_fixed_yaw_ingress
from fleet_core.planner_broker import (
    CooperativeHoldQuery,
    CubeTransitQuery,
    MissionQuery,
    OrientedIngressQuery,
    PlanningKind,
    PlanningQuery,
    PlanningRequest,
    PlanningResult,
    PlanningStatus,
    PlanValue,
    PushQuery,
    ReapproachQuery,
    TransitQuery,
)
from fleet_core.reapproach_transition import ReapproachPlan, plan_reapproach_transition


def execute_planning_request(request: PlanningRequest) -> PlanningResult:
    """Runs exact captured arguments and distinguishes search failure from no mission.

    Invalid query contracts raise ValueError before search. Unexpected planner
    exceptions become FAILED with an exception type, never geometric UNREACHABLE.
    The caller must still admit the result through the broker and current guards.
    """
    query = request.scene.query
    expected = {
        PlanningKind.MISSION: MissionQuery,
        PlanningKind.PUSH: PushQuery,
        PlanningKind.TRANSIT: TransitQuery,
        PlanningKind.ORIENTED_INGRESS: OrientedIngressQuery,
        PlanningKind.COOPERATIVE_HOLD: CooperativeHoldQuery,
        PlanningKind.CUBE_TRANSIT: CubeTransitQuery,
        PlanningKind.REAPPROACH: ReapproachQuery,
    }[request.kind]
    if not isinstance(query, expected):
        raise ValueError("Planning kind requires its explicit immutable query inputs")
    try:
        status, value = _execute_query(query)
    except Exception as error:  # Search failure is observable, not an unreachable route.
        return PlanningResult(request, PlanningStatus.FAILED, None, type(error).__name__)
    return PlanningResult(request, status, value)


def _execute_query(query: PlanningQuery) -> tuple[PlanningStatus, PlanValue | None]:
    if isinstance(query, ReapproachQuery):
        return _execute_reapproach(query)
    if isinstance(query, CooperativeHoldQuery):
        return PlanningStatus.FEASIBLE, select_cooperative_hold(
            query.own_pose,
            query.current,
            peer_pose=query.peer_pose,
            peer_plan=query.peer_plan,
            cubes=query.cubes,
            navigation=query.navigation,
            now_s=query.now_s,
            peer_release_distance_assumption_m=query.peer_release_distance_assumption_m,
        )
    if isinstance(query, MissionQuery):
        return _execute_mission(query)
    if isinstance(query, PushQuery):
        plan = plan_push(query.cube_xy, query.goal_xy, query.obstacles, config=query.config)
        if plan.mode == PushMode.UNREACHABLE:
            return PlanningStatus.UNREACHABLE, None
        return PlanningStatus.FEASIBLE, plan
    return _execute_route(query)


def _execute_route(
    query: CubeTransitQuery | TransitQuery | OrientedIngressQuery,
) -> tuple[PlanningStatus, PlanValue | None]:
    if isinstance(query, CubeTransitQuery):
        path = plan_fixed_yaw_cube_transit(
            query.start,
            query.goal,
            cubes=query.cubes,
            peer_obstacles=query.peer_obstacles,
            reserve_m=query.reserve_m,
        )
    elif isinstance(query, TransitQuery):
        path = plan_transit_waypoints(
            query.start_xy, query.goal_xy, query.obstacles, config=query.config
        )
    else:
        path = plan_fixed_yaw_ingress(
            query.start,
            query.goal,
            target=query.target,
            obstacles=query.obstacles,
            border_margin_m=query.border_margin_m,
        )
    if not path:
        return PlanningStatus.UNREACHABLE, None
    return PlanningStatus.FEASIBLE, path


def _execute_mission(query: MissionQuery) -> tuple[PlanningStatus, PlanValue | None]:
    has_candidate = any(
        cube.color == query.config.target_color
        and cube.cube_id not in query.excluded_ids
        and not is_cube_in_delivery_zone(cube)
        for cube in query.cubes
    )
    if not has_candidate:
        return PlanningStatus.NO_MISSION, None
    decision = select_target_cube(
        query.own_pose,
        query.cubes,
        query.now_s,
        config=query.config,
        current_target_id=query.current_target_id,
        peer_plan=query.peer_plan,
        excluded_ids=query.excluded_ids,
    )
    if decision.target_cube is None or decision.push_plan is None:
        return PlanningStatus.UNREACHABLE, None
    return PlanningStatus.FEASIBLE, decision


def _execute_reapproach(query: ReapproachQuery) -> tuple[PlanningStatus, PlanValue | None]:
    stages = plan_reapproach_transition(
        query.start,
        query.target,
        query.next_approach,
        other_cubes=query.other_cubes,
        peer_obstacles=query.peer_obstacles,
        reserve_m=query.reserve_m,
        backoff_distance_m=query.backoff_distance_m,
    )
    if stages is None:
        return PlanningStatus.UNREACHABLE, None
    return PlanningStatus.FEASIBLE, ReapproachPlan(stages)
