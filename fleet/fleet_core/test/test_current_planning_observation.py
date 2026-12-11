"""Explicit current-observation admission must never relabel the old capture as fresh."""
import time
from dataclasses import replace

import pytest
from fleet_core.constants import CubeColor, PlannerState
from fleet_core.navigation import NavigationConfig
from fleet_core.planner_broker import (
    CooperativeHoldQuery,
    CurrentPlanningObservation,
    MissionQuery,
    PlannerBroker,
    PlanningContext,
    PlanningKind,
    PlanningResult,
    PlanningScene,
    PlanningStatus,
    TransitQuery,
)
from fleet_core.planner_gateway import PlanningGateway
from fleet_core.planner_process import ExecutionOutcome, ExecutionStatus, ProcessPlanningExecutor
from fleet_core.state_machine import default_state_machine_config
from fleet_core.types import CubeObservation, PlanSnapshot, Pose2D, RobotObservation


def observation(now=0.0):
    nav = NavigationConfig()
    own, peer = Pose2D(.2, .5, 0), Pose2D(.9, .2, 0)
    scene = PlanningScene(
        1, 1, nav, 'phineas', own, Pose2D(.8, .4, 0), (),
        (RobotObservation('phineas', .2, .5, 0, 1),
         RobotObservation('ferb', .9, .2, 0, 1)), None, 0,
        query=TransitQuery((.2, .5), (.8, .4), (), nav),
    )
    context = PlanningContext(
        PlannerState.GO_TO_APPROACH, 1, 1, 'ferb', peer, ((.9, .2, .34),),
        'observed', False, (nav,),
    )
    return CurrentPlanningObservation(scene, context, now, now)


def running():
    broker = PlannerBroker()
    witness = observation()
    request = broker.submit(witness.scene, kind=PlanningKind.TRANSIT,
                            observed_at_s=0, now_s=0, deadline_s=2,
                            observation=witness)
    assert broker.take(now_s=0) == request
    return broker, request


def result(request):
    return PlanningResult(request, PlanningStatus.FEASIBLE, ((.8, .4),))


def test_fresh_matching_observation_admits_slow_result_without_rewriting_capture():
    broker, request = running()
    for now in (.4, .8, 1.2):
        fresh = observation(now)
        assert broker.poll(fresh.scene, now_s=now, max_age_s=.5,
                           observation=fresh).status == PlanningStatus.PENDING
    original = result(request)
    assert broker.complete(original)
    fresh = observation(1.45)
    admitted = broker.poll(fresh.scene, now_s=1.45, max_age_s=.5, observation=fresh)
    assert admitted.status == PlanningStatus.FEASIBLE
    assert admitted.result is original
    assert admitted.result.request.observed_at_s == 0
    assert admitted.observation is fresh


@pytest.mark.parametrize('missing', [False, True])
def test_missing_or_stale_current_observation_never_uses_extended_compute_age(missing):
    broker, request = running()
    broker.complete(result(request))
    witness = None if missing else replace(observation(), validated_at_s=1.45)
    assert broker.poll(observation().scene, now_s=1.45, max_age_s=.5,
                       observation=witness).status == PlanningStatus.STALE


def test_legacy_request_cannot_gain_freshness_by_attaching_late_witness():
    broker = PlannerBroker()
    witness = observation()
    request = broker.submit(witness.scene, kind=PlanningKind.TRANSIT,
                            observed_at_s=0, now_s=0, deadline_s=2)
    broker.take(now_s=0)
    broker.complete(result(request))
    assert broker.poll(witness.scene, now_s=1.45, max_age_s=.5,
                       observation=observation(1.45)).status == PlanningStatus.STALE


@pytest.mark.parametrize('mutation', ['cancel', 'invalidate', 'expiry', 'phase', 'config', 'peer'])
def test_lifecycle_context_and_compute_deadline_win_over_fresh_receipt(mutation):
    broker, request = running()
    broker.complete(result(request))
    fresh = observation(1.45)
    expected = PlanningStatus.STALE
    if mutation in ('cancel', 'invalidate'):
        getattr(broker, mutation)()
        expected = PlanningStatus.CANCELLED
    elif mutation == 'expiry':
        fresh = observation(2.01)
        expected = PlanningStatus.TIMED_OUT
    elif mutation == 'phase':
        fresh = replace(fresh, context=replace(fresh.context, phase=PlannerState.PUSH))
    elif mutation == 'config':
        fresh = replace(fresh, scene=replace(fresh.scene, config_revision=2),
                        context=replace(fresh.context, config_revision=2))
    else:
        fresh = replace(fresh, scene=replace(fresh.scene, robots=fresh.scene.robots[:1]),
                        context=replace(fresh.context, peer_state='retained'))
    assert broker.poll(fresh.scene, now_s=fresh.validated_at_s, max_age_s=.5,
                       observation=fresh).status == expected


def test_invalid_context_and_incomplete_peer_scene_are_rejected_at_boundary():
    fresh = observation()
    for change in ({'phase_generation':-1}, {'config_revision':0}, {'peer_occupancy':()},
                   {'peer_state':'unknown'}, {'phase':PlannerState.WAIT}):
        with pytest.raises(ValueError):
            replace(fresh.context, **change)
    with pytest.raises(ValueError):
        replace(fresh, scene=replace(fresh.scene, robots=()))
    with pytest.raises(ValueError):
        replace(fresh, scene=replace(fresh.scene, query=None))


def test_cache_hit_retains_original_worker_provenance_and_requires_new_validation():
    broker, request = running()
    broker.complete(result(request))
    fresh = observation(.1)
    newer = broker.submit(fresh.scene, kind=PlanningKind.TRANSIT,
                          observed_at_s=.1, now_s=.1, deadline_s=2.1, observation=fresh)
    assert newer != request
    assert broker.take(now_s=.1) is None
    admitted = broker.poll(fresh.scene, now_s=.1, max_age_s=.5, observation=fresh)
    assert admitted.result.request == newer
    assert admitted.result.source_request == request
    assert admitted.result.source_request.observed_at_s == 0


def test_explicit_never_seen_policy_is_complete_but_cannot_erase_retained_peer():
    seen = observation()
    never = replace(seen, scene=replace(seen.scene, robots=seen.scene.robots[:1]),
                    context=replace(seen.context, peer_pose=None, peer_occupancy=(),
                                    peer_state='never_seen_policy'))
    broker = PlannerBroker()
    request = broker.submit(never.scene, kind=PlanningKind.TRANSIT, observed_at_s=0,
                            now_s=0, deadline_s=2, observation=never)
    broker.take(now_s=0)
    broker.complete(result(request))
    fresh = replace(never, received_at_s=1.45, validated_at_s=1.45)
    assert broker.poll(fresh.scene, now_s=1.45, max_age_s=.5,
                       observation=fresh).status == PlanningStatus.FEASIBLE
    broker, request = running()
    broker.complete(result(request))
    assert broker.poll(fresh.scene, now_s=1.45, max_age_s=.5,
                       observation=fresh).status == PlanningStatus.STALE


@pytest.mark.parametrize('timestamp', [float('nan'), float('inf'), 2.0])
def test_future_or_nonfinite_current_receipt_cannot_be_validated(timestamp):
    with pytest.raises(ValueError):
        replace(observation(1.45), received_at_s=timestamp)


def test_old_validation_time_and_camera_loss_cannot_revive_same_geometry():
    broker, request = running()
    fresh = observation(.1)
    assert broker.poll(fresh.scene, now_s=.2, max_age_s=.5,
                       observation=fresh).status == PlanningStatus.STALE
    assert not broker.complete(result(request))
    current = observation(.2)
    assert broker.poll(current.scene, now_s=.2, max_age_s=.5,
                       observation=current).status == PlanningStatus.STALE


@pytest.mark.parametrize('changed', ['pose', 'heading', 'cube', 'peer_pose', 'configuration',
                                    'phase_generation', 'stage', 'target'])
def test_current_semantic_changes_cannot_validate_old_result(changed):
    broker, request = running()
    broker.complete(result(request))
    fresh = observation(1.45)
    scene, context = fresh.scene, fresh.context
    if changed in ('pose', 'heading'):
        pose = replace(scene.start, **({'x_m':.201} if changed == 'pose' else {'theta_rad':.01}))
        own = replace(scene.robots[0], x_m=pose.x_m, theta_rad=pose.theta_rad)
        scene = replace(scene, start=pose, robots=(own, scene.robots[1]))
    elif changed == 'cube':
        scene = replace(scene, cubes=(CubeObservation(7, CubeColor.RED, .4, .4, 1),))
    elif changed == 'peer_pose':
        peer = replace(scene.robots[1], x_m=.91)
        scene = replace(scene, robots=(scene.robots[0], peer))
        context = replace(context, peer_pose=Pose2D(.91,.2,0), peer_occupancy=((.91,.2,.34),))
    elif changed == 'configuration':
        context = replace(
            context, configuration=(replace(scene.navigation, approach_offset_m=.15),)
        )
    elif changed == 'phase_generation':
        context = replace(context, phase_generation=2)
    elif changed == 'stage':
        scene = replace(scene, stage_index=1)
    else:
        scene = replace(scene, target_id=9)
    fresh = replace(fresh, scene=scene, context=context)
    assert broker.poll(scene, now_s=1.45, max_age_s=.5,
                       observation=fresh).status == PlanningStatus.STALE


def test_filtered_cube_confidence_only_is_validated_without_replacing_raw_result():
    start = observation()
    cube = CubeObservation(1, CubeColor.BLUE, .5, .4, .9)
    start = replace(start, scene=replace(start.scene, cubes=(cube,)))
    broker = PlannerBroker()
    request = broker.submit(start.scene, kind=PlanningKind.TRANSIT, observed_at_s=0,
                            now_s=0, deadline_s=2, observation=start)
    broker.take(now_s=0)
    broker.complete(result(request))
    current = replace(start, scene=replace(start.scene, cubes=(replace(cube, confidence=.8),)),
                      received_at_s=1.45, validated_at_s=1.45)
    poll = broker.poll(current.scene, now_s=1.45, max_age_s=.5, observation=current)
    assert poll.status == PlanningStatus.FEASIBLE
    assert poll.result.request.scene.cubes[0].confidence == .9
    assert poll.observation.scene.cubes[0].confidence == .8


def test_late_expired_worker_cannot_be_rebranded_as_a_fresh_cache_hit():
    broker, request = running()
    assert broker.complete(result(request))
    fresh = observation(2.1)
    newer = broker.submit(fresh.scene, kind=PlanningKind.TRANSIT, observed_at_s=2.1,
                          now_s=2.1, deadline_s=4, observation=fresh)
    assert broker.take(now_s=2.1) == newer
    assert broker.poll(fresh.scene, now_s=2.1, max_age_s=.5,
                       observation=fresh).status == PlanningStatus.PENDING


@pytest.mark.parametrize('kind', ['mission', 'hold'])
def test_raw_query_clocks_refresh_only_with_matching_current_fresh_peer_intent(kind):
    config = default_state_machine_config('phineas')
    captured = observation()
    peer = PlanSnapshot('ferb', 'WAIT', 0, captured.context.peer_pose, ((.9,.2),), 0)
    query = (MissionQuery(captured.scene.start, (), 0, config.mission, None, peer, frozenset())
             if kind == 'mission' else CooperativeHoldQuery(
                 captured.scene.start, captured.scene.goal, captured.context.peer_pose,
                 peer, (), config.navigation, 0))
    captured = replace(captured, scene=replace(captured.scene, peer_plan=peer, query=query),
                       context=replace(captured.context, peer_plan_fresh=True))
    broker = PlannerBroker()
    planning_kind = PlanningKind.MISSION if kind == 'mission' else PlanningKind.COOPERATIVE_HOLD
    request = broker.submit(captured.scene, kind=planning_kind, observed_at_s=0,
                            now_s=0, deadline_s=2, observation=captured)
    broker.take(now_s=0)
    fresh_peer = replace(peer, received_at_s=1.45)
    fresh = replace(captured, scene=replace(captured.scene, peer_plan=fresh_peer,
                    query=replace(query, now_s=1.45, peer_plan=fresh_peer)),
                    received_at_s=1.45, validated_at_s=1.45)
    assert broker.poll(fresh.scene, now_s=1.45, max_age_s=.5,
                       observation=fresh).status == PlanningStatus.PENDING
    assert request.scene.query.now_s == 0
    assert fresh.scene.query.now_s == 1.45


def test_configuration_placeholder_is_not_an_explicit_actual_config():
    with pytest.raises(ValueError):
        replace(observation().context, configuration=(None,))


def test_gateway_forwards_witness_without_replacing_worker_request():

    class Executor:
        def __init__(self):
            self.requests = []
            self.ready = None

        def submit(self, request):
            self.requests.append(request)
            return True

        def poll(self):
            ready, self.ready = self.ready, None
            return ready

        def cancel(self):
            pass

        def invalidate(self):
            pass

    executor = Executor()
    gateway = PlanningGateway(executor)
    first = observation()
    out = gateway.request(first.scene, kind=PlanningKind.TRANSIT, observed_at_s=0,
                          now_s=0, deadline_s=2, max_age_s=.5, observation=first)
    assert out.status == PlanningStatus.PENDING
    current = observation(1.0)
    assert gateway.poll(current.scene, now_s=1.0, max_age_s=.5,
                        observation=current).status == PlanningStatus.PENDING
    original = result(executor.requests[0])
    executor.ready = ExecutionOutcome(ExecutionStatus.RESULT, original)
    current = observation(1.45)
    out = gateway.poll(current.scene, now_s=1.45, max_age_s=.5, observation=current)
    assert out.status == PlanningStatus.FEASIBLE and out.result is original
    assert out.observation is current and len(executor.requests) == 1
    gateway.invalidate()
    assert gateway.poll(current.scene, now_s=1.45, max_age_s=.5,
                        observation=current).status == PlanningStatus.CANCELLED


def test_inflight_same_scene_receipts_cannot_extend_original_deadline():
    broker, original = running()
    fresh = observation(1.0)
    same = broker.submit(fresh.scene, kind=PlanningKind.TRANSIT, observed_at_s=1.0,
                         now_s=1.0, deadline_s=10.0, observation=fresh)
    assert same is original and same.deadline_s == 2.0 and same.observed_at_s == 0


def test_new_phase_generation_then_original_phase_cannot_revive_cancelled_candidate():
    broker, original = running()
    changed = observation(.1)
    changed = replace(changed, context=replace(changed.context, phase_generation=2))
    newer = broker.submit(changed.scene, kind=PlanningKind.TRANSIT, observed_at_s=.1,
                          now_s=.1, deadline_s=2.1, observation=changed)
    assert newer.generation != original.generation
    assert not broker.complete(result(original))
    old = observation(.2)
    assert broker.poll(old.scene, now_s=.2, max_age_s=.5,
                       observation=old).status == PlanningStatus.STALE


def test_explicit_context_survives_real_spawn_without_changing_original_provenance():
    broker, request = running()
    executor = ProcessPlanningExecutor()
    executor.start()
    try:
        assert executor.submit(request)
        until = time.monotonic() + 5.0
        outcome = None
        while outcome is None and time.monotonic() < until:
            outcome = executor.poll()
            if outcome is None:
                time.sleep(.01)
        assert outcome is not None and outcome.status == ExecutionStatus.RESULT
        assert outcome.result.request == request
        assert outcome.result.request.validation_context == observation().context
        assert broker.complete(outcome.result)
        fresh = observation(1.45)
        assert broker.poll(fresh.scene, now_s=1.45, max_age_s=.5,
                           observation=fresh).status == PlanningStatus.FEASIBLE
    finally:
        assert executor.close(timeout_s=2.0)
