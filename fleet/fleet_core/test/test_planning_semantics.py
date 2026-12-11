"""Semantic equality ignores only filtered cube confidence, never freshness or geometry."""
from dataclasses import dataclass, replace

import pytest
from fleet_core.constants import CubeColor
from fleet_core.planner_broker import (
    CooperativeHoldQuery,
    CubeTransitQuery,
    MissionQuery,
    OrientedIngressQuery,
    PlanningScene,
    ReapproachQuery,
)
from fleet_core.planning_semantics import planning_semantically_equal
from fleet_core.state_machine import default_state_machine_config
from fleet_core.types import CubeObservation, PlanSnapshot, Pose2D, RobotObservation, WorldSnapshot
from fleet_core.world_model import WorldModel, WorldModelConfig

CUBE = CubeObservation(1, CubeColor.BLUE, .5, .35, .9)
OTHER = CubeObservation(2, CubeColor.YELLOW, .8, .5, .8)
POSE = Pose2D(.3, .35, 0)
GOAL = Pose2D(.4, .35, 0)
CONFIG = default_state_machine_config('phineas')
PEER = PlanSnapshot('ferb', 'WAIT', 0, GOAL, ((.4, .35),), 1.0)


def queries():
    """Covers every explicitly supported cube-bearing query family."""
    return (
        MissionQuery(POSE, (CUBE,), 1.0, CONFIG.mission, 1, PEER, frozenset()),
        CooperativeHoldQuery(POSE, GOAL, GOAL, PEER, (CUBE,), CONFIG.navigation, 1.0),
        OrientedIngressQuery(POSE, GOAL, CUBE, (), .11),
        ReapproachQuery(POSE, CUBE, GOAL, (OTHER,), (), .03, .12),
        CubeTransitQuery(POSE, GOAL, (CUBE,), (), .03),
    )


def changed_confidence(query):
    """Changes only actual observation confidence, leaving frozen originals untouched."""
    if isinstance(query, ReapproachQuery):
        return replace(query, target=replace(CUBE, confidence=.7),
                       other_cubes=(replace(OTHER, confidence=.6),))
    if isinstance(query, OrientedIngressQuery):
        return replace(query, target=replace(CUBE, confidence=.7))
    return replace(query, cubes=(replace(CUBE, confidence=.7),))


@pytest.mark.parametrize('query', queries())
def test_ignores_only_cube_confidence_without_mutating_raw_query(query):
    changed = changed_confidence(query)
    assert query != changed
    assert planning_semantically_equal(query, changed)
    assert query == queries()[list(map(type, queries())).index(type(query))]
    assert changed != query


@pytest.mark.parametrize('field,value', [
    ('cube_id', 9), ('color', CubeColor.RED), ('x_m', .501), ('y_m', .351),
])
def test_target_identity_color_or_position_change_is_not_metadata(field, value):
    query = queries()[2]
    changed = replace(query, target=replace(CUBE, **{field: value}))
    assert not planning_semantically_equal(query, changed)


def test_filtered_cube_removal_and_order_changes_remain_significant():
    query = replace(queries()[0], cubes=(CUBE, OTHER))
    assert not planning_semantically_equal(query, replace(query, cubes=(CUBE,)))
    assert not planning_semantically_equal(query, replace(query, cubes=(OTHER, CUBE)))


@pytest.mark.parametrize('query', queries()[:2])
def test_query_clock_and_peer_freshness_are_not_normalized(query):
    assert not planning_semantically_equal(query, replace(query, now_s=1.05))
    assert not planning_semantically_equal(query, replace(
        query, peer_plan=replace(PEER, received_at_s=1.05)
    ))


def scene():
    """Builds the real immutable scene boundary, not a parallel test shape."""
    return PlanningScene(0, 0, CONFIG.navigation, 'phineas', POSE, GOAL, (CUBE,),
                         (RobotObservation('ferb', .9, .5, 0, .9),), 1, 0, PEER, queries()[2])


def test_scene_cube_and_query_confidence_are_ignored_but_robot_confidence_is_not():
    original = scene()
    changed = replace(original, cubes=(replace(CUBE, confidence=.7),),
                      query=changed_confidence(original.query))
    assert planning_semantically_equal(original, changed)
    assert original != changed
    assert not planning_semantically_equal(original, replace(
        original, robots=(replace(original.robots[0], confidence=.7),)
    ))


@pytest.mark.parametrize('change', [
    {'revision':1}, {'config_revision':1}, {'stage_index':1}, {'target_id':2},
    {'start':GOAL}, {'goal':POSE}, {'robot_name':'ferb'}, {'cubes':()},
    {'navigation':replace(CONFIG.navigation, approach_offset_m=.15)},
    {'peer_plan':replace(PEER, received_at_s=1.05)},
])
def test_scene_semantic_changes_reject_reuse(change):
    assert not planning_semantically_equal(scene(), replace(scene(), **change))


def test_unknown_dataclass_keeps_exact_confidence_equality():
    @dataclass(frozen=True)
    class Unknown:
        cube: CubeObservation

    assert planning_semantically_equal(Unknown(CUBE), Unknown(CUBE))
    assert not planning_semantically_equal(Unknown(CUBE), Unknown(replace(CUBE, confidence=.7)))
    assert not planning_semantically_equal(queries()[0], queries()[1])
    assert planning_semantically_equal(None, None)


@pytest.mark.parametrize('confidence', [-.1, 1.1])
def test_invalid_confidence_cannot_be_normalized_into_accepted_geometry(confidence):
    query = queries()[2]
    invalid = replace(query, target=replace(CUBE, confidence=confidence))
    assert not planning_semantically_equal(query, invalid)


def test_actual_world_model_low_confidence_removal_remains_a_scene_change():
    world = WorldModel(WorldModelConfig('phineas', 'ferb'))
    world.update_world(WorldSnapshot(1.0, (CUBE,), ()))
    accepted = replace(queries()[0], cubes=world.all_cubes(1.0))
    world.update_world(WorldSnapshot(1.05, (replace(CUBE, confidence=0.0),), ()))
    filtered = replace(accepted, cubes=world.all_cubes(1.05))
    assert len(accepted.cubes) == 1 and filtered.cubes == ()
    assert not planning_semantically_equal(accepted, filtered)


@pytest.mark.parametrize('index,change', [
    (0, {'current_target_id':2}), (0, {'excluded_ids':frozenset({1})}),
    (0, {'config':replace(CONFIG.mission, robot_name='ferb')}),
    (1, {'peer_pose':POSE}), (1, {'navigation':replace(CONFIG.navigation, approach_offset_m=.15)}),
    (2, {'border_margin_m':.12}), (2, {'obstacles':((.8, .5, .2),)}),
    (3, {'reserve_m':.04}), (3, {'backoff_distance_m':.13}),
    (3, {'other_cubes':()}), (4, {'peer_obstacles':((.9, .2, .3),)}),
])
def test_query_nonconfidence_parameters_remain_semantic(index, change):
    query = queries()[index]
    assert not planning_semantically_equal(query, replace(query, **change))
