"""Regression tests for executable nominal reapproach phases."""

import math
from dataclasses import FrozenInstanceError

import fleet_core.reapproach_transition as module
import pytest
from fleet_core.constants import ROBOT_CHASSIS_LENGTH_M, ROBOT_CHASSIS_WIDTH_M, CubeColor
from fleet_core.cube_guard import CubeEnvelopeConfig, is_cube_motion_safe, is_cube_pose_clear
from fleet_core.footprint import is_swept_footprint_inside
from fleet_core.reapproach_transition import ReapproachKind, plan_reapproach_transition
from fleet_core.types import CubeObservation, Pose2D, VelocityCmd


def scene():
    """Returns the first reproduced four-cube transition."""
    heading = -0.22671815171288046
    contact = 0.1106776695306637
    target = CubeObservation(2, CubeColor.BLUE, 0.86, 0.535, 1.0)
    start = Pose2D(0.86 - contact * math.cos(heading), 0.535 - contact * math.sin(heading), heading)
    goal = Pose2D(0.9899867367239363, 0.5869946946895745, -2.761086276477428)
    others = (
        CubeObservation(1, CubeColor.BLUE, 0.4229665096795997, 0.5355862623274804, 1.0),
        CubeObservation(3, CubeColor.YELLOW, 0.41591274034646114, 0.16402492436597554, 1.0),
        CubeObservation(4, CubeColor.YELLOW, 0.8228589605659412, 0.15906679665461035, 1.0),
        CubeObservation(5, CubeColor.RED, 0.06, 0.35, 1.0),
    )
    return start, target, goal, others


def test_reapproach_moves_before_turning_at_unsafe_top_retreat():
    start, target, goal, others = scene()
    stages = plan_reapproach_transition(
        start,
        target,
        goal,
        other_cubes=others,
        peer_obstacles=((0.135501, 0.135501, 0.2760020325),),
    )
    assert stages is not None
    assert tuple(stage.kind for stage in stages) == tuple(ReapproachKind)
    retreat, translation, rotation, ingress = stages
    assert translation.waypoints[-1] != retreat.waypoints[-1]
    assert rotation.start == translation.waypoints[-1]
    assert ingress.start == rotation.waypoints[-1]
    assert ingress.waypoints[-1] == goal
    assert all(p.theta_rad == start.theta_rad for p in translation.waypoints)
    with pytest.raises(FrozenInstanceError):
        rotation.start = start


def test_reapproach_rejects_peer_covering_entire_arena():
    start, target, goal, others = scene()
    assert (
        plan_reapproach_transition(
            start,
            target,
            goal,
            other_cubes=others,
            peer_obstacles=((0.5, 0.35, 2.0),),
        )
        is None
    )


@pytest.mark.parametrize("reserve", [0.029, float("nan")])
def test_reapproach_cannot_reduce_non_target_reserve(reserve):
    start, target, goal, others = scene()
    assert (
        plan_reapproach_transition(
            start,
            target,
            goal,
            other_cubes=others,
            reserve_m=reserve,
        )
        is None
    )


def test_reapproach_rejects_nonfinite_and_duplicate_observations():
    start, target, goal, others = scene()
    assert (
        plan_reapproach_transition(
            Pose2D(float("nan"), 0.0, 0.0),
            target,
            goal,
            other_cubes=others,
        )
        is None
    )
    assert plan_reapproach_transition(start, target, goal, other_cubes=(*others, target)) is None


def test_reapproach_is_deterministic_and_returns_no_motion_commands():
    start, target, goal, others = scene()
    first = plan_reapproach_transition(start, target, goal, other_cubes=others)
    assert first == plan_reapproach_transition(start, target, goal, other_cubes=others)
    assert first is not None
    assert not hasattr(first[0], "cmd_vel")


def test_every_returned_stage_passes_whole_sweep_guards():

    start, target, goal, others = scene()
    stages = plan_reapproach_transition(start, target, goal, other_cubes=others)
    assert stages is not None
    reserved = CubeEnvelopeConfig(
        ROBOT_CHASSIS_LENGTH_M / 2,
        ROBOT_CHASSIS_WIDTH_M / 2,
        position_uncertainty_m=0.03,
    )
    exact = CubeEnvelopeConfig(ROBOT_CHASSIS_LENGTH_M / 2, ROBOT_CHASSIS_WIDTH_M / 2)
    for stage in stages:
        current = stage.start
        for end in stage.waypoints:
            dx, dy = end.x_m - current.x_m, end.y_m - current.y_m
            c, s = math.cos(current.theta_rad), math.sin(current.theta_rad)
            cmd = VelocityCmd(
                c * dx + s * dy,
                -s * dx + c * dy,
                math.remainder(end.theta_rad - current.theta_rad, math.tau),
            )
            assert is_cube_pose_clear(current, cubes=(target,), config=exact)
            assert is_swept_footprint_inside(current, cmd, 1.0)
            assert is_cube_motion_safe(current, cmd, 1.0, cubes=others, config=reserved)
            assert is_cube_motion_safe(current, cmd, 1.0, cubes=(target,), config=exact)
            current = end


def test_backoff_blocked_by_non_target_cube_rejects_entire_proposal():
    start, target, goal, others = scene()
    obstacle = CubeObservation(
        99,
        CubeColor.RED,
        start.x_m - 0.18 * math.cos(start.theta_rad),
        start.y_m - 0.18 * math.sin(start.theta_rad),
        1.0,
    )
    assert plan_reapproach_transition(start, target, goal, other_cubes=(*others, obstacle)) is None


def test_no_staging_candidate_uses_unbounded_search(monkeypatch):

    start, target, goal, others = scene()
    calls = []

    def no_route(*args, **kwargs):
        calls.append((args, kwargs))
        return ()

    monkeypatch.setattr(module, "search_grid_transit", no_route)
    assert plan_reapproach_transition(start, target, goal, other_cubes=others) is None
    assert 0 < len(calls) <= 2 * module.MAX_STAGING_CANDIDATES


def test_transition_rejects_initial_target_body_overlap_even_if_backoff_separates():
    start, target, goal, others = scene()
    penetrating = Pose2D(
        target.x_m - 0.08 * math.cos(start.theta_rad),
        target.y_m - 0.08 * math.sin(start.theta_rad),
        start.theta_rad,
    )
    assert plan_reapproach_transition(penetrating, target, goal, other_cubes=others) is None


def test_plan_wrapper_validates_phase_geometry_and_continuity():
    start, target, goal, others = scene()
    stages = plan_reapproach_transition(start, target, goal, other_cubes=others)
    plan = module.ReapproachPlan(stages)
    assert plan.stages == stages
    with pytest.raises(FrozenInstanceError):
        plan.stages = ()
    with pytest.raises(ValueError):
        module.ReapproachPlan(stages[::-1])
    with pytest.raises(ValueError):
        module.ReapproachPlan(list(stages))
    broken = module.ReapproachStage(ReapproachKind.ROTATE, start, stages[2].waypoints)
    with pytest.raises(ValueError):
        module.ReapproachPlan((*stages[:2], broken, stages[3]))


def test_released_replan_does_not_backoff_twice():
    start, target, goal, others = scene()
    first = plan_reapproach_transition(start, target, goal, other_cubes=others)
    released = first[0].waypoints[-1]
    second = plan_reapproach_transition(
        released,
        target,
        goal,
        other_cubes=others,
        backoff_distance_m=0.0,
    )
    assert second is not None
    assert second[0].start == second[0].waypoints[-1] == released
    module.ReapproachPlan(second)


@pytest.mark.parametrize("distance", [-0.1, float("nan"), float("inf")])
def test_invalid_backoff_fails_closed(distance):
    start, target, goal, others = scene()
    assert (
        plan_reapproach_transition(
            start,
            target,
            goal,
            other_cubes=others,
            backoff_distance_m=distance,
        )
        is None
    )


def test_public_validator_checks_actual_rotation_and_entire_translation():
    start, target, goal, others = scene()
    stages = plan_reapproach_transition(start, target, goal, other_cubes=others)
    for stage in stages:
        pose = stage.start
        for end in stage.waypoints:
            assert module.is_reapproach_leg_safe(
                pose,
                end,
                kind=stage.kind,
                target=target,
                other_cubes=others,
            )
            pose = end
    retreat = stages[0].waypoints[-1]
    assert not module.is_reapproach_leg_safe(
        retreat,
        Pose2D(retreat.x_m, retreat.y_m, goal.theta_rad),
        kind=ReapproachKind.ROTATE,
        target=target,
        other_cubes=others,
    )
    assert not module.is_reapproach_leg_safe(
        start,
        goal,
        kind=ReapproachKind.TRANSLATE_TO_TURN,
        target=target,
        other_cubes=others,
    )


def test_public_validator_rejects_blocking_cube_peer_and_nonfinite():
    start, target, goal, others = scene()
    end = Pose2D(
        start.x_m - 0.02 * math.cos(start.theta_rad),
        start.y_m - 0.02 * math.sin(start.theta_rad),
        start.theta_rad,
    )
    assert not module.is_reapproach_leg_safe(
        start,
        end,
        kind=ReapproachKind.BACKOFF,
        target=target,
        other_cubes=others,
        peer_obstacles=((start.x_m, start.y_m, 0.3),),
    )
    assert not module.is_reapproach_leg_safe(
        start,
        end,
        kind=ReapproachKind.BACKOFF,
        target=target,
        other_cubes=others,
        reserve_m=float("nan"),
    )


@pytest.mark.parametrize(
    "kind,end",
    [
        (ReapproachKind.ROTATE, Pose2D(0.6, 0.35, 1.0)),
        (ReapproachKind.BACKOFF, Pose2D(0.6, 0.35, 0.0)),
        (ReapproachKind.BACKOFF, Pose2D(0.4, 0.36, 0.0)),
        (ReapproachKind.TARGET_INGRESS, Pose2D(0.6, 0.35, 0.1)),
    ],
)
def test_public_validator_rejects_mixed_or_inconsistent_phase_motion(kind, end):
    target = CubeObservation(1, CubeColor.BLUE, 0.9, 0.5, 1.0)
    assert not module.is_reapproach_leg_safe(
        Pose2D(0.5, 0.35, 0.0),
        end,
        kind=kind,
        target=target,
        other_cubes=(),
    )


def test_public_validator_checks_obstacle_between_clear_endpoints():
    target = CubeObservation(1, CubeColor.BLUE, 0.9, 0.5, 1.0)
    obstacle = CubeObservation(2, CubeColor.YELLOW, 0.5, 0.35, 1.0)
    assert not module.is_reapproach_leg_safe(
        Pose2D(0.3, 0.35, 0.0),
        Pose2D(0.7, 0.35, 0.0),
        kind=ReapproachKind.TRANSLATE_TO_TURN,
        target=target,
        other_cubes=(obstacle,),
    )


def test_wrapper_rejects_nonfinite_pose_and_mixed_rotation_translation():
    start, target, goal, others = scene()
    stages = plan_reapproach_transition(start, target, goal, other_cubes=others)
    for endpoint in (Pose2D(float("nan"), 0.35, 0.0), Pose2D(0.2, 0.35, 1.0)):
        bad = module.ReapproachStage(ReapproachKind.ROTATE, stages[2].start, (endpoint,))
        with pytest.raises(ValueError):
            module.ReapproachPlan((*stages[:2], bad, stages[3]))
