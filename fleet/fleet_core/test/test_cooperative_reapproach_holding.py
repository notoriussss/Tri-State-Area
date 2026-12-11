"""Conditional holding proposals for explicit release/reapproach topology."""

from dataclasses import replace

import fleet_core.cooperative_holding as holding
import pytest
from fleet_core.constants import CubeColor, PlannerState
from fleet_core.navigation import NavigationConfig
from fleet_core.types import CubeObservation, PlanSnapshot, Pose2D


def scene():
    peer = Pose2D(0.5738422556436126, 0.43132972934120006, -2.5449570302489724)
    goal = Pose2D(0.3447065384454722, 0.3406287025644521, 0.2131626789998431)
    plan = PlanSnapshot("phineas", PlannerState.PUSH, 2, goal, ((peer.x_m, peer.y_m),), 24.8)
    cubes = (
        CubeObservation(2, CubeColor.BLUE, 0.48153788102121164, 0.3702459895590545, 1.0),
        CubeObservation(1, CubeColor.BLUE, 0.4229665096795997, 0.5355862623274804, 1.0),
        CubeObservation(4, CubeColor.YELLOW, 0.8228589605659412, 0.15906679665461035, 1.0),
        CubeObservation(5, CubeColor.RED, 0.06, 0.35, 1.0),
    )
    return dict(
        own_pose=Pose2D(0.14652584018974504, 0.13869746869085656, 0.0),
        current=Pose2D(0.13550101625596433, 0.13550101625596433, 0.0),
        peer_pose=peer,
        peer_plan=plan,
        cubes=cubes,
        navigation=NavigationConfig(),
        now_s=24.8,
    )


def test_explicit_assumption_selects_arrival_disk_safe_upper_hold():
    inputs = scene()
    assert holding.select_cooperative_hold(**inputs) == inputs["current"]
    result = holding.select_cooperative_hold(**inputs, peer_release_distance_assumption_m=0.12)
    assert result == Pose2D(0.13550101625596433, 0.5644989837440356, 0.0)


def test_fallback_uses_full_arrival_disk_and_at_most_one_search(monkeypatch):
    calls = []

    def failed(*args, **kwargs):
        calls.append((args, kwargs))

    monkeypatch.setattr(holding, "plan_reapproach_transition", failed)
    inputs = scene()
    assert (
        holding.select_cooperative_hold(**inputs, peer_release_distance_assumption_m=0.12)
        == inputs["current"]
    )
    assert len(calls) == 1
    assert calls[0][1]["peer_obstacles"][0][2] >= holding.HOLD_PEER_CLEARANCE_M + 0.03
    assert calls[0][1]["backoff_distance_m"] == 0.12


@pytest.mark.parametrize("assumption", [None, -0.01, float("nan"), float("inf")])
def test_invalid_or_missing_assumption_never_runs_advanced_fallback(monkeypatch, assumption):
    def forbidden(*args, **kwargs):
        raise AssertionError("No authorized assumption")

    monkeypatch.setattr(holding, "plan_reapproach_transition", forbidden)
    inputs = scene()
    assert (
        holding.select_cooperative_hold(**inputs, peer_release_distance_assumption_m=assumption)
        == inputs["current"]
    )


@pytest.mark.parametrize("case", ["stale", "wait", "duplicate", "wrong_color", "bad_stance"])
def test_fallback_requires_fresh_push_unique_valid_target_and_actual_next_stance(monkeypatch, case):
    def forbidden(*args, **kwargs):
        raise AssertionError("Invalid explicit peer intent")

    monkeypatch.setattr(holding, "plan_reapproach_transition", forbidden)
    inputs = scene()
    peer = inputs["peer_plan"]
    if case == "stale":
        inputs["now_s"] += 1.0
    if case == "wait":
        inputs["peer_plan"] = replace(peer, state=PlannerState.WAIT)
    if case == "duplicate":
        inputs["cubes"] += (inputs["cubes"][0],)
    if case == "wrong_color":
        inputs["cubes"] = (replace(inputs["cubes"][0], color=CubeColor.RED), *inputs["cubes"][1:])
    if case == "bad_stance":
        inputs["peer_plan"] = replace(peer, target_pose=replace(peer.target_pose, theta_rad=0.0))
    holding.select_cooperative_hold(**inputs, peer_release_distance_assumption_m=0.12)


def test_ordinary_peer_route_takes_priority_without_expensive_fallback(monkeypatch):
    def forbidden(*args, **kwargs):
        raise AssertionError("Ordinary route already proves the candidate")

    monkeypatch.setattr(holding, "plan_reapproach_transition", forbidden)
    monkeypatch.setattr(holding, "plan_fixed_yaw_ingress", lambda *a, **kw: ((0.5, 0.35),))
    inputs = scene()
    assert (
        holding.select_cooperative_hold(**inputs, peer_release_distance_assumption_m=0.12)
        != inputs["current"]
    )


def test_full_arrival_disk_cannot_be_ignored_for_near_wall_hold(monkeypatch):
    def forbidden(*args, **kwargs):
        raise AssertionError("Unsafe arrival region cannot consume fallback")

    monkeypatch.setattr(holding, "plan_reapproach_transition", forbidden)
    monkeypatch.setattr(
        holding, "cooperative_hold_candidates", lambda inset: (Pose2D(0.11, 0.59, 0.0),)
    )
    monkeypatch.setattr(holding, "plan_fixed_yaw_ingress", lambda *a, **kw: ())
    inputs = scene()
    assert (
        holding.select_cooperative_hold(**inputs, peer_release_distance_assumption_m=0.12)
        == inputs["current"]
    )
