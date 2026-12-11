from dataclasses import replace

import pytest
from fleet_core.constants import DEFAULT_RECOVER_BACKUP_M, PlannerState
from fleet_core.navigation import NavigationConfig
from fleet_core.planner_broker import CooperativeHoldQuery, PlanningStatus
from fleet_core.planner_dispatcher import _execute_query
from fleet_core.state_machine import default_state_machine_config
from fleet_core.types import PlanSnapshot, Pose2D


def query():
    pose = Pose2D(0.2, 0.2, 0)
    peer = PlanSnapshot("phineas", PlannerState.PUSH, 1, pose, (), 0)
    return CooperativeHoldQuery(pose, pose, pose, peer, (), NavigationConfig(), 0)


@pytest.mark.parametrize("distance", [None, 0, 0.12, 0.18])
def test_should_dispatch_explicit_assumption_without_guessing(monkeypatch, distance):
    q = replace(query(), peer_release_distance_assumption_m=distance)
    received = {}

    def select(*args, **kwargs):
        received.update(kwargs)
        return q.current

    monkeypatch.setattr("fleet_core.planner_dispatcher.select_cooperative_hold", select)
    assert _execute_query(q) == (PlanningStatus.FEASIBLE, q.current)
    assert received["peer_release_distance_assumption_m"] == distance


@pytest.mark.parametrize("distance", [-0.01, float("nan"), float("inf")])
def test_should_reject_invalid_assumption(distance):
    with pytest.raises(ValueError):
        replace(query(), peer_release_distance_assumption_m=distance)
    with pytest.raises(ValueError):
        replace(default_state_machine_config("ferb"), peer_release_distance_assumption_m=distance)


def test_should_explicitly_declare_shared_default_but_allow_disabled_custom_config():
    cfg = default_state_machine_config("ferb")
    assert cfg.peer_release_distance_assumption_m == DEFAULT_RECOVER_BACKUP_M
    assert type(cfg)(mission=cfg.mission).peer_release_distance_assumption_m is None
    assert query().peer_release_distance_assumption_m is None
