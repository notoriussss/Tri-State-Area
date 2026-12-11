"""Manual zone enable must share fresh-image large-object protection."""

import sys
from pathlib import Path
from unittest.mock import MagicMock

import pytest
import yaml

EXPECTED_CLEARANCE_CHECKS = 2

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
import audit_web  # noqa: E402
from audit_web import S  # noqa: E402
from vision import TopCamera  # noqa: E402
from zone_arbiter import PerryState, ZoneArbiter  # noqa: E402

from .test_audit_web import MockHTTPHandler  # noqa: E402
from .test_fleet_step import BIG, EMPTY  # noqa: E402
from .test_stale_camera import capture  # noqa: E402
from .test_zone_clear import IMAGES_CORNERS_PX  # noqa: E402


@pytest.fixture(autouse=True)
def state(monkeypatch):
    """Provides real image fixtures with fake arm access only."""
    S.cfg = yaml.safe_load((HERE.parent / "config" / "arm.yaml").read_text(encoding="utf-8"))
    S.cfg["camera"]["corners_px"] = IMAGES_CORNERS_PX
    S.arbiter = ZoneArbiter(initial_state=PerryState.STOP)
    S.running = False
    S.log = []
    S.cam = MagicMock()
    S.cam.frame.return_value = EMPTY.copy()
    S.cam.find_cubes.return_value = ([], None)
    arm = MagicMock()
    monkeypatch.setattr(audit_web, "open_arm", arm)
    monkeypatch.setattr(audit_web, "ensure_parked", lambda *args: True)
    monkeypatch.setattr("reach.is_energized", lambda *args: True)
    yield arm
    S.cam = None


def enable():
    """Runs the actual manual enable handler without a server."""
    handler = MockHTTPHandler("POST", "/enable_zone")
    handler.do_POST()
    return handler


def test_should_deny_large_object_without_opening_arm_or_granting_peer(state):
    """Rejects a large object before any arm access or peer grant."""
    S.cam.frame.return_value = BIG.copy()
    handler = enable()
    assert handler.responses == [400]
    state.assert_not_called()
    assert S.arbiter.state is PerryState.STOP
    assert not S.arbiter.request_zone("ferb")[0]


@pytest.mark.parametrize("age_s,running", [(5.0, True), (0.1, False)])
def test_should_deny_actual_stale_or_closed_capture_without_arm(state, age_s, running):
    """Uses the actual camera freshness contract without a device."""
    camera = TopCamera.__new__(TopCamera)
    camera.cam = capture(age_s, running)
    camera.find_cubes = lambda *args: ([], None)
    S.cam = camera
    assert enable().responses == [503]
    state.assert_not_called()
    assert S.arbiter.state is PerryState.STOP


def test_should_deny_missing_frame_instead_of_treating_zero_cubes_as_clear(state):
    """Rejects absent imagery even when cube detection says empty."""
    S.cam.frame.return_value = None
    assert enable().responses == [503]
    state.assert_not_called()


def test_should_accept_clear_image_and_verify_again_after_parking(state):
    """Requires fresh clearance both before and after parking."""
    camera = S.cam
    assert enable().responses == [200]
    assert camera.frame.call_count == EXPECTED_CLEARANCE_CHECKS
    assert camera.find_cubes.call_count == EXPECTED_CLEARANCE_CHECKS
    assert S.arbiter.state is PerryState.FREE
    assert S.arbiter.request_zone("ferb")[0]


@pytest.mark.parametrize("later", [BIG, RuntimeError("Frame became stale during parking")])
def test_should_not_enable_using_image_from_before_parking(state, later):
    """Rejects a newly occupied or stale scene after arm parking."""
    S.cam.frame.side_effect = [EMPTY.copy(), later]
    assert enable().responses[-1] in (400, 503)
    assert state.call_count == 1
    assert S.arbiter.state is not PerryState.FREE
    assert not S.arbiter.request_zone("ferb")[0]


def test_should_suspend_existing_free_grants_during_failed_verification(state):
    """Prevents a previously FREE zone from remaining grantable on failure."""
    S.arbiter.set_state(PerryState.FREE, parked_ok=True)
    S.cam.frame.return_value = BIG.copy()
    assert enable().responses == [400]
    assert S.arbiter.state is not PerryState.FREE
    assert not S.arbiter.request_zone("ferb")[0]
    state.assert_not_called()


def test_should_not_override_an_active_collector_lease(state):
    """Prevents manual enable from discarding an active collector reservation."""
    S.arbiter.set_state(PerryState.FREE, parked_ok=True)
    assert S.arbiter.request_zone("ferb")[0]
    assert enable().responses == [400]
    assert S.arbiter.state is PerryState.RECEIVING
    assert S.arbiter.holder == "ferb"
    state.assert_not_called()


@pytest.mark.parametrize("phase", [PerryState.SCANNING, PerryState.PICKING, PerryState.DROPPING])
def test_should_not_override_active_arbiter_work_even_if_panel_flag_is_false(state, phase):
    """Rejects active arbiter work independently of the panel running flag."""
    S.arbiter.set_state(phase)
    assert enable().responses == [400]
    assert S.arbiter.state is phase
    state.assert_not_called()


def test_should_not_enable_if_sorting_starts_during_parking(state, monkeypatch):
    """Preserves a concurrent active state instead of forcing it to FREE."""
    def park(*args):
        S.arbiter.set_state(PerryState.SCANNING)
        return True

    monkeypatch.setattr(audit_web, "ensure_parked", park)
    assert enable().responses == [409]
    assert S.arbiter.state is PerryState.SCANNING
    assert not S.arbiter.request_zone("ferb")[0]
