"""Tests for the /box/* endpoints with a fake Maestro (no hardware)."""
import json
import sys
from pathlib import Path

import pytest
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
sys.path.insert(0, str(Path(__file__).resolve().parent))
import audit_web  # noqa: E402
from audit_web import S  # noqa: E402
from .test_audit_web import MockHTTPHandler  # noqa: E402
from zone_arbiter import PerryState, ZoneArbiter  # noqa: E402

ARM_YAML = Path(__file__).resolve().parent.parent / "config" / "arm.yaml"
JOINTS = ("base", "hombro", "codo", "muneca", "giro")
MID_US = 1500.0


class FakeMaestro:
    def __init__(self):
        self.us = {c: MID_US for c in range(12)}
        self.sets = []
        self.closed = False

    def get_us(self, channel):
        return self.us[channel]

    def set_us(self, channel, us):
        self.sets.append((channel, us))
        self.us[channel] = us

    def wait(self, timeout=8.0):
        return True

    def is_moving(self):
        return False

    def close(self):
        self.closed = True


@pytest.fixture
def arm(monkeypatch, tmp_path):
    S.cfg = yaml.safe_load(ARM_YAML.read_text(encoding="utf-8"))
    S.arbiter = ZoneArbiter(initial_state=PerryState.STOP)
    S.running = False
    yaml_copy = tmp_path / "arm.yaml"
    yaml_copy.write_text(ARM_YAML.read_text(encoding="utf-8"), encoding="utf-8")
    monkeypatch.setattr(audit_web, "YAML", yaml_copy)
    fake = FakeMaestro()
    monkeypatch.setattr(audit_web, "open_arm", lambda cfg: fake)
    fake.yaml = yaml_copy
    yield fake
    S.running = False


def call(method, path, payload=None, client="127.0.0.1", headers=None):
    body = json.dumps(payload).encode() if payload is not None else b""
    h = MockHTTPHandler(method, path, body)
    h.headers.update({"Content-Type": "application/json", "Host": "localhost:8000"})
    h.headers.update(headers or {})
    h.client_address = (client, 1)
    if method == "GET":
        h.do_GET()
    else:
        h.do_POST()
    raw = h.wfile.getvalue()
    return h.responses[0], json.loads(raw) if raw else None


def ch(joint):
    return S.cfg["joints"][joint]["channel"]


def test_jog_moves_exactly_one_joint(arm):
    code, out = call("POST", "/box/jog", {"joint": "codo", "delta_us": 50})
    assert code == 200 and out["us"] == 1550 and not out["was_clamped"]
    assert arm.sets == [(ch("codo"), 1550)]
    assert arm.closed


def test_jog_respects_limits(arm):
    top = S.cfg["joints"]["base"]["max"]
    arm.us[ch("base")] = top - 10
    code, out = call("POST", "/box/jog", {"joint": "base", "delta_us": 50})
    assert code == 200 and out["was_clamped"] and out["us"] == top


def test_jog_validation(arm):
    assert call("POST", "/box/jog", {"joint": "nope", "delta_us": 10})[0] == 400
    assert call("POST", "/box/jog", {"joint": "base", "delta_us": 101})[0] == 400
    assert call("POST", "/box/jog", {"joint": "base", "delta_us": "x"})[0] == 400
    assert arm.sets == []


def test_save_writes_yaml_and_reloads(arm):
    for j, v in zip(JOINTS, (2000, 1300, 1100, 2000, 1447)):
        arm.us[ch(j)] = v
    code, _ = call("POST", "/box/save", {"name": "verde"})
    assert code == 200
    assert S.cfg["poses"]["verde"]["base"] == 2000
    saved = yaml.safe_load(arm.yaml.read_text(encoding="utf-8"))
    assert saved["poses"]["verde"]["codo"] == 1100
    assert arm.closed


def test_save_refuses_out_of_limits_or_zero(arm):
    original = ARM_YAML.read_text(encoding="utf-8")
    arm.us[ch("hombro")] = S.cfg["joints"]["hombro"]["max"] + 100
    assert call("POST", "/box/save", {"name": "verde"})[0] == 409
    arm.us[ch("hombro")] = 1300
    arm.us[ch("giro")] = 0
    assert call("POST", "/box/save", {"name": "verde"})[0] == 409
    assert arm.yaml.read_text(encoding="utf-8") == original


def test_save_unknown_box(arm):
    assert call("POST", "/box/save", {"name": "rojo"})[0] == 400


@pytest.mark.parametrize("path", ["/box/state", "/box/goto", "/box/jog", "/box/save", "/box/rest"])
def test_non_loopback_forbidden(arm, path):
    method = "GET" if path.endswith("state") else "POST"
    payload = {"name": "verde", "joint": "base", "delta_us": 1}
    assert call(method, path, payload, client="192.168.1.9")[0] == 403
    assert arm.sets == [] and not arm.closed


def test_running_refused(arm):
    S.running = True
    for path, payload in (
        ("/box/jog", {"joint": "base", "delta_us": 10}),
        ("/box/save", {"name": "verde"}),
        ("/box/rest", {}),
        ("/box/goto", {"name": "verde"}),
    ):
        assert call("POST", path, payload)[0] == 409
    assert arm.sets == []


def test_arbiter_busy_refused(arm):
    S.arbiter = ZoneArbiter(initial_state=PerryState.PICKING)
    assert call("POST", "/box/rest", {})[0] == 409


def test_not_energized_refused(arm):
    arm.us[ch("hombro")] = 0
    code, out = call("POST", "/box/jog", {"joint": "base", "delta_us": 10})
    assert code == 409 and "energizado" in out["error"]
    assert arm.sets == [] and arm.closed


def test_state(arm):
    code, out = call("GET", "/box/state")
    assert code == 200 and out["energized"]
    assert set(out["boxes"]) == {"amarillo", "verde"}
    assert set(out["current"]) == set(JOINTS)
    arm.us[ch("hombro")] = 0
    assert call("GET", "/box/state")[1]["current"] is None


def test_closed_on_error(arm, monkeypatch):
    def boom(*a, **k):
        raise RuntimeError("serial lost")

    monkeypatch.setattr(audit_web, "move_via_top", boom)
    code, out = call("POST", "/box/goto", {"name": "verde"})
    assert code == 500 and "serial lost" in out["error"]
    assert "Traceback" not in out["error"]
    assert arm.closed


def test_goto_and_rest_use_reach(arm, monkeypatch):
    calls = []
    monkeypatch.setattr(
        audit_web, "move_via_top", lambda m, c, p, precise_base: calls.append(p)
    )
    monkeypatch.setattr(audit_web, "go_rest", lambda m, c: calls.append("rest"))
    assert call("POST", "/box/goto", {"name": "amarillo"})[0] == 200
    assert call("POST", "/box/rest", {})[0] == 200
    assert calls[0] == S.cfg["poses"]["amarillo"] and calls[1] == "rest"


def test_open_failure_is_reported(arm, monkeypatch):
    def fail(cfg):
        raise OSError("COM8 busy")

    monkeypatch.setattr(audit_web, "open_arm", fail)
    code, out = call("POST", "/box/rest", {})
    assert code == 500 and "COM8" in out["error"]


def test_state_changing_get_is_rejected(arm):
    code, _ = call("GET", "/box/jog")
    assert code == 405 and arm.sets == []


def test_post_rejects_foreign_origin_host_and_content_type(arm):
    body = {"joint": "codo", "delta_us": 10}
    for bad in (
        {"Origin": "http://evil.example"},
        {"Host": "evil.example:8000"},
        {"Content-Type": "text/plain"},
    ):
        code, _ = call("POST", "/box/jog", body, headers=bad)
        assert code == 403
    assert arm.sets == []
