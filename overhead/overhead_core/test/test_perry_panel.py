"""Unit tests for the Perry simulator HTTP panel server."""

import json
import threading
import urllib.error
import urllib.request
from collections.abc import Iterator
from contextlib import contextmanager
from typing import Any

import pytest
from overhead_core.constants import (
    ERR_PANEL_EXPECTED_OBJECT,
    ERR_PANEL_INVALID_COLOR,
    ERR_PANEL_INVALID_JSON,
    ERR_PANEL_INVALID_MODE,
    ERR_PANEL_INVALID_PARKED_OK,
    ERR_PANEL_INVALID_ROBOT,
    ERR_PANEL_INVALID_STATE,
    ERR_PANEL_INVALID_ZONE_CUBES,
    ERR_PANEL_UNKNOWN_COMMAND,
    PERRY_SIM_EVENT_LOG_MAXLEN,
    PERRY_SIM_PANEL_EVENT_LIMIT,
    CubeColor,
    PerryEventKind,
    PerryPanelCommand,
    PerrySimMode,
    PerryState,
    RobotName,
)
from overhead_core.perry_panel import (
    PerryPanelHandlers,
    PerryPanelServer,
    create_perry_panel_server,
)
from overhead_core.perry_sim import (
    PerryEvent,
    PerrySimSnapshot,
)


def _make_fake_snapshot(event_count: int = 35) -> PerrySimSnapshot:
    """Builds a synthetic PerrySimSnapshot without touching PerrySimulator."""
    events = tuple(
        PerryEvent(
            timestamp=float(idx),
            kind=PerryEventKind.DELIVERY_ADDED,
            robot=RobotName.PHINEAS.value,
            detail=f"ev-{idx}",
        )
        for idx in range(event_count)
    )
    return PerrySimSnapshot(
        mode=PerrySimMode.AUTO,
        state=PerryState.FREE,
        holder="",
        lease_remaining_s=0.0,
        occupant_msg="",
        gate_closed=False,
        zone_cubes=1,
        parked_ok=True,
        carrying=False,
        queue=(RobotName.FERB.value,),
        delivered_by_color={
            CubeColor.BLUE.value: 2,
            CubeColor.YELLOW.value: 1,
            CubeColor.RED.value: 0,
        },
        delivered_total=3,
        events=events,
    )


def _make_recording_handlers() -> tuple[PerryPanelHandlers, list[tuple[str, Any]]]:
    """Builds PerryPanelHandlers that append each validated call to a list."""
    calls: list[tuple[str, Any]] = []
    handlers = PerryPanelHandlers(
        set_mode=lambda mode: calls.append(("set_mode", mode)),
        set_state=lambda state: calls.append(("set_state", state)),
        set_zone_cubes=lambda count: calls.append(("set_zone_cubes", count)),
        force_grant=lambda robot: calls.append(("force_grant", robot)),
        force_release=lambda: calls.append(("force_release", None)),
        add_delivery=lambda color: calls.append(("add_delivery", color)),
        set_parked_ok=lambda parked: calls.append(("set_parked_ok", parked)),
    )
    return handlers, calls


@contextmanager
def _running_panel(
    state_provider: Any = _make_fake_snapshot,
) -> Iterator[tuple[PerryPanelServer, list[tuple[str, Any]]]]:
    """Starts a PerryPanelServer on 127.0.0.1 port 0 and shuts it down on exit."""
    handlers, calls = _make_recording_handlers()
    server = create_perry_panel_server(
        "127.0.0.1",
        0,
        state_provider=state_provider,
        handlers=handlers,
    )
    thread = threading.Thread(
        target=server.serve_forever,
        daemon=True,
    )
    thread.start()
    try:
        yield server, calls
    finally:
        server.stop()
        thread.join(timeout=2.0)


def _post_json(
    port: int,
    raw_body: bytes,
) -> tuple[int, dict[str, Any]]:
    """Sends a POST /api/command request and returns (status_code, decoded_json)."""
    req = urllib.request.Request(
        f"http://127.0.0.1:{port}/api/command",
        data=raw_body,
        headers={"Content-Type": "application/json"},
        method="POST",
    )
    try:
        with urllib.request.urlopen(req) as resp:
            return resp.status, json.loads(resp.read().decode("utf-8"))
    except urllib.error.HTTPError as exc:
        return exc.code, json.loads(exc.read().decode("utf-8"))


def test_should_serve_dark_panel_html_when_get_root() -> None:
    with _running_panel() as (server, _calls):
        port = server.server_address[1]
        with urllib.request.urlopen(f"http://127.0.0.1:{port}/") as resp:
            status = resp.status
            content_type = resp.headers.get("Content-Type", "")
            body = resp.read().decode("utf-8")

    assert status == 200
    assert "text/html" in content_type
    assert "/api/state" in body
    assert "/api/command" in body
    assert "Perry Simulator" in body


def test_should_return_serialized_state_and_last_30_events_when_get_api_state() -> None:
    provider = lambda: _make_fake_snapshot(PERRY_SIM_EVENT_LOG_MAXLEN)  # noqa: E731
    with _running_panel(provider) as (server, _calls):
        port = server.server_address[1]
        with urllib.request.urlopen(f"http://127.0.0.1:{port}/api/state") as resp:
            status = resp.status
            data = json.loads(resp.read().decode("utf-8"))

    assert status == 200
    assert data["mode"] == PerrySimMode.AUTO.value
    assert data["state"] == PerryState.FREE.value
    assert data["holder"] == ""
    assert data["lease_remaining_s"] == 0.0
    assert data["occupant_msg"] == ""
    assert data["gate_closed"] is False
    assert data["zone_cubes"] == 1
    assert data["parked_ok"] is True
    assert data["queue"] == [RobotName.FERB.value]
    assert data["delivered_total"] == 3
    assert data["delivered_by_color"] == {
        CubeColor.BLUE.value: 2,
        CubeColor.YELLOW.value: 1,
        CubeColor.RED.value: 0,
    }
    assert len(data["events"]) == PERRY_SIM_PANEL_EVENT_LIMIT
    assert data["events"][0]["detail"] == "ev-70"
    assert data["events"][-1]["detail"] == "ev-99"


@pytest.mark.parametrize(
    ("payload", "expected_call"),
    [
        (
            {"command": PerryPanelCommand.SET_MODE.value, "mode": "manual"},
            ("set_mode", PerrySimMode.MANUAL),
        ),
        (
            {"command": PerryPanelCommand.SET_STATE.value, "state": "picking"},
            ("set_state", PerryState.PICKING),
        ),
        (
            {"command": PerryPanelCommand.SET_ZONE_CUBES.value, "zone_cubes": 3},
            ("set_zone_cubes", 3),
        ),
        (
            {"command": PerryPanelCommand.FORCE_GRANT.value, "robot": "Phineas"},
            ("force_grant", RobotName.PHINEAS.value),
        ),
        (
            {"command": PerryPanelCommand.FORCE_RELEASE.value},
            ("force_release", None),
        ),
        (
            {"command": PerryPanelCommand.ADD_DELIVERY.value, "color": "YELLOW"},
            ("add_delivery", CubeColor.YELLOW),
        ),
        (
            {"command": PerryPanelCommand.SET_PARKED_OK.value, "parked_ok": False},
            ("set_parked_ok", False),
        ),
    ],
)
def test_should_invoke_expected_callable_when_post_command_is_valid(
    payload: dict[str, Any],
    expected_call: tuple[str, Any],
) -> None:
    with _running_panel() as (server, calls):
        port = server.server_address[1]
        status, body = _post_json(
            port,
            json.dumps(payload).encode("utf-8"),
        )

    assert status == 200
    assert body["ok"] is True
    assert calls == [expected_call]


@pytest.mark.parametrize(
    ("raw_body", "expected_error"),
    [
        (
            b"{not json",
            ERR_PANEL_INVALID_JSON,
        ),
        (
            b"[1, 2, 3]",
            ERR_PANEL_EXPECTED_OBJECT,
        ),
        (
            json.dumps({"command": "fly_away"}).encode("utf-8"),
            ERR_PANEL_UNKNOWN_COMMAND,
        ),
        (
            json.dumps({"command": "set_mode", "mode": "turbo"}).encode("utf-8"),
            ERR_PANEL_INVALID_MODE,
        ),
        (
            json.dumps({"command": "set_state", "state": "DANCE"}).encode("utf-8"),
            ERR_PANEL_INVALID_STATE,
        ),
        (
            json.dumps({"command": "set_zone_cubes", "zone_cubes": -1}).encode("utf-8"),
            ERR_PANEL_INVALID_ZONE_CUBES,
        ),
        (
            json.dumps({"command": "set_zone_cubes", "zone_cubes": True}).encode("utf-8"),
            ERR_PANEL_INVALID_ZONE_CUBES,
        ),
        (
            json.dumps({"command": "force_grant", "robot": "candace"}).encode("utf-8"),
            ERR_PANEL_INVALID_ROBOT,
        ),
        (
            json.dumps({"command": "add_delivery", "color": "purple"}).encode("utf-8"),
            ERR_PANEL_INVALID_COLOR,
        ),
        (
            json.dumps({"command": "set_parked_ok", "parked_ok": "yes"}).encode("utf-8"),
            ERR_PANEL_INVALID_PARKED_OK,
        ),
    ],
)
def test_should_return_400_with_error_constant_when_post_command_is_invalid(
    raw_body: bytes,
    expected_error: str,
) -> None:
    with _running_panel() as (server, calls):
        port = server.server_address[1]
        status, body = _post_json(
            port,
            raw_body,
        )

    assert status == 400
    assert body["ok"] is False
    assert body["error"] == expected_error
    assert calls == []
