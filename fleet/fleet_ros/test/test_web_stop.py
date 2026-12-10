"""Exercises the real HTTP handler using in-memory streams, never sockets."""

import importlib.util
import io
import json
from http import HTTPStatus
from pathlib import Path

import pytest
from fleet_core.stop_gate import StopGate


def make_handler(path, payload):
    source = Path(__file__).resolve().parents[1] / "fleet_ros" / "web_server.py"
    spec = importlib.util.spec_from_file_location("web_stop_test", source)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    server = module.CollectorWebServer.__new__(module.CollectorWebServer)
    calls = []
    server._get_status = lambda: {}
    server._on_cmd = lambda *args: calls.append("move")
    server._on_mode = lambda _: calls.append("mode")
    server._stop_gate = StopGate(
        on_stop=lambda: calls.append("stop"), on_mode=server._on_mode, on_cmd=server._on_cmd
    )
    handler = server._build_handler().__new__(server._build_handler())
    body = json.dumps(payload).encode()
    handler.path = path
    handler.headers = {"Content-Length": str(len(body))}
    handler.rfile = io.BytesIO(body)
    handler.wfile = io.BytesIO()
    status = []
    handler.send_response = status.append
    handler.send_header = lambda *args: None
    handler.end_headers = lambda: None
    handler.send_error = status.append
    return handler, server, calls, status


def test_should_stop_without_token_when_stop_endpoint_is_called():
    handler, server, calls, status = make_handler("/api/stop", {})
    handler.do_POST()
    assert status == [HTTPStatus.OK]
    assert calls == ["stop"]
    assert server._stop_gate.status()["stop_latched"]


@pytest.mark.parametrize("payload", [{"auto": True}, {"auto": "false"}])
def test_should_not_enable_when_mode_request_is_untrusted(payload):
    handler, _, calls, status = make_handler("/api/mode", payload)
    handler.do_POST()
    assert status[0] in (HTTPStatus.CONFLICT, HTTPStatus.BAD_REQUEST)
    assert calls == []


@pytest.mark.parametrize("error_type", [OSError, RuntimeError])
def test_should_not_acknowledge_stop_when_hardware_write_fails(error_type):
    handler, server, _, status = make_handler("/api/stop", {})

    def fail():
        raise error_type("Injected wheel write failure")

    server._stop_gate._on_stop = fail
    handler.do_POST()
    assert status == [HTTPStatus.SERVICE_UNAVAILABLE]
    assert server._stop_gate.status()["stop_latched"]


def test_should_stop_legacy_client_when_zero_command_has_no_token():
    handler, _, calls, status = make_handler("/api/cmd", {"vx": 0})
    handler.do_POST()
    assert calls == ["stop"]
    assert status == [HTTPStatus.OK]


def test_should_reject_nonfinite_velocity_when_command_is_sent():
    handler, _, calls, status = make_handler("/api/cmd", {"vx": float("nan")})
    handler.do_POST()
    assert calls == []
    assert status == [HTTPStatus.BAD_REQUEST]
