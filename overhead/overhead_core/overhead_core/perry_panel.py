"""Standalone ThreadingHTTPServer serving the Perry simulator puppeteer panel."""

import json
import logging
from collections.abc import Callable
from dataclasses import dataclass
from http import HTTPStatus
from http.server import (
    BaseHTTPRequestHandler,
    ThreadingHTTPServer,
)
from pathlib import Path
from typing import Any
from urllib.parse import urlparse

from overhead_core.constants import (
    CACHE_CONTROL_NO_CACHE,
    CONTENT_TYPE_HTML,
    CONTENT_TYPE_JSON,
    DEFAULT_WEB_HOST,
    ERR_PANEL_BODY_TOO_LARGE,
    ERR_PANEL_COMMAND_FAILED,
    ERR_PANEL_EXPECTED_OBJECT,
    ERR_PANEL_INVALID_COLOR,
    ERR_PANEL_INVALID_CONTENT_LENGTH,
    ERR_PANEL_INVALID_JSON,
    ERR_PANEL_INVALID_MODE,
    ERR_PANEL_INVALID_PARKED_OK,
    ERR_PANEL_INVALID_ROBOT,
    ERR_PANEL_INVALID_STATE,
    ERR_PANEL_INVALID_ZONE_CUBES,
    ERR_PANEL_UNKNOWN_COMMAND,
    HTTP_PATH_INDEX,
    PERRY_PANEL_FLOAT_PRECISION,
    PERRY_PANEL_HTML_FILENAME,
    PERRY_PANEL_MAX_BODY_BYTES,
    PERRY_PANEL_PATH_COMMAND,
    PERRY_PANEL_PATH_STATE,
    PERRY_PANEL_PORT,
    PERRY_SIM_PANEL_EVENT_LIMIT,
    PERRY_SIM_ZERO_CUBES,
    STATIC_DIR_NAME,
    CubeColor,
    PerryPanelCommand,
    PerrySimMode,
    PerryState,
    RobotName,
)
from overhead_core.perry_sim import PerrySimSnapshot

LOGGER = logging.getLogger(__name__)


@dataclass(frozen=True)
class PerryPanelHandlers:
    """Typed callbacks invoked by PerryPanelServer for validated panel commands."""

    set_mode: Callable[[PerrySimMode], None]
    set_state: Callable[[PerryState], None]
    set_zone_cubes: Callable[[int], None]
    force_grant: Callable[[str], None]
    force_release: Callable[[], None]
    add_delivery: Callable[[CubeColor], None]
    set_parked_ok: Callable[[bool], None]


StateProvider = Callable[[], PerrySimSnapshot | dict[str, Any]]


def _load_panel_html() -> bytes:
    """Loads the static Perry panel HTML page as UTF-8 bytes."""
    html_path = Path(__file__).parent / STATIC_DIR_NAME / PERRY_PANEL_HTML_FILENAME
    return html_path.read_bytes()


def _serialize_state(raw_state: PerrySimSnapshot | dict[str, Any]) -> dict[str, Any]:
    """Converts a PerrySimSnapshot or state dict into a JSON-ready dictionary."""
    if isinstance(raw_state, dict):
        return raw_state

    recent_events = raw_state.events[-PERRY_SIM_PANEL_EVENT_LIMIT:]
    return {
        "mode": raw_state.mode.value,
        "state": raw_state.state.value,
        "holder": raw_state.holder,
        "lease_remaining_s": round(
            raw_state.lease_remaining_s,
            PERRY_PANEL_FLOAT_PRECISION,
        ),
        "occupant_msg": raw_state.occupant_msg,
        "gate_closed": raw_state.gate_closed,
        "zone_cubes": raw_state.zone_cubes,
        "parked_ok": raw_state.parked_ok,
        "carrying": raw_state.carrying,
        "queue": list(raw_state.queue),
        "delivered_by_color": dict(raw_state.delivered_by_color),
        "delivered_total": raw_state.delivered_total,
        "events": [
            {
                "timestamp": round(
                    event.timestamp,
                    PERRY_PANEL_FLOAT_PRECISION,
                ),
                "kind": event.kind.value,
                "robot": event.robot,
                "detail": event.detail,
            }
            for event in recent_events
        ],
    }


def _parse_enum_arg[EnumT](
    raw_value: Any,
    enum_cls: type[EnumT],
    error_message: str,
    *,
    transform: Callable[[str], str],
) -> EnumT:
    """Parses a string argument into an enum member or raises ValueError."""
    if not isinstance(raw_value, str):
        raise ValueError(error_message)

    try:
        return enum_cls(transform(raw_value.strip()))  # type: ignore[call-arg]
    except ValueError as exc:
        raise ValueError(error_message) from exc


def _exec_set_mode(
    payload: dict[str, Any],
    handlers: PerryPanelHandlers,
) -> None:
    """Validates and executes a set_mode panel command."""
    mode = _parse_enum_arg(
        payload.get("mode"),
        PerrySimMode,
        ERR_PANEL_INVALID_MODE,
        transform=str.lower,
    )
    handlers.set_mode(mode)


def _exec_set_state(
    payload: dict[str, Any],
    handlers: PerryPanelHandlers,
) -> None:
    """Validates and executes a set_state panel command."""
    state = _parse_enum_arg(
        payload.get("state"),
        PerryState,
        ERR_PANEL_INVALID_STATE,
        transform=str.upper,
    )
    handlers.set_state(state)


def _exec_set_zone_cubes(
    payload: dict[str, Any],
    handlers: PerryPanelHandlers,
) -> None:
    """Validates and executes a set_zone_cubes panel command."""
    raw_count = payload.get(
        "zone_cubes",
        payload.get("count"),
    )
    is_valid_int = (
        isinstance(raw_count, int)
        and not isinstance(raw_count, bool)
        and raw_count >= PERRY_SIM_ZERO_CUBES
    )
    if not is_valid_int:
        raise ValueError(ERR_PANEL_INVALID_ZONE_CUBES)

    handlers.set_zone_cubes(raw_count)


def _exec_force_grant(
    payload: dict[str, Any],
    handlers: PerryPanelHandlers,
) -> None:
    """Validates and executes a force_grant panel command."""
    robot = _parse_enum_arg(
        payload.get("robot"),
        RobotName,
        ERR_PANEL_INVALID_ROBOT,
        transform=str.lower,
    )
    handlers.force_grant(robot.value)


def _exec_force_release(
    _payload: dict[str, Any],
    handlers: PerryPanelHandlers,
) -> None:
    """Executes a force_release panel command."""
    handlers.force_release()


def _exec_add_delivery(
    payload: dict[str, Any],
    handlers: PerryPanelHandlers,
) -> None:
    """Validates and executes an add_delivery panel command."""
    color = _parse_enum_arg(
        payload.get("color"),
        CubeColor,
        ERR_PANEL_INVALID_COLOR,
        transform=str.lower,
    )
    handlers.add_delivery(color)


def _exec_set_parked_ok(
    payload: dict[str, Any],
    handlers: PerryPanelHandlers,
) -> None:
    """Validates and executes a set_parked_ok panel command."""
    raw_parked = payload.get("parked_ok")
    if not isinstance(raw_parked, bool):
        raise ValueError(ERR_PANEL_INVALID_PARKED_OK)

    handlers.set_parked_ok(raw_parked)


_COMMAND_EXECUTORS: dict[
    PerryPanelCommand,
    Callable[[dict[str, Any], PerryPanelHandlers], None],
] = {
    PerryPanelCommand.SET_MODE: _exec_set_mode,
    PerryPanelCommand.SET_STATE: _exec_set_state,
    PerryPanelCommand.SET_ZONE_CUBES: _exec_set_zone_cubes,
    PerryPanelCommand.FORCE_GRANT: _exec_force_grant,
    PerryPanelCommand.FORCE_RELEASE: _exec_force_release,
    PerryPanelCommand.ADD_DELIVERY: _exec_add_delivery,
    PerryPanelCommand.SET_PARKED_OK: _exec_set_parked_ok,
}


def dispatch_panel_command(
    payload: dict[str, Any],
    handlers: PerryPanelHandlers,
) -> PerryPanelCommand:
    """Validates a command payload and invokes the matching handler.

    Args:
        payload: Decoded JSON object from POST /api/command.
        handlers: Callback bundle implementing each panel action.

    Returns:
        Validated PerryPanelCommand that was executed.
    """
    command = _parse_enum_arg(
        payload.get("command"),
        PerryPanelCommand,
        ERR_PANEL_UNKNOWN_COMMAND,
        transform=str.lower,
    )
    executor = _COMMAND_EXECUTORS[command]
    executor(
        payload,
        handlers,
    )
    return command


class PerryPanelRequestHandler(BaseHTTPRequestHandler):
    """HTTP request handler serving the Perry panel page, state API, and commands."""

    server: "PerryPanelServer"

    def log_message(
        self,
        fmt: str,
        *args: object,
    ) -> None:
        """Routes BaseHTTPRequestHandler request logs through Python logging."""
        LOGGER.debug(
            fmt,
            *args,
        )

    def do_GET(self) -> None:  # noqa: N802
        """Handles GET requests for the HTML panel and JSON state snapshot."""
        path = urlparse(self.path).path
        if path == HTTP_PATH_INDEX:
            self._send_bytes(
                HTTPStatus.OK,
                CONTENT_TYPE_HTML,
                self.server.index_html_bytes,
            )
            return

        if path == PERRY_PANEL_PATH_STATE:
            self._handle_get_state()
            return

        self.send_error(HTTPStatus.NOT_FOUND)

    def do_POST(self) -> None:  # noqa: N802
        """Handles POST requests for /api/command."""
        path = urlparse(self.path).path
        if path == PERRY_PANEL_PATH_COMMAND:
            self._handle_post_command()
            return

        self.send_error(HTTPStatus.NOT_FOUND)

    def _send_bytes(
        self,
        status: HTTPStatus,
        content_type: str,
        payload: bytes,
    ) -> None:
        """Writes an HTTP response with status, content type, length, and no-cache headers."""
        self.send_response(status)
        self.send_header(
            "Content-Type",
            content_type,
        )
        self.send_header(
            "Content-Length",
            str(len(payload)),
        )
        self.send_header(
            "Cache-Control",
            CACHE_CONTROL_NO_CACHE,
        )
        self.end_headers()
        self.wfile.write(payload)

    def _send_json(
        self,
        status: HTTPStatus,
        payload: dict[str, Any],
    ) -> None:
        """Serializes a dictionary as UTF-8 JSON and writes the HTTP response."""
        body = json.dumps(payload).encode("utf-8")
        self._send_bytes(
            status,
            CONTENT_TYPE_JSON,
            body,
        )

    def _send_error_json(
        self,
        status: HTTPStatus,
        error_message: str,
    ) -> None:
        """Sends a structured JSON error payload with the given HTTP status."""
        self._send_json(
            status,
            {
                "ok": False,
                "error": error_message,
            },
        )

    def _read_json_object(self) -> dict[str, Any]:
        """Reads and parses a bounded JSON object from the HTTP request body."""
        raw_length = self.headers.get("Content-Length")
        if raw_length is None:
            raise ValueError(ERR_PANEL_INVALID_CONTENT_LENGTH)

        try:
            content_length = int(raw_length)
        except ValueError as exc:
            raise ValueError(ERR_PANEL_INVALID_CONTENT_LENGTH) from exc

        if content_length < 0:
            raise ValueError(ERR_PANEL_INVALID_CONTENT_LENGTH)
        if content_length > PERRY_PANEL_MAX_BODY_BYTES:
            raise ValueError(ERR_PANEL_BODY_TOO_LARGE)

        raw_body = self.rfile.read(content_length)
        try:
            decoded = json.loads(raw_body.decode("utf-8"))
        except (UnicodeDecodeError, json.JSONDecodeError) as exc:
            raise ValueError(ERR_PANEL_INVALID_JSON) from exc

        if not isinstance(decoded, dict):
            raise ValueError(ERR_PANEL_EXPECTED_OBJECT)

        return decoded

    def _handle_get_state(self) -> None:
        """Serves the serialized Perry simulator state as JSON."""
        try:
            state_payload = _serialize_state(self.server.state_provider())
        except Exception as exc:
            LOGGER.warning(
                "Failed to read Perry panel state: %s",
                exc,
            )
            self._send_error_json(
                HTTPStatus.INTERNAL_SERVER_ERROR,
                ERR_PANEL_COMMAND_FAILED,
            )
            return

        self._send_json(
            HTTPStatus.OK,
            state_payload,
        )

    def _handle_post_command(self) -> None:
        """Validates and dispatches a POST /api/command JSON payload."""
        try:
            payload = self._read_json_object()
            command = dispatch_panel_command(
                payload,
                self.server.handlers,
            )
            state_payload = _serialize_state(self.server.state_provider())
        except ValueError as exc:
            self._send_error_json(
                HTTPStatus.BAD_REQUEST,
                str(exc),
            )
            return
        except Exception as exc:
            LOGGER.warning(
                "Unexpected error executing panel command: %s",
                exc,
            )
            self._send_error_json(
                HTTPStatus.INTERNAL_SERVER_ERROR,
                ERR_PANEL_COMMAND_FAILED,
            )
            return

        self._send_json(
            HTTPStatus.OK,
            {
                "ok": True,
                "command": command.value,
                "state": state_payload,
            },
        )


class PerryPanelServer(ThreadingHTTPServer):
    """Multi-threaded HTTP server exposing the Perry simulator web control panel."""

    daemon_threads = True
    allow_reuse_address = True

    def __init__(
        self,
        host: str = DEFAULT_WEB_HOST,
        port: int = PERRY_PANEL_PORT,
        *,
        state_provider: StateProvider,
        handlers: PerryPanelHandlers,
    ) -> None:
        """Initializes the Perry panel server bound to host and port.

        Args:
            host: Network interface address to bind.
            port: TCP port to listen on (0 selects an ephemeral port).
            state_provider: Callable returning the current state snapshot or dict.
            handlers: Validated command callbacks invoked for POST /api/command.
        """
        self.state_provider = state_provider
        self.handlers = handlers
        self.index_html_bytes = _load_panel_html()
        super().__init__(
            (host, port),
            PerryPanelRequestHandler,
        )

    def stop(self) -> None:
        """Shuts down the HTTP server loop and closes the listening socket."""
        self.shutdown()
        self.server_close()


def create_perry_panel_server(
    host: str = DEFAULT_WEB_HOST,
    port: int = PERRY_PANEL_PORT,
    *,
    state_provider: StateProvider,
    handlers: PerryPanelHandlers,
) -> PerryPanelServer:
    """Creates a PerryPanelServer instance with injected state and command callables.

    Args:
        host: Network interface address to bind.
        port: TCP port to listen on (0 selects an ephemeral port).
        state_provider: Callable returning the current state snapshot or dict.
        handlers: Validated command callbacks invoked for POST /api/command.

    Returns:
        Configured PerryPanelServer ready to serve requests.
    """
    return PerryPanelServer(
        host,
        port,
        state_provider=state_provider,
        handlers=handlers,
    )
