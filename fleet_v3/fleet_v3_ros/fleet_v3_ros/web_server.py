"""Embedded HTTP web controller and live arena map server for fleet_v3_ros."""

import json
import threading
from collections.abc import Callable
from http import HTTPStatus
from http.server import (
    BaseHTTPRequestHandler,
    ThreadingHTTPServer,
)
from pathlib import Path
from typing import Any

from fleet_v3_core.web_guard import (
    WebRequestError,
    is_json_content_type,
    is_same_origin,
    parse_mode_body,
    parse_teleop_body,
)

DEFAULT_WEB_HOST: str = "0.0.0.0"
DEFAULT_WEB_PORT: int = 8081
STATIC_INDEX_PATH: Path = Path(__file__).with_name("static") / "index.html"
MAX_BODY_BYTES: int = 4096
CMD_PATH: str = "/api/cmd"
MODE_PATH: str = "/api/mode"
STATUS_PATH: str = "/api/status"
INDEX_PATH: str = "/"
HEADER_CONTENT_TYPE: str = "Content-Type"
HEADER_CONTENT_LENGTH: str = "Content-Length"
HEADER_ORIGIN: str = "Origin"
HEADER_HOST: str = "Host"
HTML_CONTENT_TYPE: str = "text/html; charset=utf-8"
JSON_CONTENT_TYPE: str = "application/json"
OK_BODY: bytes = b'{"ok":true}'


def load_index_html() -> bytes:
    """Loads the static HTML dashboard bundle once at server startup."""
    return STATIC_INDEX_PATH.read_bytes()


class CollectorWebServer:
    """Runs a background HTTP server for manual teleop and live arena monitoring."""

    def __init__(
        self,
        *,
        host: str = DEFAULT_WEB_HOST,
        port: int = DEFAULT_WEB_PORT,
        get_status: Callable[[], dict[str, Any]],
        on_cmd: Callable[..., None],
        on_mode: Callable[[bool], None],
    ) -> None:
        """Binds the HTTP server and starts a daemon thread to serve requests."""
        self._get_status = get_status
        self._on_cmd = on_cmd
        self._on_mode = on_mode
        self._index_bytes = load_index_html()
        handler_cls = self._build_handler()
        self._server = ThreadingHTTPServer((host, port), handler_cls)
        self._thread = threading.Thread(
            target=self._server.serve_forever,
            daemon=True,
        )
        self._thread.start()

    def close(self) -> None:
        """Stops the HTTP server cleanly."""
        self._server.shutdown()
        self._server.server_close()

    def _build_handler(self) -> type[BaseHTTPRequestHandler]:
        """Creates a request handler bound to this server's callbacks."""
        get_status = self._get_status
        on_cmd = self._on_cmd
        on_mode = self._on_mode
        index_bytes = self._index_bytes

        class _Handler(BaseHTTPRequestHandler):
            def log_message(self, format: str, *args: Any) -> None:  # noqa: A002
                """Suppresses per-request stderr HTTP access logging."""
                return

            def do_GET(self) -> None:  # noqa: N802
                """Serves the HTML dashboard and JSON status payload."""
                if self.path == INDEX_PATH:
                    self._send_bytes(index_bytes, HTML_CONTENT_TYPE)
                    return

                if self.path == STATUS_PATH:
                    payload = json.dumps(get_status()).encode("utf-8")
                    self._send_bytes(payload, JSON_CONTENT_TYPE)
                    return

                self.send_error(HTTPStatus.NOT_FOUND)

            def do_POST(self) -> None:  # noqa: N802
                """Handles manual teleop velocity and AUTO/MANUAL mode requests."""
                if self.path not in (CMD_PATH, MODE_PATH):
                    self.send_error(HTTPStatus.NOT_FOUND)
                    return

                if not is_json_content_type(self.headers.get(HEADER_CONTENT_TYPE)):
                    self.send_error(HTTPStatus.UNSUPPORTED_MEDIA_TYPE)
                    return

                is_allowed_origin = is_same_origin(
                    self.headers.get(HEADER_ORIGIN),
                    self.headers.get(HEADER_HOST),
                )
                if not is_allowed_origin:
                    self.send_error(HTTPStatus.FORBIDDEN)
                    return

                try:
                    self._dispatch_post(self._read_json_body())
                except WebRequestError:
                    self.send_error(HTTPStatus.BAD_REQUEST)
                    return

                self._send_bytes(OK_BODY, JSON_CONTENT_TYPE)

            def _read_json_body(self) -> object:
                try:
                    declared = int(self.headers.get(HEADER_CONTENT_LENGTH, "0"))
                    length = min(MAX_BODY_BYTES, max(0, declared))
                    raw = self.rfile.read(length) if length > 0 else b"{}"
                    return json.loads(raw.decode("utf-8"))
                except ValueError as exc:
                    raise WebRequestError(str(exc)) from exc

            def _dispatch_post(self, data: object) -> None:
                if self.path == CMD_PATH:
                    req = parse_teleop_body(data)
                    on_cmd(
                        req.vx_ratio,
                        req.vy_ratio,
                        req.wz_ratio,
                        speed_ratio=req.speed_ratio,
                    )
                    return

                on_mode(parse_mode_body(data))

            def _send_bytes(self, payload: bytes, content_type: str) -> None:
                self.send_response(HTTPStatus.OK)
                self.send_header(HEADER_CONTENT_TYPE, content_type)
                self.send_header(HEADER_CONTENT_LENGTH, str(len(payload)))
                self.end_headers()
                self.wfile.write(payload)

        return _Handler
