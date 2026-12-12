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

DEFAULT_WEB_HOST: str = "0.0.0.0"
DEFAULT_WEB_PORT: int = 8081
STATIC_INDEX_PATH: Path = Path(__file__).with_name("static") / "index.html"
MAX_BODY_BYTES: int = 4096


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
                if self.path == "/":
                    self._send_bytes(index_bytes, "text/html; charset=utf-8")
                    return

                if self.path == "/api/status":
                    payload = json.dumps(get_status()).encode("utf-8")
                    self._send_bytes(payload, "application/json")
                    return

                self.send_error(HTTPStatus.NOT_FOUND)

            def do_POST(self) -> None:  # noqa: N802
                """Handles manual teleop velocity and AUTO/MANUAL mode requests."""
                length = min(
                    MAX_BODY_BYTES,
                    max(0, int(self.headers.get("Content-Length", "0"))),
                )
                raw = self.rfile.read(length) if length > 0 else b"{}"
                try:
                    data = json.loads(raw.decode("utf-8"))
                except ValueError:
                    self.send_error(HTTPStatus.BAD_REQUEST)
                    return

                if self.path == "/api/cmd":
                    raw_speed = data.get("speed")
                    speed_ratio = float(raw_speed) if raw_speed is not None else None
                    on_cmd(
                        float(data.get("vx", 0.0)),
                        float(data.get("vy", 0.0)),
                        float(data.get("wz", 0.0)),
                        speed_ratio=speed_ratio,
                    )
                    self._send_bytes(b'{"ok":true}', "application/json")
                    return

                if self.path == "/api/mode":
                    on_mode(bool(data.get("auto", False)))
                    self._send_bytes(b'{"ok":true}', "application/json")
                    return

                self.send_error(HTTPStatus.NOT_FOUND)

            def _send_bytes(self, payload: bytes, content_type: str) -> None:
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", content_type)
                self.send_header("Content-Length", str(len(payload)))
                self.end_headers()
                self.wfile.write(payload)

        return _Handler
