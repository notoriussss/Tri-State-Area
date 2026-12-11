"""Serializes HTTP control requests and invalidates queued commands on Stop."""

import secrets
import threading
from collections.abc import Callable
from typing import TypedDict

from fleet_core.constants import CONTROL_TOKEN_BYTES, ERR_STALE_CONTROL, ERR_STOP_REQUIRED


class ControlStatus(TypedDict):
    """Reports the software latch and opaque control generation."""

    control_token: str
    stop_latched: bool
    mode_pending: bool


class StopGate:
    """Requires explicit fresh mode requests after every software stop."""

    def __init__(
        self,
        *,
        on_stop: Callable[[], None],
        on_mode: Callable[[bool], int | None],
        on_cmd: Callable[[float, float, float], None],
    ) -> None:
        """Starts latched without invoking callbacks or accessing hardware."""
        self._lock = threading.RLock()
        self._token = secrets.token_urlsafe(CONTROL_TOKEN_BYTES)
        self._latched = True
        self._pending_mode: int | None = None
        self._on_stop = on_stop
        self._on_mode = on_mode
        self._on_cmd = on_cmd

    def status(self) -> ControlStatus:
        """Returns a coherent snapshot without rearming motion."""
        with self._lock:
            return ControlStatus(
                control_token=self._token, stop_latched=self._latched,
                mode_pending=self._pending_mode is not None,
            )

    def stop(self) -> ControlStatus:
        """Invalidates queued requests before attempting physical zero writes."""
        with self._lock:
            self._latched = True
            self._token = secrets.token_urlsafe(CONTROL_TOKEN_BYTES)
            self._pending_mode = None
            self._on_stop()
            return self.status()

    def _validate(self, token: object) -> None:
        if not token or token != self._token:
            raise PermissionError(ERR_STALE_CONTROL)

    def mode(self, auto: bool, token: object) -> ControlStatus:
        """Keeps deferred requests latched until owner acknowledgment; supports legacy callbacks."""
        with self._lock:
            self._validate(token)
            self._latched = True
            self._token = secrets.token_urlsafe(CONTROL_TOKEN_BYTES)
            self._pending_mode = None
            request_id = self._on_mode(auto)
            if request_id is None:
                self._latched = False
            elif type(request_id) is int and request_id > 0:
                self._pending_mode = request_id
            else:
                raise ValueError("Deferred mode requires a positive event ID")
            return self.status()

    def complete_mode(self, request_id: int, commit: Callable[[], bool]) -> bool:
        """Commits only the current owner-validated intent in gate-to-control lock order."""
        with self._lock:
            if type(request_id) is not int or request_id <= 0 or request_id != self._pending_mode:
                return False
            self._pending_mode = None
            if not commit():
                return False
            self._latched = False
            return True

    def command(self, vx: float, vy: float, wz: float, *, token: object) -> ControlStatus:
        """Accepts normalized velocities only in the current enabled generation."""
        with self._lock:
            self._validate(token)
            if self._latched:
                raise PermissionError(ERR_STOP_REQUIRED)
            self._on_cmd(vx, vy, wz)
            return self.status()
