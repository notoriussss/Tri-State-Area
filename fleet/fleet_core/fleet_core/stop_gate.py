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


class StopGate:
    """Requires explicit fresh mode requests after every software stop."""

    def __init__(
        self,
        *,
        on_stop: Callable[[], None],
        on_mode: Callable[[bool], None],
        on_cmd: Callable[[float, float, float], None],
    ) -> None:
        """Starts latched without invoking callbacks or accessing hardware."""
        self._lock = threading.RLock()
        self._token = secrets.token_urlsafe(CONTROL_TOKEN_BYTES)
        self._latched = True
        self._on_stop = on_stop
        self._on_mode = on_mode
        self._on_cmd = on_cmd

    def status(self) -> ControlStatus:
        """Returns a coherent snapshot without rearming motion."""
        with self._lock:
            return ControlStatus(control_token=self._token, stop_latched=self._latched)

    def stop(self) -> ControlStatus:
        """Invalidates queued requests before attempting physical zero writes."""
        with self._lock:
            self._latched = True
            self._token = secrets.token_urlsafe(CONTROL_TOKEN_BYTES)
            self._on_stop()
            return self.status()

    def _validate(self, token: object) -> None:
        if not token or token != self._token:
            raise PermissionError(ERR_STALE_CONTROL)

    def mode(self, auto: bool, token: object) -> ControlStatus:
        """Rearms only when generation validation and the callback both succeed."""
        with self._lock:
            self._validate(token)
            self._latched = True
            self._token = secrets.token_urlsafe(CONTROL_TOKEN_BYTES)
            self._on_mode(auto)
            self._latched = False
            return self.status()

    def command(self, vx: float, vy: float, wz: float, *, token: object) -> ControlStatus:
        """Accepts normalized velocities only in the current enabled generation."""
        with self._lock:
            self._validate(token)
            if self._latched:
                raise PermissionError(ERR_STOP_REQUIRED)
            self._on_cmd(vx, vy, wz)
            return self.status()
