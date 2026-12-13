"""Pure ring-buffer event log and telemetry summary helpers for fleet diagnostics."""

import math
from collections import deque

from fleet_core.constants import (
    PLANNER_LOG_CAPACITY,
    POINT_EPSILON_M,
    PlannerLogEventKind,
)
from fleet_core.types import VelocityCmd


def summarize_velocity_cmd(cmd: VelocityCmd) -> dict[str, float]:
    """Converts a holonomic VelocityCmd into a JSON-serializable telemetry dict."""
    speed_mps = math.hypot(
        cmd.vx_mps,
        cmd.vy_mps,
    )
    linear_mps = -speed_mps if cmd.vx_mps < -POINT_EPSILON_M else speed_mps
    return {
        "linear_mps": round(linear_mps, 3),
        "angular_rps": round(cmd.wz_radps, 3),
        "vx_mps": round(cmd.vx_mps, 3),
        "vy_mps": round(cmd.vy_mps, 3),
    }


def format_event_line(entry: dict[str, object]) -> str:
    """Formats one event entry as a single human-readable log line."""
    return (
        f"seq={entry['seq']} t={entry['t_s']}s "
        f"state={entry['state']} event={entry['event']} {entry['detail']}"
    )


class PlannerEventLog:
    """Bounded in-memory ring buffer storing the last N sequential planner events."""

    def __init__(self, capacity: int = PLANNER_LOG_CAPACITY) -> None:
        """Initializes an empty bounded ring buffer."""
        self._entries: deque[dict[str, object]] = deque(maxlen=max(1, capacity))
        self._next_seq: int = 1

    @property
    def last_seq(self) -> int:
        """Returns the sequence number assigned to the most recent event, or 0."""
        return self._next_seq - 1

    def record(
        self,
        kind: PlannerLogEventKind,
        state: str,
        detail: str,
        *,
        t_s: float,
    ) -> dict[str, object]:
        """Appends one sequenced event entry to the ring buffer and returns it."""
        entry: dict[str, object] = {
            "seq": self._next_seq,
            "t_s": round(t_s, 3),
            "state": state,
            "event": kind.value,
            "detail": detail,
        }
        self._next_seq += 1
        self._entries.append(entry)
        return entry

    def since(self, since_seq: int = 0) -> list[dict[str, object]]:
        """Returns buffered entries strictly newer than since_seq."""
        if since_seq <= 0:
            return list(self._entries)

        return [entry for entry in self._entries if int(entry["seq"]) > since_seq]
