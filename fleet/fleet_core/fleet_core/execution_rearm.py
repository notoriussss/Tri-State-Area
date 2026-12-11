"""Explicit operator rearm outcomes; no worker result carries this authority."""

from dataclasses import dataclass
from enum import StrEnum


class RearmStatus(StrEnum):
    """Distinguishes a prepared fresh maneuver from rejected operator requests."""

    READY = "ready"
    NOT_REVOKED = "not_revoked"
    INVALID_REQUEST = "invalid_request"
    REPLAYED_REQUEST = "replayed_request"
    STALE_OBSERVATION = "stale_observation"
    MISSING_TARGET = "missing_target"
    ZONE_UNAVAILABLE = "zone_unavailable"
    AMBIGUOUS_CONTEXT = "ambiguous_context"


@dataclass(frozen=True)
class RearmResult:
    """Reports core preparation only, never hardware authorization or a command."""

    status: RearmStatus

    @property
    def accepted(self) -> bool:
        """Returns whether a fresh proposal was prepared for a zero-first-tick restart."""
        return self.status == RearmStatus.READY
