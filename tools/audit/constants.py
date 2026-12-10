"""Defines audit-only limits, source names and timing constants."""

from enum import StrEnum

LOOPBACK = "127.0.0.1"
ROS_PORT = 19093
ROS_URL = f"http://{LOOPBACK}:{ROS_PORT}"
JOURNAL_CAPACITY = 16384
BATCH_SIZE = 512
ROS_QUEUE_DEPTH = 4096
NS_PER_SECOND = 1_000_000_000
SOURCE_MAX_AGE_S = 2.0
HTTP_TIMEOUT_S = 2.0
CAPTURE_DURATION_S = 420.0
STOP_DRAIN_TIMEOUT_S = 6.0
POLL_INTERVAL_S = 0.1
RETRY_INTERVAL_S = 0.2
STREAM_RETRY_S = 0.6
MIN_FREE_BYTES = 2_000_000_000
MAX_VIDEO_BYTES = 550_000_000
CHUNK_BYTES = 16384
MAX_JPEG_BUFFER_BYTES = 4_000_000
JPEG_START = b"\xff\xd8"
JPEG_END = b"\xff\xd9"
ROS_SOURCE = "ROS"
WORLD_TOPIC = "/world/state"
LOSS_TOPIC = "/audit/loss"
FERB = "ferb"
PHINEAS = "phineas"
ROBOTS = (FERB, PHINEAS)


class EventKind(StrEnum):
    """Defines journal wire values used by saved audit captures."""

    MESSAGE = "message"
    GAP = "gap"
    TRANSPORT_ERROR = "transport_error"
    BEGIN = "begin"
    END = "end"


def plan_topic(robot: str) -> str:
    """Returns the existing contract plan topic for a collector."""
    return f"/{robot}/plan"


def status_topic(robot: str) -> str:
    """Returns the existing contract status topic for a collector."""
    return f"/{robot}/status"
