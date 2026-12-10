"""Unit tests for the stale-status expiration wrapper around PerryRosBridge."""

import sys
from pathlib import Path

from overhead_core.constants import PERRY_HEARTBEAT_TIMEOUT_S

WSL_DIR: Path = Path(__file__).resolve().parents[2] / "wsl"
if str(WSL_DIR) not in sys.path:
    sys.path.insert(0, str(WSL_DIR))

from perry_bridge import SafePerryRosBridge  # noqa: E402

TEST_PERRY_API_URL: str = "http://127.0.0.1:8000"
SAMPLE_STATUS: dict[str, object] = {
    "arbiter": {
        "state": "FREE",
        "occupant": "perry",
        "occupant_msg": "",
        "gate_closed": False,
    },
}


def test_should_keep_status_when_within_heartbeat_timeout() -> None:
    now_s = [100.0]
    bridge = SafePerryRosBridge(
        api_url=TEST_PERRY_API_URL,
        auto_start=False,
        init_node=False,
        timeout_s=PERRY_HEARTBEAT_TIMEOUT_S,
        clock=lambda: now_s[0],
    )
    bridge.record_status(SAMPLE_STATUS)
    now_s[0] += PERRY_HEARTBEAT_TIMEOUT_S

    bridge._publish_state()

    assert bridge._latest_status == SAMPLE_STATUS


def test_should_drop_status_when_heartbeat_timeout_exceeded() -> None:
    now_s = [100.0]
    bridge = SafePerryRosBridge(
        api_url=TEST_PERRY_API_URL,
        auto_start=False,
        init_node=False,
        timeout_s=PERRY_HEARTBEAT_TIMEOUT_S,
        clock=lambda: now_s[0],
    )
    bridge.record_status(SAMPLE_STATUS)
    now_s[0] += PERRY_HEARTBEAT_TIMEOUT_S + 0.01

    bridge._publish_state()

    assert bridge._latest_status is None


def test_should_restore_status_when_new_poll_recorded_after_timeout() -> None:
    now_s = [100.0]
    bridge = SafePerryRosBridge(
        api_url=TEST_PERRY_API_URL,
        auto_start=False,
        init_node=False,
        timeout_s=PERRY_HEARTBEAT_TIMEOUT_S,
        clock=lambda: now_s[0],
    )
    bridge.record_status(SAMPLE_STATUS)
    now_s[0] += PERRY_HEARTBEAT_TIMEOUT_S + 0.5
    bridge._publish_state()

    bridge.record_status(SAMPLE_STATUS)
    now_s[0] += 0.4
    bridge._publish_state()

    assert bridge._latest_status == SAMPLE_STATUS
