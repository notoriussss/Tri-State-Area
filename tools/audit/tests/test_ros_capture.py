"""Checks journal integrity, passive ROS metadata and offline comparisons."""

import ast
import io
import json
import threading
from pathlib import Path

import pytest

from tools.audit import ros_audit_bridge as bridge
from tools.audit import ros_capture_client as client
from tools.audit.compare_capture import compare
from tools.audit.ros_capture_client import Cursor
from tools.audit.ros_journal import Journal

FIXED_RECEIPT_NS = 123
BATCH_COUNT = 3
PUBLICATION_SEQUENCE = 7


def test_should_preserves_every_publication_even_identical() -> None:
    """Checks preserves every publication even identical."""
    j = Journal(capacity=10)
    for _ in range(3):
        j.append("/ferb/plan", {"path": []}, received_ns=100)
    b = j.read(0)
    assert [e["seq"] for e in b["events"]] == [1, 2, 3]
    assert b["gap"] is None


def test_should_overrun_is_explicit() -> None:
    """Checks overrun is explicit."""
    j = Journal(capacity=2)
    for i in range(4):
        j.append("/ferb/plan", {"i": i})
    assert j.read(0)["gap"] == {"first": 1, "last": 2}


def test_should_cursor_retry_does_not_duplicate_and_gap_is_sticky() -> None:
    """Checks cursor retry does not duplicate and gap is sticky."""
    j = Journal(capacity=2)
    c = Cursor(j.epoch, 0)
    j.append("/ferb/plan", {})
    assert len(c.accept(j.read(0))) == 1
    assert c.accept(j.read(0)) == []
    for _ in range(4):
        j.append("/ferb/plan", {})
    c.accept(j.read(c.seq))
    assert c.complete is False


def test_should_restart_is_not_silent() -> None:
    """Checks restart is not silent."""
    j = Journal()
    c = Cursor("previous-session", 32)
    j.append("/ferb/plan", {})
    events = c.accept(j.read(32))
    assert c.complete is False
    assert events[0]["kind"] == "gap"
    assert c.seq == 0


def test_should_timestamps_and_topic_counts() -> None:
    """Checks timestamps and topic counts."""
    j = Journal()
    j.append("/world/state", {"robots": []}, received_ns=123)
    b = j.read(0)
    assert b["events"][0]["received_ns"] == FIXED_RECEIPT_NS
    assert b["topics"]["/world/state"]["count"] == 1


def test_should_limit_cursor_does_not_skip_batch() -> None:
    """Checks limit cursor does not skip batch."""
    j = Journal()
    for _ in range(9):
        j.append("/ferb/plan", {})
    c = Cursor(j.epoch, 0)
    assert len(c.accept(j.read(c.seq, limit=3))) == BATCH_COUNT
    assert c.seq == BATCH_COUNT
    assert len(c.accept(j.read(c.seq, limit=3))) == BATCH_COUNT


def test_should_ros_readiness_requires_selected_plan_and_world() -> None:
    """Checks ros readiness requires selected plan and world."""
    topics = {"/world/state": {"age_s": 0.1}, "/ferb/plan": {"age_s": 0.1}}
    assert client.sources_ready({"topics": topics}, "ferb")
    assert not client.sources_ready({"topics": topics}, "phineas")
    topics["/ferb/plan"]["age_s"] = 4
    assert not client.sources_ready({"topics": topics}, "ferb")


def test_should_event_alignment_includes_uncertainty() -> None:
    """Checks event alignment includes uncertainty."""
    event = {"received_ns": 9000000000}
    result = client.align_event(event, 10000000000, before=100.0, after=100.2, started=90.0)
    assert result["aligned_t_s"] == pytest.approx(9.1)
    assert result["alignment_uncertainty_s"] == pytest.approx(0.1)


def test_should_recording_drains_stop_barrier(tmp_path: Path) -> None:
    """Checks recording drains stop barrier."""

    class Recording:
        started = 0
        robot = "ferb"
        stop = threading.Event()
        folder = tmp_path
        ros_baseline = {"epoch": "one", "head": 0}

        def alive(self):
            """Checks alive."""
            return False

        def emit(self, f, **data):
            """Checks emit."""
            f.write(json.dumps(data) + "\n")

        def good(self, n):
            """Checks good."""
            pass

        def error(self, n, e):
            """Checks error."""
            pass

    batch = {
        "epoch": "one",
        "head": 3,
        "now_ns": 100,
        "topics": {},
        "events": [
            {
                "seq": i,
                "topic": "/ferb/plan",
                "received_ns": i,
                "kind": "message",
                "data": {"path": []},
            }
            for i in range(1, 4)
        ],
    }
    client.record_ros(Recording(), lambda *a: io.StringIO(json.dumps(batch)))
    summary = json.loads((tmp_path / "ros-summary.json").read_text())
    assert summary["end_seq"] == BATCH_COUNT
    assert summary["complete"]
    assert summary["topic_counts"]["/ferb/plan"] == BATCH_COUNT


def test_should_bridge_declares_no_control_publishers() -> None:
    """Checks bridge declares no control publishers."""
    tree = ast.parse(Path(bridge.__file__).read_text())
    calls = {
        n.func.attr
        for n in ast.walk(tree)
        if isinstance(n, ast.Call) and isinstance(n.func, ast.Attribute)
    }
    assert not calls.intersection(
        {"create_publisher", "create_client", "create_service", "publish"}
    )


def test_should_lyrical_dictionary_message_info() -> None:
    """Checks lyrical dictionary message info."""
    info = {
        "publisher_gid": bytes([1, 2]),
        "publication_sequence_number": 7,
        "source_timestamp": 123,
        "received_timestamp": 456,
    }
    assert bridge.info_field(info, "publication_sequence_number") == PUBLICATION_SEQUENCE
    assert bridge.info_field(info, "publisher_gid") == bytes([1, 2])


def test_should_publisher_identity_handles_ros_dictionary() -> None:
    """Checks publisher identity handles ros dictionary."""
    assert bridge.publisher_key({"data": [1, 2, 3]}) == bridge.publisher_key({"data": [1, 2, 3]})
    assert bridge.publisher_key({"data": [1, 2, 3]}) != bridge.publisher_key({"data": [1, 2, 4]})


def test_should_comparison_uses_plan_at_each_observation_not_last_plan() -> None:
    """Checks comparison uses plan at each observation not last plan."""

    def e(t, topic, data):
        """Checks e."""
        return dict(
            kind="message", epoch="one", received_ns=int(t * 1000000000.0), topic=topic, data=data
        )

    rows = [
        e(1, "/ferb/plan", dict(path=[{"x": 0, "y": 0}, {"x": 1, "y": 0}])),
        e(2, "/world/state", dict(robots=[{"name": "ferb", "x": 0.5, "y": 0.2, "confidence": 1}])),
        e(3, "/ferb/plan", dict(path=[{"x": 0, "y": 1}, {"x": 1, "y": 1}])),
        e(4, "/world/state", dict(robots=[{"name": "ferb", "x": 0.5, "y": 0.9, "confidence": 1}])),
    ]
    result = compare(rows, "ferb")
    assert [x["cross_track_m"] for x in result["samples"]] == pytest.approx([0.2, 0.1])


def test_should_empty_manual_plan_is_not_tracking_success() -> None:
    """Checks empty manual plan is not tracking success."""
    result = compare(
        [
            dict(kind="message", epoch="one", received_ns=1, topic="/ferb/plan", data={"path": []}),
            dict(
                kind="message",
                epoch="one",
                received_ns=2,
                topic="/world/state",
                data={"robots": [{"name": "ferb", "x": 0, "y": 0, "confidence": 1}]},
            ),
        ],
        "ferb",
    )
    assert result["samples"] == []
    assert result["unscored_observations"] == 1


def test_should_write_failure_cannot_report_complete(tmp_path: Path) -> None:
    """Checks write failure cannot report complete."""

    class Recording:
        started = 0
        robot = "ferb"
        stop = threading.Event()
        folder = tmp_path
        ros_baseline = {"epoch": "one", "head": 0}
        failed = False

        def alive(self):
            """Checks alive."""
            return False

        def emit(self, f, **data):
            """Checks emit."""
            if data.get("kind") == "message" and (not self.failed):
                self.failed = True
                raise OSError("simulated disk failure")
            f.write(json.dumps(data) + "\n")

        def good(self, n):
            """Checks good."""
            pass

        def error(self, n, e):
            """Checks error."""
            pass

    batch = {
        "epoch": "one",
        "head": 1,
        "now_ns": 100,
        "topics": {},
        "events": [
            {
                "seq": 1,
                "topic": "/ferb/plan",
                "received_ns": 1,
                "kind": "message",
                "data": {"path": []},
            }
        ],
    }
    client.record_ros(Recording(), lambda *a: io.StringIO(json.dumps(batch)))
    assert json.loads((tmp_path / "ros-summary.json").read_text())["complete"] is False


def test_should_replay_breaks_trajectory_at_gap() -> None:
    """Checks replay breaks trajectory at gap."""

    def world(t):
        """Checks world."""
        return dict(
            kind="message",
            epoch="one",
            received_ns=t,
            topic="/world/state",
            data={"robots": [{"name": "ferb", "x": 0, "y": 0, "confidence": 1}]},
        )

    result = compare([world(1), dict(kind="gap"), world(2)], "ferb")
    assert result["frames"][0]["segment"] != result["frames"][1]["segment"]


def test_should_end_write_failure_invalidates_summary(tmp_path: Path) -> None:
    """Checks end write failure invalidates summary."""

    class Recording:
        started = 0
        robot = "ferb"
        stop = threading.Event()
        folder = tmp_path
        ros_baseline = {"epoch": "one", "head": 0}

        def alive(self):
            """Checks alive."""
            return False

        def emit(self, f, **data):
            """Checks emit."""
            if data.get("kind") == "end":
                raise OSError("final flush failed")
            f.write(json.dumps(data) + "\n")

        def good(self, n):
            """Checks good."""
            pass

        def error(self, n, e):
            """Checks error."""
            pass

    batch = {"epoch": "one", "head": 0, "now_ns": 100, "topics": {}, "events": []}
    client.record_ros(Recording(), lambda *a: io.StringIO(json.dumps(batch)))
    assert json.loads((tmp_path / "ros-summary.json").read_text())["complete"] is False


@pytest.mark.parametrize(
    "status",
    [
        {"robot_name": "ferb", "stop_latched": True, "auto_enabled": False},
    ],
)
def test_should_allow_missing_plan_only_with_explicit_stopped_status(status: dict) -> None:
    """Allows passive pre-run capture using a fresh selected-controller latch receipt."""
    batch = {"topics": {"/world/state": {"age_s": 0.1}}}
    assert client.sources_ready(batch, "ferb", stopped_status=status)
    batch["topics"]["/world/state"]["age_s"] = 5
    assert not client.sources_ready(batch, "ferb", stopped_status=status)


@pytest.mark.parametrize(
    "status",
    [
        {},
        {"robot_name": "phineas", "stop_latched": True, "auto_enabled": False},
        {"robot_name": "ferb", "stop_latched": False, "auto_enabled": False},
        {"robot_name": "ferb", "stop_latched": True, "auto_enabled": True},
        {"robot_name": "ferb", "stop_latched": "true", "auto_enabled": False},
    ],
)
def test_should_reject_unproven_stopped_state(status: dict) -> None:
    """Does not treat silence, another robot or an unlatched mode as stopped."""
    batch = {"topics": {"/world/state": {"age_s": 0.1}}}
    assert not client.sources_ready(batch, "ferb", stopped_status=status)
