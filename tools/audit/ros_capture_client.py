"""Drains every received ROS journal event through a capture stop barrier."""

import json
import time
from typing import Any

from .compare_capture import write_report
from .constants import (
    HTTP_TIMEOUT_S,
    LOSS_TOPIC,
    NS_PER_SECOND,
    POLL_INTERVAL_S,
    RETRY_INTERVAL_S,
    ROS_SOURCE,
    ROS_URL,
    SOURCE_MAX_AGE_S,
    STOP_DRAIN_TIMEOUT_S,
    WORLD_TOPIC,
    EventKind,
    plan_topic,
)


def sources_ready(batch: dict, robot: str, *, stopped_status: dict | None = None) -> bool:
    """Requires fresh world plus plan, or a freshly fetched selected-controller stop latch."""
    topics = batch.get("topics", {})

    def recent(topic: str) -> bool:
        return 0 <= topics.get(topic, {}).get("age_s", float("inf")) < SOURCE_MAX_AGE_S

    status = stopped_status or {}
    stopped = (
        status.get("robot_name") == robot
        and status.get("stop_latched") is True
        and status.get("auto_enabled") is False
    )
    return recent(WORLD_TOPIC) and (recent(plan_topic(robot)) or stopped)


def align_event(
    event: dict, bridge_now_ns: int, *, before: float, after: float, started: float
) -> dict:
    """Estimates laptop-relative receipt time with half-round-trip uncertainty."""
    return dict(
        event,
        aligned_t_s=(event["received_ns"] - bridge_now_ns) / NS_PER_SECOND
        + (before + after) / 2
        - started,
        alignment_uncertainty_s=(after - before) / 2,
    )


class Cursor:
    """Tracks a journal epoch and sequence with sticky integrity failures."""

    def __init__(self, epoch: str, seq: int) -> None:
        """Starts after the last observed sequence without replaying older events."""
        self.epoch = epoch
        self.seq = seq
        self.complete = True

    def accept(self, batch: dict) -> list[dict]:
        """Returns unseen events and explicit gaps without deduplicating identical plans."""
        if batch["epoch"] != self.epoch:
            self.complete = False
            old = self.epoch
            self.epoch, self.seq = batch["epoch"], 0
            return [
                dict(kind=EventKind.GAP, reason="bridge_restart", old_epoch=old, epoch=self.epoch)
            ]
        result = []
        for event in batch["events"]:
            seq = event["seq"]
            if seq <= self.seq:
                continue
            if seq != self.seq + 1:
                self.complete = False
                result.append(
                    dict(
                        kind=EventKind.GAP,
                        reason="journal_overrun",
                        first=self.seq + 1,
                        last=seq - 1,
                    )
                )
            if event.get("source_gap") or event["topic"] == LOSS_TOPIC:
                self.complete = False
            result.append(dict(event, epoch=self.epoch))
            self.seq = seq
        return result


class _Drain:
    def __init__(self, recording: Any, upstream: Any) -> None:
        self.recording = recording
        self.upstream = upstream
        self.cursor = Cursor(recording.ros_baseline["epoch"], recording.ros_baseline["head"])
        self.barrier = None
        self.deadline = None
        self.totals = {}
        self.complete = False

    def _emit_batch(self, log: Any) -> bool:
        before = time.monotonic()
        url = getattr(self.recording, "ros_url", ROS_URL) + "/events?after=" + str(self.cursor.seq)
        with self.upstream(url, HTTP_TIMEOUT_S) as response:
            batch = json.load(response)
        after = time.monotonic()
        if self.deadline is not None and self.barrier is None:
            self.barrier = (batch["epoch"], batch["head"])
        if self.barrier and batch["epoch"] == self.barrier[0]:
            batch["events"] = [e for e in batch["events"] if e["seq"] <= self.barrier[1]]
        for event in self.cursor.accept(batch):
            aligned = event
            if event["kind"] == EventKind.MESSAGE:
                aligned = align_event(
                    event,
                    batch["now_ns"],
                    before=before,
                    after=after,
                    started=self.recording.started,
                )
            self.recording.emit(log, **aligned)
            if event["kind"] == EventKind.MESSAGE:
                topic = event["topic"]
                self.totals[topic] = self.totals.get(topic, 0) + 1
        check_sources = getattr(
            self.recording,
            "ros_sources_ready",
            lambda data: sources_ready(data, self.recording.robot),
        )
        if check_sources(batch) and self.cursor.complete:
            self.recording.good(ROS_SOURCE)
        else:
            self.recording.error(ROS_SOURCE, "ROS incomplete or world/plan stale")
        if self.barrier and self.cursor.epoch != self.barrier[0]:
            self.cursor.complete = False
            return True
        if self.barrier and self.cursor.seq >= self.barrier[1]:
            self.complete = self.cursor.complete
            return True
        if self.cursor.seq >= batch["head"]:
            self.recording.stop.wait(POLL_INTERVAL_S)
        return False

    def _loop(self, log: Any) -> None:
        while True:
            if not self.recording.alive() and self.deadline is None:
                self.deadline = time.monotonic() + STOP_DRAIN_TIMEOUT_S
            if self.deadline is not None and time.monotonic() > self.deadline:
                self.cursor.complete = False
                self.recording.emit(log, kind=EventKind.GAP, reason="stop_drain_timeout")
                return
            try:
                if self._emit_batch(log):
                    return
            except (OSError, ValueError, KeyError) as error:
                self.cursor.complete = False
                self.recording.error(ROS_SOURCE, error)
                self.recording.emit(log, kind=EventKind.TRANSPORT_ERROR, error=str(error))
                # A failed write invalidates completeness even if the cursor already advanced.
                time.sleep(RETRY_INTERVAL_S)

    def run(self) -> None:
        try:
            with (self.recording.folder / "ROS.jsonl").open("w", encoding="utf-8") as log:
                self.recording.emit(
                    log,
                    kind=EventKind.BEGIN,
                    epoch=self.cursor.epoch,
                    start_seq=self.cursor.seq,
                    baseline=self.recording.ros_baseline,
                )
                self._loop(log)
                self.recording.emit(
                    log,
                    kind=EventKind.END,
                    epoch=self.cursor.epoch,
                    end_seq=self.cursor.seq,
                    barrier=self.barrier,
                    complete=self.complete,
                    topic_counts=self.totals,
                )
        except Exception as error:
            self.complete = False
            self.recording.error(ROS_SOURCE, error)
        finally:
            self._save_summary()

    def _save_summary(self) -> None:
        summary = dict(
            epoch=self.cursor.epoch,
            start_seq=self.recording.ros_baseline["head"],
            end_seq=self.cursor.seq,
            barrier=self.barrier,
            complete=self.complete,
            topic_counts=self.totals,
            guarantee="Received journal events only; not proof of pre-discovery events "
            "or unknown middleware losses. DDS sequence/loss metadata is included.",
        )
        (self.recording.folder / "ros-summary.json").write_text(
            json.dumps(summary, indent=2), encoding="utf-8"
        )
        write_report(self.recording.folder, self.recording.robot)


def record_ros(recording: Any, upstream: Any) -> None:
    """Drains a passive ROS journal and saves an integrity summary and offline replay."""
    _Drain(recording, upstream).run()
