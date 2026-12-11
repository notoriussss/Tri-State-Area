"""Records camera video, HTTP telemetry and ROS journals without actuation."""

import argparse
import datetime
import json
import logging
import shutil
import threading
import time
from pathlib import Path
from typing import Any, TextIO

from .config import CaptureConfig
from .constants import MIN_FREE_BYTES, ROS_SOURCE, SOURCE_MAX_AGE_S
from .ros_capture_client import record_ros, sources_ready
from .streams import record_telemetry, record_video, upstream


class Recording:
    """Owns passive workers and reports missing required sources explicitly."""

    def __init__(self, config: CaptureConfig) -> None:
        """Checks ROS freshness and disk space before starting passive workers."""
        self.config = config
        self.robot = config.robot
        self.ros_url = config.ros_url
        with upstream(config.ros_url + "/health") as response:
            self.ros_baseline = json.load(response)
        self.ros_readiness = "not_ready"
        if not self.ros_sources_ready(self.ros_baseline):
            raise OSError("ROS world/plan stale and selected controller stop is unconfirmed")
        config.output_dir.mkdir(parents=True, exist_ok=True)
        if shutil.disk_usage(config.output_dir).free < MIN_FREE_BYTES:
            raise OSError("Insufficient free space for capture")
        self.started = time.monotonic()
        self.stop = threading.Event()
        self.lock = threading.Lock()
        self.folder = config.output_dir / datetime.datetime.now(datetime.UTC).strftime(
            "%Y%m%d-%H%M%S-%f"
        )
        self.folder.mkdir()
        self.health = {
            name: dict(count=0, last=None, error=None) for name in (*config.sources, ROS_SOURCE)
        }
        self.threads: list[threading.Thread] = []
        self._write_manifest()
        self._start_workers()

    def ros_sources_ready(self, batch: dict) -> bool:
        """Checks fresh receipts; absent plans require a new read-only controller latch check."""
        self.ros_readiness = "not_ready"
        if sources_ready(batch, self.robot):
            self.ros_readiness = "world_and_plan"
            return True
        source = self.config.sources.get(self.robot, {})
        if not source or source.get("video", False):
            return False
        before = time.monotonic()
        try:
            with upstream(source["url"]) as response:
                status = json.load(response)
        except (OSError, ValueError):
            return False
        elapsed = time.monotonic() - before
        # Account for time spent fetching HTTP status on this same local clock.
        current = dict(
            batch,
            topics={
                topic: dict(info, age_s=info.get("age_s", float("inf")) + elapsed)
                for topic, info in batch.get("topics", {}).items()
            },
        )
        if not isinstance(status, dict) or not sources_ready(
            current, self.robot, stopped_status=status
        ):
            return False
        self.ros_readiness = "stopped_without_fresh_plan"
        return True

    def _write_manifest(self) -> None:
        manifest = dict(
            schema_version=2,
            initial_ros_readiness=self.ros_readiness,
            robot=self.robot,
            required_sources=self.config.required_sources,
            sources=self.config.sources,
            ros_url=self.ros_url,
            clock="laptop_receive_monotonic",
            image_format="MJPEG with byte offsets and receipt timestamps",
            panel_format="HTTP telemetry only; no panel screen video is included",
            plan_capture="ROS journal with epoch, sequence and loss accounting",
            safety="Capture only; stopping this recorder does not stop motors",
            limitation="No cross-device exposure clock synchronization or all-panel coverage claim",
        )
        (self.folder / "manifest.json").write_text(json.dumps(manifest, indent=2), encoding="utf-8")

    def _start_workers(self) -> None:
        for name, source in self.config.sources.items():
            target = record_video if source.get("video", False) else record_telemetry
            self.threads.append(
                threading.Thread(target=target, args=(self, name, source["url"]), daemon=True)
            )
        self.threads.append(threading.Thread(target=record_ros, args=(self, upstream), daemon=True))
        for thread in self.threads:
            thread.start()

    def alive(self) -> bool:
        """Returns whether capture remains within the configured time limit."""
        return not self.stop.is_set() and time.monotonic() - self.started < self.config.duration_s

    def emit(self, stream: TextIO, **data: Any) -> None:
        """Writes one event with laptop receipt time and UTC diagnostic timestamp."""
        row = dict(
            t=round(time.monotonic() - self.started, 6),
            utc=datetime.datetime.now(datetime.UTC).isoformat(),
            **data,
        )
        stream.write(json.dumps(row, ensure_ascii=True) + "\n")
        stream.flush()

    def good(self, name: str) -> None:
        """Marks a successfully persisted source sample using the local clock."""
        with self.lock:
            health = self.health[name]
            health.update(count=health["count"] + 1, last=time.monotonic(), error=None)

    def error(self, name: str, error: Exception | str) -> None:
        """Records a source failure without claiming the source is ready."""
        with self.lock:
            self.health[name]["error"] = str(error)

    def snapshot(self) -> dict:
        """Returns current capture health, not authorization to move a robot."""
        now = time.monotonic()
        with self.lock:
            sources = {
                name: dict(health, ok=self._source_ready(health, now))
                for name, health in self.health.items()
            }
        ready = self.alive() and all(sources[name]["ok"] for name in self.config.required_sources)
        return dict(
            active=self.alive(),
            ready=ready,
            sources=sources,
            ros_readiness=self.ros_readiness,
            folder=str(self.folder),
        )

    @staticmethod
    def _source_ready(health: dict, now: float) -> bool:
        has_samples = health["count"] > 1 and health["last"] is not None
        return has_samples and now - health["last"] < SOURCE_MAX_AGE_S and health["error"] is None

    def close(self) -> None:
        """Stops recording workers and saves final coverage without touching robots."""
        self.stop.set()
        for thread in self.threads:
            thread.join()
        (self.folder / "capture-summary.json").write_text(
            json.dumps(self.snapshot(), indent=2), encoding="utf-8"
        )


def main() -> None:
    """Starts an explicitly configured passive capture until timeout or Ctrl+C."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("config", type=Path)
    args = parser.parse_args()
    logging.basicConfig(level=logging.INFO)
    recording = Recording(CaptureConfig.load(args.config))
    logging.info("Recording to %s; no robot commands are sent", recording.folder)
    try:
        while recording.alive():
            recording.stop.wait(SOURCE_MAX_AGE_S)
            logging.info("Capture health: %s", json.dumps(recording.snapshot()))
    except KeyboardInterrupt:
        logging.info("Closing capture only; this does not stop motors")
    finally:
        recording.close()


if __name__ == "__main__":
    main()
