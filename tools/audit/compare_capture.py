"""Compares observations with their preceding received plan without optimality claims."""

import argparse
import json
import math
from pathlib import Path

from .constants import (
    FERB,
    LOSS_TOPIC,
    NS_PER_SECOND,
    SOURCE_MAX_AGE_S,
    WORLD_TOPIC,
    EventKind,
    plan_topic,
)

MIN_PATH_POINTS = 2
LIMITATION = (
    "Uses ROS subscriber receipt order, not controller consumption or exposure time. "
    "Cross-track distance is not route optimality or mission success. "
    "Exclude manual handling and localization failures before evaluating autonomous execution."
)


def segment_distance(x: float, y: float, *, a: dict, b: dict) -> float:
    """Returns point-to-segment distance in arena meters."""
    dx, dy = b["x"] - a["x"], b["y"] - a["y"]
    length = dx * dx + dy * dy
    u = max(0, min(1, ((x - a["x"]) * dx + (y - a["y"]) * dy) / length)) if length else 0
    return math.hypot(x - a["x"] - u * dx, y - a["y"] - u * dy)


class _Comparison:
    def __init__(self, robot: str) -> None:
        self.robot = robot
        self.plan = None
        self.epoch = None
        self.segment = 0
        self.last_world = None
        self.samples = []
        self.frames = []
        self.unscored = 0
        self.publications = 0

    def _reset(self) -> None:
        self.plan = None
        self.segment += 1
        self.last_world = None

    def add(self, row: dict) -> None:
        if row.get("kind") in (EventKind.GAP, EventKind.TRANSPORT_ERROR):
            self._reset()
            self.epoch = None
            return
        if row.get("kind") != EventKind.MESSAGE:
            return
        if row.get("epoch") != self.epoch:
            self._reset()
            self.epoch = row.get("epoch")
        if row.get("source_gap") or row["topic"] == LOSS_TOPIC:
            self._reset()
        if row["topic"] == plan_topic(self.robot):
            self.plan = row
            self.publications += 1
        if row["topic"] == WORLD_TOPIC:
            self._observe(row)

    def _observe(self, row: dict) -> None:
        observation = next(
            (
                robot
                for robot in row["data"].get("robots", [])
                if robot["name"] == self.robot and robot.get("confidence", 0) > 0
            ),
            None,
        )
        if observation is None:
            self.segment += 1
            self.last_world = None
            return
        has_time_gap = (
            self.last_world is not None
            and (row["received_ns"] - self.last_world) / NS_PER_SECOND > SOURCE_MAX_AGE_S
        )
        if has_time_gap:
            self.segment += 1
        self.last_world = row["received_ns"]
        path = self._current_path(row)
        self.frames.append(
            dict(
                t_ns=row["received_ns"],
                pose=observation,
                path=path,
                segment=self.segment,
                plan_seq=self.plan.get("seq") if self.plan else None,
            )
        )
        if len(path) < MIN_PATH_POINTS:
            self.unscored += 1
            return
        distance = min(
            segment_distance(observation["x"], observation["y"], a=a, b=b)
            for a, b in zip(path, path[1:], strict=False)
        )
        self.samples.append(
            dict(
                received_ns=row["received_ns"],
                plan_seq=self.plan.get("seq"),
                world_seq=row.get("seq"),
                cross_track_m=distance,
            )
        )

    def _current_path(self, row: dict) -> list:
        if self.plan is None:
            return []
        age_s = (row["received_ns"] - self.plan["received_ns"]) / NS_PER_SECOND
        return self.plan["data"].get("path", []) if 0 <= age_s < SOURCE_MAX_AGE_S else []


def compare(rows: list[dict], robot: str) -> dict:
    """Keeps every plan revision and scores only observations with a recent usable plan."""
    state = _Comparison(robot)
    for row in rows:
        state.add(row)
    return dict(
        robot=robot,
        plan_publications=state.publications,
        samples=state.samples,
        unscored_observations=state.unscored,
        frames=state.frames,
        limitation=LIMITATION,
    )


def write_report(folder: str | Path, robot: str) -> dict:
    """Writes an offline JSON comparison and self-contained browser replay."""
    folder = Path(folder)
    rows = [json.loads(line) for line in (folder / "ROS.jsonl").read_text().splitlines()]
    result = compare(rows, robot)
    summary = json.loads((folder / "ros-summary.json").read_text())
    result["journal_complete"] = summary["complete"]
    (folder / "comparison.json").write_text(json.dumps(result, indent=2), encoding="utf-8")
    data = json.dumps(result).replace("<", "\\u003c")
    template = Path(__file__).with_name("replay.html").read_text(encoding="utf-8")
    (folder / "replay.html").write_text(template.replace("__DATA__", data), encoding="utf-8")
    return result


def main() -> None:
    """Regenerates a replay from a previously closed capture without network access."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    parser.add_argument("--robot", default=FERB)
    args = parser.parse_args()
    write_report(args.folder, args.robot)


if __name__ == "__main__":
    main()
