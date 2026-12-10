"""Validates explicit source configuration without network discovery."""

import json
from dataclasses import dataclass
from pathlib import Path
from urllib.parse import urlsplit

from .constants import CAPTURE_DURATION_S, FERB, ROBOTS, ROS_SOURCE, ROS_URL


def validate_url(url: str) -> None:
    """Rejects credentials and unsupported protocols in persisted source URLs."""
    parts = urlsplit(url)
    if parts.username or parts.password:
        raise ValueError("Source URLs must not contain credentials")
    if parts.scheme != "http" or not parts.netloc:
        raise ValueError("Source URLs must be explicit HTTP addresses")


@dataclass(frozen=True)
class CaptureConfig:
    """Carries capture-only sources and laptop-local output settings."""

    robot: str
    output_dir: Path
    sources: dict[str, dict]
    required_sources: tuple[str, ...]
    ros_url: str = ROS_URL
    duration_s: float = CAPTURE_DURATION_S

    @classmethod
    def load(cls, path: Path) -> "CaptureConfig":
        """Loads explicit source URLs and resolves output relative to the config."""
        data = json.loads(path.read_text(encoding="utf-8"))
        sources = data.get("sources", {})
        required = tuple(data.get("required_sources", tuple(sources) + (ROS_SOURCE,)))
        for name in required:
            if name != ROS_SOURCE and not sources.get(name):
                raise ValueError(f"Missing required source: {name}")
        for source in sources.values():
            validate_url(source["url"])
        robot = data.get("robot", FERB)
        if robot not in ROBOTS:
            raise ValueError("Unknown collector identity")
        duration_s = float(data.get("duration_s", CAPTURE_DURATION_S))
        if not 0 < duration_s <= CAPTURE_DURATION_S:
            raise ValueError("Duration must be positive and at most the capture limit")
        ros_url = data.get("ros_url", ROS_URL)
        validate_url(ros_url)
        return cls(
            robot=robot,
            output_dir=(path.parent / data.get("output_dir", "captures")).resolve(),
            sources=sources,
            required_sources=required,
            ros_url=ros_url,
            duration_s=duration_s,
        )
