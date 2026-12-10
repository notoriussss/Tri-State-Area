"""Maintains a bounded append-only journal without robot control access."""

import threading
import time
import uuid
from collections import deque
from typing import Any

from .constants import BATCH_SIZE, JOURNAL_CAPACITY, NS_PER_SECOND, EventKind


class Journal:
    """Assigns local receipt sequences and detects reader overruns."""

    def __init__(self, capacity: int = JOURNAL_CAPACITY) -> None:
        """Allocates a bounded journal with a unique process epoch."""
        self.epoch = uuid.uuid4().hex
        self.events = deque(maxlen=capacity)
        self.seq = 0
        self.topics = {}
        self.lock = threading.Lock()

    def append(
        self, topic: str, data: dict, received_ns: int | None = None, **metadata: Any
    ) -> dict:
        """Appends one publication, including repeated identical payloads."""
        with self.lock:
            self.seq += 1
            now = time.monotonic_ns() if received_ns is None else received_ns
            event = dict(
                seq=self.seq,
                topic=topic,
                data=data,
                received_ns=now,
                kind=EventKind.MESSAGE,
                **metadata,
            )
            self.events.append(event)
            old = self.topics.get(topic, {})
            self.topics[topic] = dict(count=old.get("count", 0) + 1, last_ns=now)
            return event

    def read(self, after: int, limit: int = BATCH_SIZE) -> dict:
        """Returns events after a cursor and local receipt ages in seconds."""
        with self.lock:
            first = self.events[0]["seq"] if self.events else self.seq + 1
            gap = dict(first=after + 1, last=first - 1) if after < first - 1 else None
            now = time.monotonic_ns()
            return dict(
                epoch=self.epoch,
                head=self.seq,
                gap=gap,
                now_ns=now,
                topics={
                    key: dict(value, age_s=(now - value["last_ns"]) / NS_PER_SECOND)
                    for key, value in self.topics.items()
                },
                events=[event for event in self.events if event["seq"] > after][:limit],
            )
