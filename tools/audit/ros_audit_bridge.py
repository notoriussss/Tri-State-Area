"""Exposes passive ROS subscriptions over loopback for an explicit SSH tunnel."""

import importlib
import json
import logging
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Any
from urllib.parse import parse_qs, urlsplit

from .constants import (
    BATCH_SIZE,
    FERB,
    LOOPBACK,
    LOSS_TOPIC,
    PHINEAS,
    ROS_PORT,
    ROS_QUEUE_DEPTH,
    WORLD_TOPIC,
    plan_topic,
    status_topic,
)
from .ros_journal import Journal

NODE_NAME = "passive_plan_audit"
SUBSCRIPTION_LIMIT = (
    "VOLATILE: capture begins after discovery; source gaps are checked only when "
    "middleware exposes sequence numbers. No control publishers or service clients."
)


def info_field(info: Any, name: str) -> Any:
    """Reads both dictionary and object forms of Lyrical message metadata."""
    return info.get(name) if isinstance(info, dict) else getattr(info, name, None)


def publisher_key(gid: Any) -> str:
    """Normalizes publisher identity without mixing sequence counters across writers."""
    if isinstance(gid, dict):
        return (
            str(gid.get("implementation_identifier", "")) + ":" + bytes(gid.get("data", [])).hex()
        )
    return bytes(gid or []).hex()


def _receiver(journal: Journal, topic: str, convert: Any) -> Any:
    sequences = {}

    def receive(message: Any, info: Any) -> None:
        received_ns = time.monotonic_ns()
        publication = info_field(info, "publication_sequence_number")
        gid = publisher_key(info_field(info, "publisher_gid"))
        previous = sequences.get(gid)
        gap = None
        if publication is not None and publication > 0:
            if previous is not None and publication > previous + 1:
                gap = dict(first=previous + 1, last=publication - 1)
            sequences[gid] = publication
        journal.append(
            topic,
            convert(message),
            received_ns,
            message_type=type(message).__name__,
            publisher_gid=gid,
            publication_sequence=publication,
            source_gap=gap,
            source_timestamp_ns=info_field(info, "source_timestamp"),
            middleware_received_timestamp_ns=info_field(info, "received_timestamp"),
        )

    return receive


def _subscribe(node: Any, journal: Journal) -> list[Any]:
    qos_module = importlib.import_module("rclpy.qos")
    event_module = importlib.import_module("rclpy.event_handler")
    convert = importlib.import_module("rosidl_runtime_py.convert").message_to_ordereddict
    messages = importlib.import_module("tsa_interfaces.msg")
    definitions = (
        (plan_topic(FERB), messages.RobotPlan, True),
        (plan_topic(PHINEAS), messages.RobotPlan, True),
        (WORLD_TOPIC, messages.WorldState, False),
        (status_topic(FERB), messages.RobotStatus, False),
        (status_topic(PHINEAS), messages.RobotStatus, False),
    )
    subscriptions = []
    for topic, message, reliable in definitions:
        reliability = qos_module.ReliabilityPolicy
        qos = qos_module.QoSProfile(
            depth=ROS_QUEUE_DEPTH,
            durability=qos_module.DurabilityPolicy.VOLATILE,
            reliability=reliability.RELIABLE if reliable else reliability.BEST_EFFORT,
        )

        def lost(event: Any, topic: str = topic) -> None:
            journal.append(
                LOSS_TOPIC,
                dict(topic=topic, total=event.total_count, change=event.total_count_change),
            )

        subscriptions.append(
            node.create_subscription(
                message,
                topic,
                _receiver(journal, topic, convert),
                qos,
                event_callbacks=event_module.SubscriptionEventCallbacks(message_lost=lost),
            )
        )
    return subscriptions


def _handler(journal: Journal, subscriptions: list[Any]) -> type[BaseHTTPRequestHandler]:
    class Handler(BaseHTTPRequestHandler):
        def do_GET(self) -> None:
            query = urlsplit(self.path)
            if query.path not in ("/events", "/health"):
                self.send_error(404)
                return
            try:
                after = int(parse_qs(query.query).get("after", ["0"])[0])
                if after < 0:
                    raise ValueError("Negative cursor")
            except ValueError:
                self.send_error(400)
                return
            data = journal.read(after, limit=BATCH_SIZE if query.path == "/events" else 0)
            data["subscriptions"] = [subscription.topic_name for subscription in subscriptions]
            data["limits"] = SUBSCRIPTION_LIMIT
            raw = json.dumps(data).encode()
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(raw)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(raw)

        def log_message(self, format: str, *args: Any) -> None:
            logging.debug(format, *args)

    return Handler


def main() -> None:
    """Starts a loopback-only observer with no robot control publishers or clients."""
    rclpy = importlib.import_module("rclpy")
    rclpy.init()
    node = rclpy.create_node(NODE_NAME, enable_rosout=False, start_parameter_services=False)
    journal = Journal()
    subscriptions = _subscribe(node, journal)
    server = ThreadingHTTPServer((LOOPBACK, ROS_PORT), _handler(journal, subscriptions))
    threading.Thread(target=server.serve_forever, daemon=True).start()
    try:
        rclpy.spin(node)
    finally:
        server.shutdown()
        server.server_close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
