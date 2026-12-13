"""Asynchronous ROS 2 service bridge for Perry's /zone/request and /zone/release."""

import time

from fleet_v3_core.constants import CubeColor
from fleet_v3_core.zone_client import ZoneClient, ZoneHeartbeat, is_call_expired
from multirobot_interfaces.srv import ReleaseZone, RequestZone
from rclpy.node import Node

from fleet_v3_ros.ros_names import ZONE_RELEASE_SERVICE, ZONE_REQUEST_SERVICE


class ZoneServiceBridge:
    """Dispatches async Perry zone lease requests/releases with timeout retries."""

    def __init__(
        self,
        node: Node,
        robot_name: str,
        *,
        heartbeat_timeout_s: float,
        lease_renew_s: float,
        call_timeout_s: float,
    ) -> None:
        """Creates ROS 2 service clients and pure ZoneClient / ZoneHeartbeat state."""
        self._node = node
        self._robot_name = robot_name
        self._call_timeout_s = call_timeout_s
        self.heartbeat = ZoneHeartbeat(timeout_s=heartbeat_timeout_s)
        self.client = ZoneClient(robot_name, renew_period_s=lease_renew_s)
        self._req_client = node.create_client(RequestZone, ZONE_REQUEST_SERVICE)
        self._rel_client = node.create_client(ReleaseZone, ZONE_RELEASE_SERVICE)
        self._req_future = None
        self._rel_future = None
        self._req_sent_s: float | None = None
        self._rel_sent_s: float | None = None
        self._rel_sent: tuple[bool, str] = (False, "")

    def on_occupant(self, occupant: str, now_s: float) -> None:
        """Records Perry's /zone/occupant heartbeat and current occupant name."""
        self.heartbeat.beat(now_s)
        self.client.update(occupant=occupant)

    def on_perry_gate(self, gate_closed: bool) -> None:
        """Updates Perry's gate_closed flag from /perry/state."""
        self.client.update(gate_closed=gate_closed)

    def is_granted(self, now_s: float) -> bool:
        """Returns True when this robot holds the zone and heartbeat is fresh."""
        return self.client.is_granted(self.heartbeat, now_s)

    def is_ready_to_enter(self, now_s: float) -> bool:
        """Returns True when Perry's heartbeat is fresh and the gate allows entry."""
        return self.client.is_ready_to_enter(self.heartbeat, now_s)

    def status_label(self, now_s: float) -> str:
        """Returns a human-readable Perry zone status string for the :8081 UI."""
        if not self.heartbeat.is_alive(now_s):
            return "NO_HEARTBEAT"
        if self.client.gate_closed:
            return "GATE_CLOSED"
        if self.client.holds_zone:
            return "HELD_BY_US"
        if self.client.occupant:
            return f"HELD_BY_{self.client.occupant.upper()}"
        return "FREE"

    def sync(
        self,
        *,
        want_zone: bool,
        release_zone: bool,
        delivered_color: CubeColor | None,
        now_s: float,
    ) -> None:
        """Updates ZoneClient and sends any due /zone/request or /zone/release calls."""
        if release_zone:
            self.client.request_release(delivered_color)
        else:
            self.client.update(want=want_zone)

        self._drop_expired_calls(now_s)
        if self.client.should_release() and self._rel_future is None:
            self._send_release(now_s)
        elif self.client.should_request(now_s) and self._req_future is None:
            self._send_request(now_s)

    def _drop_expired_calls(self, now_s: float) -> None:
        if is_call_expired(self._req_sent_s, now_s, timeout_s=self._call_timeout_s):
            self._req_client.remove_pending_request(self._req_future)
            self._req_future = None
            self._req_sent_s = None

        if is_call_expired(self._rel_sent_s, now_s, timeout_s=self._call_timeout_s):
            self._rel_client.remove_pending_request(self._rel_future)
            self._rel_future = None
            self._rel_sent_s = None
            self.client.restore_release(delivered=self._rel_sent[0], color=self._rel_sent[1])

    def _send_request(self, now_s: float) -> None:
        if not self._req_client.service_is_ready():
            return
        self.client.note_requested(now_s)
        req = RequestZone.Request()
        req.robot = self._robot_name
        self._req_sent_s = now_s
        self._req_future = self._req_client.call_async(req)
        self._req_future.add_done_callback(self._on_request_done)

    def _send_release(self, now_s: float) -> None:
        if not self._rel_client.service_is_ready():
            return
        delivered, color = self.client.pop_release()
        req = ReleaseZone.Request()
        req.robot = self._robot_name
        req.delivered = delivered
        req.color = color
        self._rel_sent = (delivered, color)
        self._rel_sent_s = now_s
        self._rel_future = self._rel_client.call_async(req)
        self._rel_future.add_done_callback(self._on_release_done)

    def _on_request_done(self, future) -> None:
        if future is not self._req_future:
            return
        self._req_future = None
        self._req_sent_s = None
        try:
            response = future.result()
        except Exception as exc:
            self._node.get_logger().warning(f"Zone request error: {exc}")
            return
        if response.granted:
            self.client.accept_grant()
        elif response.holder:
            self.client.update(occupant=str(response.holder))

    def _on_release_done(self, future) -> None:
        if future is not self._rel_future:
            return
        self._rel_future = None
        self._rel_sent_s = None
        try:
            response = future.result()
        except Exception as exc:
            self._node.get_logger().warning(f"Zone release error: {exc}")
            return
        # ok=False means Perry no longer lists us as holder: either way we do not hold it.
        self.client.acknowledge_release()
        self._node.get_logger().info(
            f"Zone released at {time.monotonic():.1f}s ok={response.ok} "
            f"delivered={self._rel_sent[0]}"
        )
