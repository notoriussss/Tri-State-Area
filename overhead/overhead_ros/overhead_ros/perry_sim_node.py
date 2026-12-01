"""Thin ROS 2 adapter exposing PerrySimulator over Perry's contract and web panel."""

import threading
import time

import rclpy
from multirobot_interfaces.msg import RobotState
from multirobot_interfaces.srv import (
    ReleaseZone,
    RequestZone,
)
from overhead_core.constants import (
    DEFAULT_WEB_HOST,
    LOG_PERRY_SIM_REAL_PERRY_DETECTED,
    LOG_PERRY_SIM_STARTED_FMT,
    LOG_PERRY_SIM_STARTED_NO_PANEL_FMT,
    LOG_PERRY_SIM_SUBSCRIBERS_FMT,
    PERRY_PANEL_PORT,
    PERRY_ROBOT_NAME,
    PERRY_SIM_DETECT_REAL_S,
    PERRY_SIM_MIN_RATE_HZ,
    PERRY_SIM_RATE_HZ,
    THREAD_JOIN_TIMEOUT_S,
    PerrySimMode,
)
from overhead_core.perry_panel import (
    PerryPanelHandlers,
    PerryPanelServer,
    create_perry_panel_server,
)
from overhead_core.perry_sim import PerrySimulator
from rclpy.node import Node
from std_msgs.msg import String

from overhead_ros.ros_names import (
    PARAM_DETECT_REAL_PERRY_S,
    PARAM_MODE,
    PARAM_PANEL_HOST,
    PARAM_PANEL_PORT,
    PARAM_RATE_HZ,
    PERRY_SIM_NODE_NAME,
    PERRY_STATE_QOS,
    PERRY_STATE_TOPIC,
    PERRY_ZONE_RELEASE_SERVICE,
    PERRY_ZONE_REQUEST_SERVICE,
    ZONE_OCCUPANT_QOS,
    ZONE_OCCUPANT_TOPIC,
)


class RealPerryDetectedError(RuntimeError):
    """Raised when /zone/request already exists on the ROS graph at startup."""


class PerrySimNode(Node):
    """Simulates Perry's ROS 2 topics and zone services with a web control panel."""

    def __init__(self) -> None:
        """Validates no real Perry is active, initializes simulator, ROS links, and panel."""
        super().__init__(PERRY_SIM_NODE_NAME)

        # Set first: destroy_node() calls shutdown() even when startup aborts below.
        self._panel_server: PerryPanelServer | None = None
        self._panel_thread: threading.Thread | None = None
        self._is_shut_down = False
        self._last_subscriber_count = -1

        self._declare_parameters()
        self._load_parameters()
        self._abort_if_real_perry_active()

        self._sim = PerrySimulator(mode=self._mode)

        self._create_ros_interfaces()
        self._start_panel_server()
        self._publish_state()

    @property
    def panel_port(self) -> int | None:
        """Returns the bound HTTP port of the puppeteer panel, or None if disabled."""
        if self._panel_server is None:
            return None
        return int(self._panel_server.server_address[1])

    @property
    def simulator(self) -> PerrySimulator:
        """Returns the underlying pure PerrySimulator instance."""
        return self._sim

    def _declare_parameters(self) -> None:
        """Declares Perry simulator ROS parameters using package constants as defaults."""
        self.declare_parameter(
            PARAM_PANEL_HOST,
            DEFAULT_WEB_HOST,
        )
        self.declare_parameter(
            PARAM_PANEL_PORT,
            PERRY_PANEL_PORT,
        )
        self.declare_parameter(
            PARAM_MODE,
            PerrySimMode.AUTO.value,
        )
        self.declare_parameter(
            PARAM_RATE_HZ,
            PERRY_SIM_RATE_HZ,
        )
        self.declare_parameter(
            PARAM_DETECT_REAL_PERRY_S,
            PERRY_SIM_DETECT_REAL_S,
        )

    def _load_parameters(self) -> None:
        """Loads and validates configured node parameters."""
        self._panel_host = str(self.get_parameter(PARAM_PANEL_HOST).value)
        self._panel_port = int(self.get_parameter(PARAM_PANEL_PORT).value)
        raw_mode = str(self.get_parameter(PARAM_MODE).value).strip().lower()
        self._mode = PerrySimMode(raw_mode)
        self._rate_hz = float(self.get_parameter(PARAM_RATE_HZ).value)
        self._detect_real_perry_s = float(
            self.get_parameter(PARAM_DETECT_REAL_PERRY_S).value,
        )

    def _abort_if_real_perry_active(self) -> None:
        """Refuses startup when /zone/request is already served on the ROS graph."""
        probe_client = self.create_client(
            RequestZone,
            PERRY_ZONE_REQUEST_SERVICE,
        )
        try:
            is_real_perry_present = probe_client.wait_for_service(
                timeout_sec=max(
                    0.0,
                    self._detect_real_perry_s,
                ),
            )
        finally:
            self.destroy_client(probe_client)

        if is_real_perry_present:
            self.get_logger().error(LOG_PERRY_SIM_REAL_PERRY_DETECTED)
            self.destroy_node()
            raise RealPerryDetectedError(LOG_PERRY_SIM_REAL_PERRY_DETECTED)

    def _create_ros_interfaces(self) -> None:
        """Creates /zone/occupant and /perry/state publishers, services, and 2 Hz timer."""
        self._occupant_pub = self.create_publisher(
            String,
            ZONE_OCCUPANT_TOPIC,
            ZONE_OCCUPANT_QOS,
        )
        self._state_pub = self.create_publisher(
            RobotState,
            PERRY_STATE_TOPIC,
            PERRY_STATE_QOS,
        )
        self._zone_req_srv = self.create_service(
            RequestZone,
            PERRY_ZONE_REQUEST_SERVICE,
            self._on_zone_request,
        )
        self._zone_rel_srv = self.create_service(
            ReleaseZone,
            PERRY_ZONE_RELEASE_SERVICE,
            self._on_zone_release,
        )

        publish_period_s = 1.0 / max(
            PERRY_SIM_MIN_RATE_HZ,
            self._rate_hz,
        )
        self._publish_timer = self.create_timer(
            publish_period_s,
            self._publish_state,
        )

    def _build_panel_handlers(self) -> PerryPanelHandlers:
        """Builds HTTP panel callbacks feeding the local monotonic clock into PerrySimulator."""
        return PerryPanelHandlers(
            set_mode=lambda mode: self._sim.set_mode(
                mode,
                time.monotonic(),
            ),
            set_state=lambda state: self._sim.set_state(
                state,
                time.monotonic(),
            ),
            set_zone_cubes=lambda count: self._sim.set_zone_cubes(
                count,
                time.monotonic(),
            ),
            force_grant=lambda robot: self._sim.force_grant(
                robot,
                time.monotonic(),
            ),
            force_release=lambda: self._sim.force_release(time.monotonic()),
            add_delivery=lambda color: self._sim.add_delivery(
                color,
                time.monotonic(),
            ),
            set_parked_ok=lambda parked_ok: self._sim.set_parked_ok(
                parked_ok,
                time.monotonic(),
            ),
        )

    def _start_panel_server(self) -> None:
        """Starts the HTTP puppeteer panel server when panel_port >= 0."""
        if self._panel_port < 0:
            self.get_logger().info(
                LOG_PERRY_SIM_STARTED_NO_PANEL_FMT.format(self._mode.value),
            )
            return

        self._panel_server = create_perry_panel_server(
            self._panel_host,
            self._panel_port,
            state_provider=lambda: self._sim.snapshot(time.monotonic()),
            handlers=self._build_panel_handlers(),
        )
        self._panel_thread = threading.Thread(
            target=self._panel_server.serve_forever,
            daemon=True,
        )
        self._panel_thread.start()
        self.get_logger().info(
            LOG_PERRY_SIM_STARTED_FMT.format(
                self._mode.value,
                self._panel_host,
                self.panel_port,
            ),
        )

    def _publish_state(self) -> None:
        """Publishes /zone/occupant and /perry/state using the latest simulator snapshot."""
        snap = self._sim.snapshot(time.monotonic())

        occ_msg = String()
        occ_msg.data = snap.occupant_msg
        self._occupant_pub.publish(occ_msg)
        self._log_subscriber_changes()

        state_msg = RobotState()
        state_msg.stamp = self.get_clock().now().to_msg()
        state_msg.robot = PERRY_ROBOT_NAME
        state_msg.state = snap.state.value
        state_msg.carrying = snap.carrying
        state_msg.delivered = snap.delivered_total
        state_msg.gate_closed = snap.gate_closed
        self._state_pub.publish(state_msg)

    def _log_subscriber_changes(self) -> None:
        """Logs the number of matched occupant subscribers whenever it changes."""
        count = self._occupant_pub.get_subscription_count()
        if count == self._last_subscriber_count:
            return

        self._last_subscriber_count = count
        self.get_logger().info(LOG_PERRY_SIM_SUBSCRIBERS_FMT.format(count))

    def _on_zone_request(
        self,
        request: RequestZone.Request,
        response: RequestZone.Response,
    ) -> RequestZone.Response:
        """Handles /zone/request synchronously using PerrySimulator."""
        granted, holder, lease_s = self._sim.request_zone(
            str(request.robot),
            time.monotonic(),
        )
        response.granted = granted
        response.holder = holder
        response.lease_seconds = float(lease_s)
        return response

    def _on_zone_release(
        self,
        request: ReleaseZone.Request,
        response: ReleaseZone.Response,
    ) -> ReleaseZone.Response:
        """Handles /zone/release synchronously using PerrySimulator."""
        ok, delivered_total = self._sim.release_zone(
            str(request.robot),
            bool(request.delivered),
            str(request.color),
            now_s=time.monotonic(),
        )
        response.ok = ok
        response.delivered_total = int(delivered_total)
        return response

    def shutdown(self) -> None:
        """Idempotently stops the HTTP puppeteer panel server and joins its thread."""
        if self._is_shut_down:
            return
        self._is_shut_down = True

        if self._panel_server is not None:
            self._panel_server.stop()
            self._panel_server = None

        if self._panel_thread is not None:
            self._panel_thread.join(timeout=THREAD_JOIN_TIMEOUT_S)
            self._panel_thread = None

    def destroy_node(self) -> bool:
        """Stops the panel server before tearing down the ROS 2 node."""
        self.shutdown()
        return super().destroy_node()


def main(args: list[str] | None = None) -> int:
    """Entry point for perry_sim."""
    rclpy.init(args=args)
    try:
        node = PerrySimNode()
    except (RealPerryDetectedError, ValueError):
        if rclpy.ok():
            rclpy.shutdown()
        return 1

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
