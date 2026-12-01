"""ROS 2 integration tests for perry_sim_node."""

import json
import threading
import urllib.request
from typing import Any

import pytest
from conftest import RosTestHarness
from multirobot_interfaces.msg import RobotState
from multirobot_interfaces.srv import (
    ReleaseZone,
    RequestZone,
)
from overhead_core.constants import (
    NO_ZONE_OCCUPANT,
    PERRY_ROBOT_NAME,
    PERRY_SIM_FULL_CUBES,
    PERRY_SIM_LEASE_S,
    CubeColor,
    PerryPanelCommand,
    PerrySimMode,
    PerryState,
    RobotName,
)
from overhead_ros.perry_sim_node import (
    PerrySimNode,
    RealPerryDetectedError,
)
from overhead_ros.ros_names import (
    PARAM_DETECT_REAL_PERRY_S,
    PARAM_MODE,
    PARAM_PANEL_HOST,
    PARAM_PANEL_PORT,
    PARAM_RATE_HZ,
    PERRY_STATE_QOS,
    PERRY_STATE_TOPIC,
    PERRY_ZONE_RELEASE_SERVICE,
    PERRY_ZONE_REQUEST_SERVICE,
    ZONE_OCCUPANT_QOS,
    ZONE_OCCUPANT_TOPIC,
)
from rclpy.node import Node
from std_msgs.msg import String

TESTER_NODE_NAME: str = "perry_sim_tester"
FAKE_REAL_PERRY_NODE_NAME: str = "fake_real_perry"
LOCALHOST: str = "127.0.0.1"
EPHEMERAL_PORT: int = 0
FAST_DETECT_WAIT_S: float = 0.2
TEST_PUBLISH_RATE_HZ: float = 10.0
TOPIC_WAIT_TIMEOUT_S: float = 5.0
SERVICE_TIMEOUT_S: float = 5.0


class _LatestCapture:
    """Thread-safe container storing the latest received ROS message."""

    def __init__(self) -> None:
        """Initializes empty latest-message storage."""
        self._lock = threading.Lock()
        self._latest: Any | None = None

    def record(self, msg: Any) -> None:
        """Stores the most recent received message."""
        with self._lock:
            self._latest = msg

    def latest(self) -> Any | None:
        """Returns the latest received message or None."""
        with self._lock:
            return self._latest


class _ExistingPerryStub(Node):
    """Minimal node advertising /zone/request to trigger real-Perry detection."""

    def __init__(self) -> None:
        """Creates a /zone/request server."""
        super().__init__(FAKE_REAL_PERRY_NODE_NAME)
        self._srv = self.create_service(
            RequestZone,
            PERRY_ZONE_REQUEST_SERVICE,
            self._on_request,
        )

    def _on_request(
        self,
        _request: RequestZone.Request,
        response: RequestZone.Response,
    ) -> RequestZone.Response:
        """Returns a fixed granted=False stub response."""
        response.granted = False
        response.holder = PERRY_ROBOT_NAME
        response.lease_seconds = 0.0
        return response


def _post_panel_command(
    port: int,
    payload: dict[str, Any],
) -> dict[str, Any]:
    """Posts a JSON command to the running node's HTTP panel."""
    req = urllib.request.Request(
        f"http://{LOCALHOST}:{port}/api/command",
        data=json.dumps(payload).encode("utf-8"),
        headers={"Content-Type": "application/json"},
        method="POST",
    )
    with urllib.request.urlopen(req) as resp:
        return json.loads(resp.read().decode("utf-8"))


def _sim_overrides(
    *,
    mode: PerrySimMode = PerrySimMode.AUTO,
) -> dict[str, Any]:
    """Returns fast test parameter overrides for PerrySimNode."""
    return {
        PARAM_PANEL_HOST: LOCALHOST,
        PARAM_PANEL_PORT: EPHEMERAL_PORT,
        PARAM_MODE: mode.value,
        PARAM_RATE_HZ: TEST_PUBLISH_RATE_HZ,
        PARAM_DETECT_REAL_PERRY_S: FAST_DETECT_WAIT_S,
    }


def test_should_publish_expected_occupant_heartbeat_and_state_for_each_perry_state(
    ros_harness: RosTestHarness,
) -> None:
    sim_node = ros_harness.create_node(
        PerrySimNode,
        overrides=_sim_overrides(mode=PerrySimMode.MANUAL),
    )
    tester = Node(TESTER_NODE_NAME)
    occ_capture = _LatestCapture()
    state_capture = _LatestCapture()
    tester.create_subscription(
        String,
        ZONE_OCCUPANT_TOPIC,
        occ_capture.record,
        ZONE_OCCUPANT_QOS,
    )
    tester.create_subscription(
        RobotState,
        PERRY_STATE_TOPIC,
        state_capture.record,
        PERRY_STATE_QOS,
    )
    panel_port = sim_node.panel_port
    assert panel_port is not None

    expected_states = [
        (PerryState.FREE, NO_ZONE_OCCUPANT, False, False),
        (PerryState.STOP, PERRY_ROBOT_NAME, False, True),
        (PerryState.SCANNING, PERRY_ROBOT_NAME, False, False),
        (PerryState.PICKING, PERRY_ROBOT_NAME, False, False),
        (PerryState.DROPPING, PERRY_ROBOT_NAME, True, False),
        (PerryState.BLOCKED, PERRY_ROBOT_NAME, False, True),
    ]

    with ros_harness.run_nodes(
        sim_node,
        tester=tester,
    ):
        for target_state, expected_occ, expected_carrying, expected_gate in expected_states:
            _post_panel_command(
                panel_port,
                {
                    "command": PerryPanelCommand.SET_STATE.value,
                    "state": target_state.value,
                },
            )
            has_match = ros_harness.wait_for(
                lambda s=target_state, o=expected_occ: (
                    occ_capture.latest() is not None
                    and state_capture.latest() is not None
                    and occ_capture.latest().data == o
                    and state_capture.latest().state == s.value
                ),
                timeout_s=TOPIC_WAIT_TIMEOUT_S,
            )
            assert has_match is True
            latest_state = state_capture.latest()
            assert latest_state.robot == PERRY_ROBOT_NAME
            assert latest_state.carrying is expected_carrying
            assert latest_state.gate_closed is expected_gate

        _post_panel_command(
            panel_port,
            {
                "command": PerryPanelCommand.FORCE_GRANT.value,
                "robot": RobotName.PHINEAS.value,
            },
        )
        has_receiving = ros_harness.wait_for(
            lambda: (
                occ_capture.latest() is not None
                and state_capture.latest() is not None
                and occ_capture.latest().data == RobotName.PHINEAS.value
                and state_capture.latest().state == PerryState.RECEIVING.value
            ),
            timeout_s=TOPIC_WAIT_TIMEOUT_S,
        )
        assert has_receiving is True


def test_should_grant_first_robot_and_deny_second_robot_via_zone_request(
    ros_harness: RosTestHarness,
) -> None:
    sim_node = ros_harness.create_node(
        PerrySimNode,
        overrides=_sim_overrides(),
    )
    tester = Node(TESTER_NODE_NAME)
    occ_capture = _LatestCapture()
    tester.create_subscription(
        String,
        ZONE_OCCUPANT_TOPIC,
        occ_capture.record,
        ZONE_OCCUPANT_QOS,
    )
    req_client = tester.create_client(
        RequestZone,
        PERRY_ZONE_REQUEST_SERVICE,
    )

    with ros_harness.run_nodes(
        sim_node,
        tester=tester,
    ):
        phineas_res = ros_harness.call_service(
            req_client,
            RequestZone.Request(robot=RobotName.PHINEAS.value),
            timeout_s=SERVICE_TIMEOUT_S,
        )
        ferb_res = ros_harness.call_service(
            req_client,
            RequestZone.Request(robot=RobotName.FERB.value),
            timeout_s=SERVICE_TIMEOUT_S,
        )
        has_occ = ros_harness.wait_for(
            lambda: (
                occ_capture.latest() is not None
                and occ_capture.latest().data == RobotName.PHINEAS.value
            ),
            timeout_s=TOPIC_WAIT_TIMEOUT_S,
        )

    assert phineas_res.granted is True
    assert phineas_res.holder == RobotName.PHINEAS.value
    assert phineas_res.lease_seconds == pytest.approx(PERRY_SIM_LEASE_S)
    assert ferb_res.granted is False
    assert ferb_res.holder == RobotName.PHINEAS.value
    assert has_occ is True


def test_should_increment_delivered_total_and_publish_state_on_zone_release(
    ros_harness: RosTestHarness,
) -> None:
    sim_node = ros_harness.create_node(
        PerrySimNode,
        overrides=_sim_overrides(),
    )
    tester = Node(TESTER_NODE_NAME)
    state_capture = _LatestCapture()
    tester.create_subscription(
        RobotState,
        PERRY_STATE_TOPIC,
        state_capture.record,
        PERRY_STATE_QOS,
    )
    req_client = tester.create_client(
        RequestZone,
        PERRY_ZONE_REQUEST_SERVICE,
    )
    rel_client = tester.create_client(
        ReleaseZone,
        PERRY_ZONE_RELEASE_SERVICE,
    )

    with ros_harness.run_nodes(
        sim_node,
        tester=tester,
    ):
        req_res = ros_harness.call_service(
            req_client,
            RequestZone.Request(robot=RobotName.PHINEAS.value),
            timeout_s=SERVICE_TIMEOUT_S,
        )
        rel_res = ros_harness.call_service(
            rel_client,
            ReleaseZone.Request(
                robot=RobotName.PHINEAS.value,
                delivered=True,
                color=CubeColor.BLUE.value,
            ),
            timeout_s=SERVICE_TIMEOUT_S,
        )
        has_state = ros_harness.wait_for(
            lambda: (
                state_capture.latest() is not None
                and state_capture.latest().delivered == 1
                and state_capture.latest().state == PerryState.PICKING.value
            ),
            timeout_s=TOPIC_WAIT_TIMEOUT_S,
        )

    assert req_res.granted is True
    assert rel_res.ok is True
    assert rel_res.delivered_total == 1
    assert has_state is True


def test_should_publish_gate_closed_when_zone_cubes_reach_full_threshold(
    ros_harness: RosTestHarness,
) -> None:
    sim_node = ros_harness.create_node(
        PerrySimNode,
        overrides=_sim_overrides(),
    )
    tester = Node(TESTER_NODE_NAME)
    state_capture = _LatestCapture()
    tester.create_subscription(
        RobotState,
        PERRY_STATE_TOPIC,
        state_capture.record,
        PERRY_STATE_QOS,
    )
    req_client = tester.create_client(
        RequestZone,
        PERRY_ZONE_REQUEST_SERVICE,
    )
    panel_port = sim_node.panel_port
    assert panel_port is not None

    with ros_harness.run_nodes(
        sim_node,
        tester=tester,
    ):
        _post_panel_command(
            panel_port,
            {
                "command": PerryPanelCommand.SET_ZONE_CUBES.value,
                "zone_cubes": PERRY_SIM_FULL_CUBES,
            },
        )
        has_gate_closed = ros_harness.wait_for(
            lambda: (
                state_capture.latest() is not None and state_capture.latest().gate_closed is True
            ),
            timeout_s=TOPIC_WAIT_TIMEOUT_S,
        )
        req_res = ros_harness.call_service(
            req_client,
            RequestZone.Request(robot=RobotName.FERB.value),
            timeout_s=SERVICE_TIMEOUT_S,
        )

    assert has_gate_closed is True
    assert req_res.granted is False


def test_should_refuse_to_start_when_zone_request_service_already_exists(
    ros_harness: RosTestHarness,
) -> None:
    existing_perry = _ExistingPerryStub()
    tester = Node(TESTER_NODE_NAME)

    with (
        ros_harness.run_nodes(
            existing_perry,
            tester=tester,
        ),
        pytest.raises(RealPerryDetectedError),
    ):
        ros_harness.create_node(
            PerrySimNode,
            overrides=_sim_overrides(),
        )
