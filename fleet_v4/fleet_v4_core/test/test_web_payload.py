"""Unit tests for the pure :8081 JSON payload builder (fleet_v4_ros.web_payload)."""

import sys
from pathlib import Path

from fleet_v4_core.constants import (
    ZONE_ENTRY_MAX_Y_M,
    ZONE_ENTRY_MIN_Y_M,
    ZONE_FUNNEL_MAX_Y_M,
    ZONE_FUNNEL_MIN_Y_M,
    CubeColor,
    CubeTag,
    DeliverPhase,
    PlannerState,
    RobotMode,
)
from fleet_v4_core.types import (
    CubeObservation,
    PlanSnapshot,
    Pose2D,
    RobotStatusSnapshot,
)

ROS_PKG_ROOT = str(Path(__file__).resolve().parents[2] / "fleet_v4_ros")
if ROS_PKG_ROOT not in sys.path:
    sys.path.insert(0, ROS_PKG_ROOT)

from fleet_v4_ros.web_payload import (  # noqa: E402
    WebPayloadInputs,
    build_web_status_payload,
)


def test_should_build_complete_arena_map_payload_with_preview_path_and_tags() -> None:
    # Cube #1 at (0.64, 0.31) -> A=(0.50, 0.31); red #2 sits between robot and A.
    cubes = (
        CubeObservation(1, CubeColor.YELLOW, 0.64, 0.31, 0.95),
        CubeObservation(2, CubeColor.RED, 0.34, 0.31, 0.95),
        CubeObservation(3, CubeColor.BLUE, 0.60, 0.45, 0.95),
    )
    peer_plan = PlanSnapshot(
        name="phineas",
        state=PlannerState.GO_TO_APPROACH,
        target_cube_id=3,
        target_pose=Pose2D(0.46, 0.45, 0.0),
        path=((0.25, 0.50), (0.46, 0.45)),
        received_at_s=9.9,
    )

    payload = build_web_status_payload(
        WebPayloadInputs(
            now_s=10.0,
            robot_name="ferb",
            peer_name="phineas",
            target_color=CubeColor.YELLOW,
            pre_zone_xy=(0.85, 0.31),
            auto_enabled=False,
            fsm_state="MANUAL",
            hal_status=RobotStatusSnapshot(False, 0.0, 20, RobotMode.RUN),
            line_text="white (140 mV)",
            zone_status_text="FREE",
            own_pose=Pose2D(0.18, 0.31, 0.0),
            peer_pose=Pose2D(0.25, 0.50, 0.0),
            world_age_s=0.04,
            pose_lost=False,
            pose_lost_s=0.0,
            cubes=cubes,
            active_plan=None,
            peer_plan=peer_plan,
            last_guard=None,
        )
    )

    assert payload["target_cube_id"] == 1
    assert len(payload["path"]) >= 3  # detours around red cube #2 at (0.36, 0.31)
    assert len(payload["peer_path"]) == 2
    assert payload["peer_state"] == "GO_TO_APPROACH"
    tags = {item["id"]: item["tag"] for item in payload["cubes"]}
    assert tags[1] == "reachable"
    assert tags[2] == "red_obstacle"
    assert tags[3] == "other_robot"


def test_should_tag_blocked_by_peer_and_slot_near_cube_in_payload() -> None:
    cubes = (
        CubeObservation(11, CubeColor.BLUE, 0.86, 0.28, 0.95),
        CubeObservation(71, CubeColor.BLUE, 0.60, 0.18, 0.95),
    )

    payload = build_web_status_payload(
        WebPayloadInputs(
            now_s=10.0,
            robot_name="phineas",
            peer_name="ferb",
            target_color=CubeColor.BLUE,
            pre_zone_xy=(0.85, 0.40),
            auto_enabled=False,
            fsm_state="MANUAL",
            hal_status=RobotStatusSnapshot(False, 0.0, 20, RobotMode.RUN),
            line_text="white (140 mV)",
            zone_status_text="FREE",
            own_pose=Pose2D(0.26, 0.48, 0.0),
            peer_pose=Pose2D(0.60, 0.11, 0.0),
            world_age_s=0.02,
            pose_lost=False,
            pose_lost_s=0.0,
            cubes=cubes,
            active_plan=None,
            peer_plan=None,
            last_guard=None,
            front_camera_active=True,
            front_camera_text="picamera2 | cube err=+0.15 area=2.4%",
            last_target_release_reason="delivered",
        )
    )

    tags = {item["id"]: item["tag"] for item in payload["cubes"]}
    assert tags[11] == "reachable"
    assert tags[71] == "blocked_by_peer"
    assert payload["front_camera_active"] is True
    assert payload["front_camera_text"] == "picamera2 | cube err=+0.15 area=2.4%"
    assert payload["last_target_release_reason"] == "delivered"
    # Each robot is drawn with its own scoop: Phineas's wings are 3.5 cm longer than Ferb's.
    own_geometry = payload["own_geometry"]
    peer_geometry = payload["peer_geometry"]
    assert round(own_geometry["tip_x_m"] - peer_geometry["tip_x_m"], 3) == 0.035
    assert own_geometry["rear_x_m"] < 0.0 < own_geometry["blade_x_m"] < own_geometry["tip_x_m"]


def test_should_expose_doorway_entry_bounds_and_tag_doorway_cube_reachable() -> None:
    cubes = (CubeObservation(15, CubeColor.YELLOW, 1.12, 0.355, 0.95),)

    payload = build_web_status_payload(
        WebPayloadInputs(
            now_s=10.0,
            robot_name="ferb",
            peer_name="phineas",
            target_color=CubeColor.YELLOW,
            pre_zone_xy=(0.85, 0.31),
            auto_enabled=True,
            fsm_state=PlannerState.GO_TO_APPROACH.value,
            hal_status=RobotStatusSnapshot(False, 0.0, 20, RobotMode.RUN),
            line_text="white",
            zone_status_text="FREE",
            own_pose=Pose2D(0.90, 0.355, 0.0),
            peer_pose=None,
            world_age_s=0.02,
            pose_lost=False,
            pose_lost_s=0.0,
            cubes=cubes,
            active_plan=None,
            peer_plan=None,
            last_guard=None,
            front_camera_active=False,
            front_camera_text="",
            last_target_release_reason="",
        )
    )

    tags = {item["id"]: item["tag"] for item in payload["cubes"]}
    assert payload["deliver_phase"] == DeliverPhase.ALIGN_AND_APPROACH.value
    assert payload["arena"]["zone_entry_min_y_m"] == ZONE_ENTRY_MIN_Y_M
    assert payload["arena"]["zone_entry_max_y_m"] == ZONE_ENTRY_MAX_Y_M
    assert payload["arena"]["zone_funnel_min_y_m"] == ZONE_FUNNEL_MIN_Y_M
    assert payload["arena"]["zone_funnel_max_y_m"] == ZONE_FUNNEL_MAX_Y_M
    assert tags[15] == CubeTag.REACHABLE.value
