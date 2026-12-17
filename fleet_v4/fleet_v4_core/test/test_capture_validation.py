"""Cross validation of web preview, plan, and execution for both measured robots."""

import sys
from pathlib import Path

import pytest
from fleet_v4_core.constants import (
    PlannerState,
    RobotMode,
    RobotName,
)
from fleet_v4_core.robot_geometry import measured_geometry_for
from fleet_v4_core.types import (
    CubeObservation,
    Pose2D,
    RobotStatusSnapshot,
)
from scoop_sim import (
    CONFIDENCE,
    CUBE_RADIUS_M,
    node_arena_config,
    node_fsm_config,
    run_capture,
)

ROS_PKG_ROOT = str(Path(__file__).resolve().parents[2] / "fleet_v4_ros")
if ROS_PKG_ROOT not in sys.path:
    sys.path.insert(0, ROS_PKG_ROOT)

from fleet_v4_ros.web_payload import (  # noqa: E402
    WebPayloadInputs,
    build_web_status_payload,
)

ROBOTS = (RobotName.FERB.value, RobotName.PHINEAS.value)
START = Pose2D(0.25, 0.35, 0.0)
FREE_CUBES_XY = (
    (0.55, 0.35),
    (0.60, 0.45),
    (0.55, 0.25),
    (0.45, 0.48),
    (0.70, 0.33),
)
BORDER_CUBES_XY = (
    (0.50, 0.04),
    (0.55, 0.66),
)
LATENCY_BORDER_CUBES_XY = (
    (0.06, 0.35),
    (0.55, 0.65),
    (0.55, 0.05),
    (1.06, 0.14),
    (1.06, 0.56),
)
DOORWAY_MARGIN_CUBES_XY = (
    (1.10, 0.355),
    (1.12, 0.35),
    (1.14, 0.36),
    (1.18, 0.355),
)
MAX_RED_TRAVEL_M = 0.001


@pytest.mark.parametrize("robot_name", ROBOTS)
@pytest.mark.parametrize("cube_xy", FREE_CUBES_XY)
def test_should_deliver_without_retreating_when_cube_is_free(
    robot_name: str,
    cube_xy: tuple[float, float],
) -> None:
    run = run_capture(robot_name, START, cube_xy=cube_xy)

    assert run.is_delivered
    assert run.recover_reasons == []
    assert run.min_border_gap_m > 0.0


@pytest.mark.parametrize("robot_name", ROBOTS)
def test_should_push_at_once_when_cube_is_already_in_the_scoop(robot_name: str) -> None:
    seated_x_m = measured_geometry_for(robot_name).blade_x_m + CUBE_RADIUS_M

    run = run_capture(robot_name, START, cube_xy=(START.x_m + seated_x_m, START.y_m))

    assert run.is_delivered
    assert run.recover_reasons == []
    assert run.states[0] == PlannerState.PUSH


@pytest.mark.parametrize("robot_name", ROBOTS)
@pytest.mark.parametrize("red_xy", [(0.55, 0.46), (0.55, 0.24), (0.40, 0.35)])
def test_should_deliver_without_touching_red_cube_when_it_is_close(
    robot_name: str,
    red_xy: tuple[float, float],
) -> None:
    run = run_capture(robot_name, START, cube_xy=(0.55, 0.35), red_xy=red_xy)

    assert run.is_delivered
    assert run.red_travel_m <= MAX_RED_TRAVEL_M


@pytest.mark.parametrize("robot_name", ROBOTS)
@pytest.mark.parametrize("cube_xy", BORDER_CUBES_XY)
def test_should_deliver_inside_the_tape_when_cube_is_next_to_the_border(
    robot_name: str,
    cube_xy: tuple[float, float],
) -> None:
    run = run_capture(robot_name, START, cube_xy=cube_xy)

    assert run.is_delivered
    assert run.min_border_gap_m > 0.0


def test_should_follow_the_same_states_on_both_robots_when_cube_is_free() -> None:
    ferb, phineas = (run_capture(name, START, cube_xy=(0.55, 0.35)) for name in ROBOTS)

    assert ferb.states == phineas.states


@pytest.mark.parametrize("robot_name", ROBOTS)
@pytest.mark.parametrize("cube_xy", FREE_CUBES_XY)
def test_should_preview_on_the_web_the_pose_that_the_robot_drives_to(
    robot_name: str,
    cube_xy: tuple[float, float],
) -> None:
    mission = node_fsm_config(robot_name).mission
    cube = CubeObservation(1, mission.target_color, cube_xy[0], cube_xy[1], CONFIDENCE)

    run = run_capture(robot_name, START, cube_xy=cube_xy, limit_s=0.1)
    payload = build_web_status_payload(
        WebPayloadInputs(
            now_s=0.0,
            robot_name=robot_name,
            peer_name="peer",
            target_color=mission.target_color,
            pre_zone_xy=mission.pre_zone_xy,
            auto_enabled=False,
            fsm_state="MANUAL",
            hal_status=RobotStatusSnapshot(False, 0.0, 20, RobotMode.RUN),
            line_text="",
            zone_status_text="",
            own_pose=START,
            peer_pose=None,
            world_age_s=0.0,
            pose_lost=False,
            pose_lost_s=0.0,
            cubes=(cube,),
            active_plan=None,
            peer_plan=None,
            last_guard=None,
            arena_cfg=node_arena_config(robot_name),
        )
    )

    assert payload["target_cube_id"] == run.first_target_id == 1
    assert run.first_approach_pose is not None
    assert payload["path"][-1] == pytest.approx(
        (run.first_approach_pose.x_m, run.first_approach_pose.y_m),
        abs=0.001,
    )


@pytest.mark.parametrize("robot_name", ROBOTS)
@pytest.mark.parametrize("cube_xy", LATENCY_BORDER_CUBES_XY)
def test_should_keep_all_corners_inside_borders_under_150ms_latency_and_noise(
    robot_name: str,
    cube_xy: tuple[float, float],
) -> None:
    run = run_capture(
        robot_name,
        START,
        cube_xy=cube_xy,
        limit_s=25.0,
        camera_latency_s=0.15,
        pose_noise_m=0.012,
        match_node_guards=True,
    )

    assert run.min_border_gap_m > 0.0


@pytest.mark.parametrize("robot_name", ROBOTS)
@pytest.mark.parametrize("cube_xy", DOORWAY_MARGIN_CUBES_XY)
def test_should_deliver_cube_starting_inside_doorway_margin_for_both_robots(
    robot_name: str,
    cube_xy: tuple[float, float],
) -> None:
    run = run_capture(
        robot_name,
        Pose2D(0.82, 0.355, 0.0),
        cube_xy=cube_xy,
        match_node_guards=True,
    )

    assert run.is_delivered is True
    assert run.min_border_gap_m > 0.0
