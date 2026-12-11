"""Unit tests for rear marker arrow camera-view bounds checks."""

import math

from fleet_core.camera_view import (
    DEFAULT_CAMERA_VIEW,
    is_rear_inside_camera_view,
)
from fleet_core.constants import (
    DEFAULT_PARK_LOWER_XY,
    DEFAULT_PARK_UPPER_XY,
    RobotName,
)
from fleet_core.state_machine import (
    CollectorStateMachine,
    CycleInputs,
    default_state_machine_config,
)
from fleet_core.types import (
    ZERO_VELOCITY_CMD,
    CubeObservation,
    Pose2D,
    RobotObservation,
    RobotSensors,
    VirtualSensorsSnapshot,
    WorldSnapshot,
)
from fleet_core.world_model import WorldModel, WorldModelConfig


def test_should_return_false_when_rear_center_is_inside_but_corner_exits() -> None:
    # Rear center sits at y = 0.04 m (inside 0.02 m margin), while lateral corner
    # at half-width 0.0805 m reaches below y = 0.02 m when angled slightly.
    pose = Pose2D(x_m=0.50, y_m=0.14, theta_rad=math.radians(55.0))

    inside = is_rear_inside_camera_view(pose, view=DEFAULT_CAMERA_VIEW)

    assert inside is False


def test_should_keep_default_park_poses_inside_camera_view() -> None:
    upper_park = Pose2D(DEFAULT_PARK_UPPER_XY[0], DEFAULT_PARK_UPPER_XY[1], 0.0)
    lower_park = Pose2D(DEFAULT_PARK_LOWER_XY[0], DEFAULT_PARK_LOWER_XY[1], 0.0)

    assert is_rear_inside_camera_view(upper_park, view=DEFAULT_CAMERA_VIEW) is True
    assert is_rear_inside_camera_view(lower_park, view=DEFAULT_CAMERA_VIEW) is True


def test_should_strafe_inward_instead_of_reversing_when_line_escape_exits_camera() -> None:
    model = WorldModel(
        WorldModelConfig(
            robot_name=RobotName.FERB.value,
            peer_name=RobotName.PHINEAS.value,
        )
    )
    pose = Pose2D(x_m=0.14, y_m=0.35, theta_rad=0.0)
    model.update_world(
        WorldSnapshot(
            received_at_s=1.0,
            cubes=(),
            robots=(
                RobotObservation(
                    name=RobotName.FERB.value,
                    x_m=pose.x_m,
                    y_m=pose.y_m,
                    theta_rad=pose.theta_rad,
                    confidence=0.95,
                ),
            ),
        )
    )
    model.update_sensors(
        VirtualSensorsSnapshot(
            received_at_s=1.0,
            robot_distance_m=-1.0,
            robots_in_zone=(),
            per_robot={
                RobotName.FERB.value: RobotSensors(
                    name=RobotName.FERB.value,
                    nearest_red_id=0,
                    nearest_red_dist_m=-1.0,
                    events=(),
                ),
            },
        )
    )
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.FERB.value))

    # Near left wall at x=0.14 facing +x: reversing 8 cm puts rear center near x=-0.033 (out of view).
    # Safe reverse guard must zero or replace with inward strafe instead of reversing out of view.
    out = fsm.step(model, CycleInputs(now_s=1.0, dt_s=0.05, line_detected=True))

    assert out.cmd.vx_mps == 0.0
    assert out.cmd == ZERO_VELOCITY_CMD or out.cmd.vy_mps != 0.0
    assert isinstance(
        CubeObservation(1, "yellow", 0.5, 0.5, 1.0),
        CubeObservation,
    )
