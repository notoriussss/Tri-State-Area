"""Regression tests for fail-closed geometry and zone release."""

import math

import pytest
from fleet_core.constants import PlannerState, VirtualSensorEvent
from fleet_core.footprint import is_border_motion_safe
from fleet_core.navigation import plan_transit_waypoints
from fleet_core.state_machine import (
    CollectorStateMachine,
    CycleInputs,
    default_state_machine_config,
)
from fleet_core.types import (
    Pose2D,
    RobotObservation,
    RobotSensors,
    VelocityCmd,
    VirtualSensorsSnapshot,
    WorldSnapshot,
)
from fleet_core.world_model import WorldModel, WorldModelConfig


def test_should_reject_notch_escape_that_crosses_sidewall():
    assert not is_border_motion_safe(Pose2D(1.15, 0.355, 0), VelocityCmd(-0.01, 0.1, 0), 0.5)


@pytest.mark.parametrize(
    "obstacle", [(0.5, 0.35, math.nan), (math.nan, 0.35, 0.12), (0.5, 0.35, -0.1)]
)
def test_should_reject_invalid_obstacle_geometry(obstacle):
    assert plan_transit_waypoints((0.2, 0.35), (0.8, 0.35), (obstacle,)) == ()


@pytest.mark.parametrize("x,expected", [(1.15, False), (0.65, True)])
def test_should_require_physical_clearance_despite_left_event(x, expected):
    name = "phineas"
    model = WorldModel(WorldModelConfig(robot_name=name, peer_name="ferb"))
    model.update_world(
        WorldSnapshot(received_at_s=1, cubes=(), robots=(RobotObservation(name, x, 0.355, 0, 1),))
    )
    model.update_sensors(
        VirtualSensorsSnapshot(
            received_at_s=1,
            robot_distance_m=-1,
            robots_in_zone=(),
            per_robot={name: RobotSensors(name, 0, -1, (VirtualSensorEvent.LEFT_ZONE.value,))},
        )
    )
    fsm = CollectorStateMachine(default_state_machine_config(name))
    fsm._state = PlannerState.LEAVE
    output = fsm.step(
        model, CycleInputs(now_s=1, dt_s=0.05, line_detected=False, zone_granted=True)
    )
    assert output.release_zone is expected
