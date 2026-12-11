"""Ensures planned red clearance includes the same documented geometry as the guard."""

import math

from fleet_core.constants import CUBE_SIZE_M, ROBOT_CHASSIS_LENGTH_M, ROBOT_CHASSIS_WIDTH_M
from fleet_core.navigation import NavigationConfig
from fleet_core.traffic import TrafficConfig


def test_should_floor_planned_clearances_at_nominal_chassis_and_red_geometry():
    radius = (
        math.hypot(ROBOT_CHASSIS_LENGTH_M, ROBOT_CHASSIS_WIDTH_M) + math.sqrt(2) * CUBE_SIZE_M
    ) / 2
    config = NavigationConfig()
    assert config.red_transit_radius_m >= radius
    assert config.corridor_half_width_m >= radius
    assert TrafficConfig(robot_name="phineas").red_clearance_m >= radius
