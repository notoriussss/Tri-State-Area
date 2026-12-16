"""Single source of truth for the body and scoop geometry of each collector.

Every ``*_x_m`` value is measured along the heading (+x forward) from the pose published by the
overhead camera, which is not the body center: it is the roof-arrow centroid moved forward by
``POSE_OFFSET_FROM_ARROW_M``.
"""

import math
from dataclasses import dataclass

from fleet_v4_core.constants import (
    ARROW_CENTROID_FROM_BASE_RATIO,
    CUBE_SIZE_M,
    FERB_BLADE_GAP_M,
    FERB_SCOOP_REACH_M,
    FERB_SCOOP_WIDTH_M,
    MODEL_BLADE_X_M,
    PHINEAS_BLADE_GAP_M,
    PHINEAS_SCOOP_REACH_M,
    PHINEAS_SCOOP_WIDTH_M,
    POSE_OFFSET_FROM_ARROW_M,
    ROBOT_BODY_LENGTH_M,
    ROBOT_BODY_WIDTH_M,
    ROBOT_CHASSIS_LENGTH_M,
    ROBOT_CHASSIS_WIDTH_M,
    ROBOT_REAR_REACH_M,
    ROBOT_SCOOP_REACH_M,
    ROOF_ARROW_LENGTH_M,
    RobotName,
)


@dataclass(frozen=True)
class RobotGeometry:
    """Ruler-measurable dimensions of one robot plus where its published pose sits.

    Attributes:
        body_length_m: Body length along the heading, without the scoop.
        body_width_m: Body width across the heading.
        rear_reach_m: Distance from the pose back to the rear of the body.
        blade_gap_m: Distance from the body front to the scoop blade.
        scoop_reach_m: Distance from the body front to the wing tips.
        scoop_width_m: Outer distance between both wings.
    """

    body_length_m: float
    body_width_m: float
    rear_reach_m: float
    blade_gap_m: float
    scoop_reach_m: float
    scoop_width_m: float

    @property
    def body_front_x_m(self) -> float:
        """Returns the body front ahead of the pose, in meters."""
        return self.body_length_m - self.rear_reach_m

    @property
    def blade_x_m(self) -> float:
        """Returns the scoop blade ahead of the pose, in meters."""
        return self.body_front_x_m + self.blade_gap_m

    @property
    def contact_x_m(self) -> float:
        """Returns where the center of a cube resting on the blade sits, in meters."""
        return self.blade_x_m + CUBE_SIZE_M / 2.0

    @property
    def scoop_tip_x_m(self) -> float:
        """Returns the wing tips ahead of the pose, in meters."""
        return self.body_front_x_m + self.scoop_reach_m

    @property
    def scoop_sweep_radius_m(self) -> float:
        """Returns the circle radius swept by the wing tips when turning about the pose."""
        return math.hypot(
            self.scoop_tip_x_m,
            self.scoop_width_m / 2.0,
        )


MEASURED_REAR_REACH_M: float = (
    ROOF_ARROW_LENGTH_M * ARROW_CENTROID_FROM_BASE_RATIO + POSE_OFFSET_FROM_ARROW_M
)
_MODEL_FRONT_X_M: float = ROBOT_CHASSIS_LENGTH_M - ROBOT_REAR_REACH_M

# Shared shape used when no robot is named, as in generic tests. The node always picks the
# measured geometry of its own robot.
MODEL_GEOMETRY = RobotGeometry(
    body_length_m=ROBOT_CHASSIS_LENGTH_M,
    body_width_m=ROBOT_CHASSIS_WIDTH_M,
    rear_reach_m=ROBOT_REAR_REACH_M,
    blade_gap_m=MODEL_BLADE_X_M - _MODEL_FRONT_X_M,
    scoop_reach_m=ROBOT_SCOOP_REACH_M - _MODEL_FRONT_X_M,
    scoop_width_m=ROBOT_CHASSIS_WIDTH_M,
)

MEASURED_GEOMETRIES: dict[str, RobotGeometry] = {
    RobotName.FERB.value: RobotGeometry(
        body_length_m=ROBOT_BODY_LENGTH_M,
        body_width_m=ROBOT_BODY_WIDTH_M,
        rear_reach_m=MEASURED_REAR_REACH_M,
        blade_gap_m=FERB_BLADE_GAP_M,
        scoop_reach_m=FERB_SCOOP_REACH_M,
        scoop_width_m=FERB_SCOOP_WIDTH_M,
    ),
    RobotName.PHINEAS.value: RobotGeometry(
        body_length_m=ROBOT_BODY_LENGTH_M,
        body_width_m=ROBOT_BODY_WIDTH_M,
        rear_reach_m=MEASURED_REAR_REACH_M,
        blade_gap_m=PHINEAS_BLADE_GAP_M,
        scoop_reach_m=PHINEAS_SCOOP_REACH_M,
        scoop_width_m=PHINEAS_SCOOP_WIDTH_M,
    ),
}


def measured_geometry_for(robot_name: str) -> RobotGeometry:
    """Returns the measured geometry of a collector, or the shared model if it is unknown."""
    return MEASURED_GEOMETRIES.get(
        robot_name,
        MODEL_GEOMETRY,
    )
