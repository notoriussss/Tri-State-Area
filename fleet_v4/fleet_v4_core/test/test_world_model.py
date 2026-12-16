"""Unit tests for fleet_v4_core.world_model."""

import pytest
from fleet_v4_core.constants import CubeColor, ObstacleLevel
from fleet_v4_core.types import (
    CubeObservation,
    RobotObservation,
    RobotObstacles,
    RobotSensors,
    VirtualSensorsSnapshot,
    WorldSnapshot,
)
from fleet_v4_core.world_model import WorldModel, WorldModelConfig


def test_should_return_fresh_poses_cubes_and_obstacles_using_local_clock() -> None:
    wm = WorldModel(WorldModelConfig(robot_name="ferb", peer_name="phineas"))
    wm.update_world(
        WorldSnapshot(
            received_at_s=10.0,
            cubes=(
                CubeObservation(1, CubeColor.YELLOW, 0.40, 0.30, 0.9),
                CubeObservation(2, CubeColor.RED, 0.55, 0.30, 0.9),
                CubeObservation(3, CubeColor.YELLOW, 0.20, 0.20, 0.2),
            ),
            robots=(
                RobotObservation("ferb", 0.25, 0.31, 0.0, 0.95),
                RobotObservation("phineas", 0.65, 0.40, 0.0, 0.90),
            ),
        )
    )
    wm.update_sensors(
        VirtualSensorsSnapshot(
            received_at_s=10.0,
            robot_distance_m=0.41,
            robots_in_zone=(),
            per_robot={"ferb": RobotSensors("ferb", 2, 0.30, ("near:red:2",))},
            per_robot_obstacles={
                "ferb": RobotObstacles("ferb", (0.3,) * 8, ObstacleLevel.SLOW)
            },
        )
    )

    own = wm.own_pose(10.2)
    peer = wm.peer_pose(10.2)
    yellows = wm.cubes_by_color(CubeColor.YELLOW, 10.2)
    radar = wm.own_obstacles(10.2)
    stale_own = wm.own_pose(10.6)

    assert own is not None and own.x_m == pytest.approx(0.25)
    assert peer is not None and peer.x_m == pytest.approx(0.65)
    assert len(yellows) == 1 and yellows[0].cube_id == 1
    assert radar is not None and radar.level == ObstacleLevel.SLOW
    assert wm.has_virtual_event("near:red:2", 10.2) is True
    assert stale_own is None


def test_should_distinguish_individual_pose_loss_from_stale_world() -> None:
    wm = WorldModel(WorldModelConfig(robot_name="ferb", peer_name="phineas"))
    wm.update_world(
        WorldSnapshot(
            received_at_s=10.0,
            cubes=(),
            robots=(RobotObservation("phineas", 0.65, 0.40, 0.0, 0.90),),
        )
    )

    assert wm.is_own_pose_missing_while_world_fresh(10.1) is True
    assert wm.is_own_pose_missing_while_world_fresh(11.0) is False
