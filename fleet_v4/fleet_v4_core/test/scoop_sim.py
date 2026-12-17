"""Single-robot arena simulation with the measured body, blade, and wings of each collector.

Cubes are discs pushed by rigid rectangles, so a wing can hit, hold, or lose a cube as on the real
robot. Friction, wheel slip, and camera noise are not modeled.
"""

import math
from dataclasses import dataclass, field, replace

from fleet_v4_core.border_guard import limit_reverse_near_border
from fleet_v4_core.constants import (
    CAMERA_PIPELINE_LATENCY_S,
    CONTROL_RATE_HZ,
    FOOTPRINT_LOOKAHEAD_S,
    MEASURED_BORDER_STOP_M,
    RED_PREFERRED_RADIUS_M,
    CubeColor,
    PlannerState,
    RobotName,
)
from fleet_v4_core.footprint_guard import guard_arena_footprint, min_border_gap_m
from fleet_v4_core.math_utils import wrap_angle
from fleet_v4_core.obstacle_guard import ObstacleGuard, ObstacleGuardConfig
from fleet_v4_core.path_planner import PathPlannerConfig
from fleet_v4_core.robot_geometry import RobotGeometry, measured_geometry_for
from fleet_v4_core.state_machine import (
    CollectorStateMachine,
    CycleInputs,
    StateMachineConfig,
    default_state_machine_config,
)
from fleet_v4_core.types import (
    ArenaMapConfig,
    CubeObservation,
    Point2D,
    Pose2D,
    RobotObservation,
    VelocityCmd,
    WorldSnapshot,
)
from fleet_v4_core.world_model import WorldModel, WorldModelConfig
from fleet_v4_core.zone_client import select_free_delivery_slot
from fleet_v4_core.zone_rotation_guard import guard_zone_rotation

CUBE_RADIUS_M = 0.0125
WALL_THICKNESS_M = 0.004
CONTACT_PASSES = 3
PHYSICS_SUBSTEPS = 5
CONFIDENCE = 0.95
TARGET_ID = 1
RED_ID = 2
DT_S = 1.0 / CONTROL_RATE_HZ

Rect = tuple[float, float, float, float]


@dataclass
class CaptureRun:
    """What happened from the start pose until the delivery or the time limit."""

    is_delivered: bool = False
    states: list[PlannerState] = field(default_factory=list)
    recover_reasons: list[str] = field(default_factory=list)
    red_travel_m: float = 0.0
    min_border_gap_m: float = math.inf
    first_approach_pose: Pose2D | None = None
    first_target_id: int = 0


def node_arena_config(robot_name: str) -> ArenaMapConfig:
    """Returns the arena config that collector_node builds from its default parameters."""
    return ArenaMapConfig(
        red_clearance_m=RED_PREFERRED_RADIUS_M,
        border_stop_m=MEASURED_BORDER_STOP_M,
        geometry=measured_geometry_for(robot_name),
    )


def node_fsm_config(robot_name: str) -> StateMachineConfig:
    """Returns the state machine config that collector_node builds from its defaults."""
    config = default_state_machine_config(robot_name)
    planner = PathPlannerConfig(
        preferred_red_radius_m=RED_PREFERRED_RADIUS_M,
        arena=node_arena_config(robot_name),
    )
    return replace(
        config,
        mission=replace(config.mission, planner=planner),
    )


def run_capture(
    robot_name: str,
    start: Pose2D,
    *,
    cube_xy: Point2D,
    red_xy: Point2D | None = None,
    limit_s: float = 60.0,
    camera_latency_s: float = 0.0,
    pose_noise_m: float = 0.0,
    match_node_guards: bool = False,
) -> CaptureRun:
    """Drives one robot through the node pipeline until it delivers its cube."""
    is_ferb = robot_name == RobotName.FERB.value
    peer_name = RobotName.PHINEAS.value if is_ferb else RobotName.FERB.value
    color = CubeColor.YELLOW if is_ferb else CubeColor.BLUE
    arena = node_arena_config(robot_name)
    walls = _robot_walls(arena.geometry)
    world = WorldModel(WorldModelConfig(robot_name, peer_name))
    fsm = CollectorStateMachine(node_fsm_config(robot_name))
    guard = ObstacleGuard(ObstacleGuardConfig(arena=arena))
    positions = {TARGET_ID: cube_xy}
    if red_xy is not None:
        positions[RED_ID] = red_xy
    pose = start
    run = CaptureRun()
    delay_ticks = max(0, int(round(camera_latency_s * CONTROL_RATE_HZ)))
    obs_history: list[tuple[tuple[CubeObservation, ...], RobotObservation]] = []
    lookahead_s = (
        FOOTPRINT_LOOKAHEAD_S + CAMERA_PIPELINE_LATENCY_S
        if match_node_guards
        else FOOTPRINT_LOOKAHEAD_S
    )

    for tick in range(int(limit_s * CONTROL_RATE_HZ)):
        now_s = tick * DT_S
        cubes = tuple(
            CubeObservation(
                cube_id,
                color if cube_id == TARGET_ID else CubeColor.RED,
                xy[0],
                xy[1],
                CONFIDENCE,
            )
            for cube_id, xy in positions.items()
        )
        noise_sign = 1.0 if tick % 2 == 0 else -1.0
        obs_x_m = pose.x_m + noise_sign * pose_noise_m
        obs_y_m = pose.y_m - noise_sign * pose_noise_m
        robot = RobotObservation(robot_name, obs_x_m, obs_y_m, pose.theta_rad, CONFIDENCE)
        obs_history.append((cubes, robot))
        delayed_idx = max(0, len(obs_history) - 1 - delay_ticks)
        seen_cubes, seen_robot = obs_history[delayed_idx]
        seen_stamp_s = now_s - delay_ticks * DT_S
        world.update_world(WorldSnapshot(max(0.0, seen_stamp_s), seen_cubes, (seen_robot,)))
        out = fsm.step(
            world,
            CycleInputs(
                now_s=now_s,
                dt_s=DT_S,
                line_detected=False,
                zone_granted=True,
                zone_ready=True,
                delivery_slot_xy=select_free_delivery_slot(seen_cubes),
            ),
        )
        if tick == 0:
            run.first_target_id = out.plan.target_cube_id
            run.first_approach_pose = out.plan.target_pose
        if not run.states or run.states[-1] != out.state:
            run.states.append(out.state)
            if out.state == PlannerState.RECOVER:
                run.recover_reasons.append(f"{now_s:.1f} s at {pose}")
        if fsm.delivered_count:
            run.is_delivered = True
            return run

        cmd = out.cmd
        if not out.allow_line_escape and out.state != PlannerState.LEAVE:
            cmd = guard.filter(
                cmd,
                now_s=now_s,
                own_pose=Pose2D(seen_robot.x_m, seen_robot.y_m, seen_robot.theta_rad),
                red_cubes_xy=tuple(xy for key, xy in positions.items() if key == RED_ID),
                ignore_zone=out.state == PlannerState.DELIVER,
            ).cmd
        if not out.allow_line_escape:
            filter_pose = Pose2D(seen_robot.x_m, seen_robot.y_m, seen_robot.theta_rad)
            allow_notch = (
                out.state in (PlannerState.DELIVER, PlannerState.LEAVE)
                if match_node_guards
                else True
            )
            cmd = guard_zone_rotation(cmd, filter_pose, config=arena)
            cmd = limit_reverse_near_border(
                cmd,
                filter_pose,
                allow_zone_notch=allow_notch,
                config=arena,
            )
            cmd = guard_arena_footprint(
                cmd,
                filter_pose,
                allow_zone_notch=allow_notch,
                lookahead_s=lookahead_s,
                config=arena,
            )

        for _ in range(PHYSICS_SUBSTEPS):
            pose = _integrate(pose, cmd, DT_S / PHYSICS_SUBSTEPS)
            for cube_id, xy in positions.items():
                moved_xy = _push_out(pose, xy, walls)
                if cube_id == RED_ID:
                    run.red_travel_m += math.dist(moved_xy, xy)
                positions[cube_id] = moved_xy
        run.min_border_gap_m = min(run.min_border_gap_m, min_border_gap_m(pose, config=arena))
    return run


def _integrate(pose: Pose2D, cmd: VelocityCmd, dt_s: float) -> Pose2D:
    cos_t = math.cos(pose.theta_rad)
    sin_t = math.sin(pose.theta_rad)
    return Pose2D(
        pose.x_m + (cmd.vx_mps * cos_t - cmd.vy_mps * sin_t) * dt_s,
        pose.y_m + (cmd.vx_mps * sin_t + cmd.vy_mps * cos_t) * dt_s,
        wrap_angle(pose.theta_rad + cmd.wz_radps * dt_s),
    )


def _robot_walls(geometry: RobotGeometry) -> tuple[Rect, ...]:
    """Returns body, blade, and wing rectangles as (rear x, front x, right y, left y)."""
    body_half_m = geometry.body_width_m / 2.0
    scoop_half_m = geometry.scoop_width_m / 2.0
    blade_m = geometry.blade_x_m
    tip_m = geometry.scoop_tip_x_m
    return (
        (-geometry.rear_reach_m, geometry.body_front_x_m, -body_half_m, body_half_m),
        (blade_m - WALL_THICKNESS_M, blade_m, -scoop_half_m, scoop_half_m),
        (blade_m, tip_m, scoop_half_m - WALL_THICKNESS_M, scoop_half_m),
        (blade_m, tip_m, -scoop_half_m, -scoop_half_m + WALL_THICKNESS_M),
    )


def _push_out(pose: Pose2D, cube_xy: Point2D, walls: tuple[Rect, ...]) -> Point2D:
    """Moves a cube to the closest point where it no longer overlaps the robot."""
    cos_t = math.cos(pose.theta_rad)
    sin_t = math.sin(pose.theta_rad)
    dx_m = cube_xy[0] - pose.x_m
    dy_m = cube_xy[1] - pose.y_m
    ahead_m = cos_t * dx_m + sin_t * dy_m
    left_m = -sin_t * dx_m + cos_t * dy_m
    is_touched = False
    for _ in range(CONTACT_PASSES):
        for rear_m, front_m, right_m, wall_left_m in walls:
            near_x_m = min(max(ahead_m, rear_m), front_m)
            near_y_m = min(max(left_m, right_m), wall_left_m)
            gap_m = math.hypot(ahead_m - near_x_m, left_m - near_y_m)
            if gap_m >= CUBE_RADIUS_M or gap_m == 0.0:
                continue
            is_touched = True
            scale = CUBE_RADIUS_M / gap_m
            ahead_m = near_x_m + (ahead_m - near_x_m) * scale
            left_m = near_y_m + (left_m - near_y_m) * scale
    if not is_touched:
        return cube_xy
    return (
        pose.x_m + cos_t * ahead_m - sin_t * left_m,
        pose.y_m + sin_t * ahead_m + cos_t * left_m,
    )
