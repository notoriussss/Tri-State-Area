"""Pure JSON payload builder for the :8081 live arena map and telemetry UI."""

import math
from dataclasses import dataclass, field, replace

from fleet_v4_core.arena_map import (
    ArenaMapConfig,
    classify_cube_for_map,
    resolve_push_goal_xy,
)
from fleet_v4_core.constants import (
    ARENA_HEIGHT_M,
    ARENA_WIDTH_M,
    PEER_PLAN_TIMEOUT_S,
    SAFE_TRANSIT_MARGIN_M,
    ZONE_ENTRY_MAX_Y_M,
    ZONE_ENTRY_MIN_Y_M,
    ZONE_FUNNEL_MAX_Y_M,
    ZONE_FUNNEL_MIN_Y_M,
    ZONE_GREEN_LINE_X_M,
    ZONE_MAX_X_M,
    ZONE_MAX_Y_M,
    ZONE_MIN_Y_M,
    CubeColor,
    DeliverPhase,
    PlannerState,
    PoseRecoveryPhase,
)
from fleet_v4_core.coordination import CoordinationDecision
from fleet_v4_core.mission import (
    default_mission_config,
    select_mission_target,
)
from fleet_v4_core.obstacle_guard import GuardDecision
from fleet_v4_core.path_planner import (
    PathPlannerConfig,
    plan_cube_push_waypoints,
)
from fleet_v4_core.robot_geometry import (
    RobotGeometry,
    measured_geometry_for,
)
from fleet_v4_core.types import (
    CubeObservation,
    PlanSnapshot,
    Point2D,
    Pose2D,
    RobotStatusSnapshot,
)
from fleet_v4_core.zone_client import select_free_delivery_slot


@dataclass(frozen=True)
class WebPayloadInputs:
    """Snapshot of node state rendered into the :8081 /api/status JSON payload."""

    now_s: float
    robot_name: str
    peer_name: str
    target_color: CubeColor
    pre_zone_xy: Point2D
    auto_enabled: bool
    fsm_state: str
    hal_status: RobotStatusSnapshot
    line_text: str
    zone_status_text: str
    own_pose: Pose2D | None
    peer_pose: Pose2D | None
    world_age_s: float | None
    pose_lost: bool
    pose_lost_s: float
    cubes: tuple[CubeObservation, ...]
    active_plan: PlanSnapshot | None
    peer_plan: PlanSnapshot | None
    last_guard: GuardDecision | None
    last_coord: CoordinationDecision | None = None
    arena_cfg: ArenaMapConfig = field(default_factory=ArenaMapConfig)
    delivered_count: int = 0
    front_camera_active: bool = False
    front_camera_text: str = "unavailable"
    pose_recovery_phase: str = PoseRecoveryPhase.NONE.value
    pose_recovery_attempts: int = 0
    pose_recovery_anchor_xy: Point2D | None = None
    deliver_phase: str = DeliverPhase.ALIGN_AND_APPROACH.value
    last_target_release_reason: str = ""
    excluded_cubes_s: dict[int, float] = field(default_factory=dict)


def build_web_status_payload(inputs: WebPayloadInputs) -> dict[str, object]:
    """Builds the complete /api/status dictionary for the :8081 dashboard."""
    fresh_peer = _fresh_peer_plan(inputs.peer_plan, inputs.now_s)
    peer_target_id = fresh_peer.target_cube_id if fresh_peer is not None else 0
    arena_cfg = inputs.arena_cfg
    planner_cfg = PathPlannerConfig(
        preferred_red_radius_m=arena_cfg.red_clearance_m,
        arena=arena_cfg,
    )

    target_id, target_pose, path_pts, push_pts = _resolve_display_plan(
        inputs,
        fresh_peer,
        planner_cfg,
    )
    cubes_payload = _build_cubes_payload(
        inputs,
        peer_target_id=peer_target_id,
        arena_cfg=arena_cfg,
    )
    slot_xy = select_free_delivery_slot(inputs.cubes)
    peer_path_pts = fresh_peer.path if fresh_peer is not None else ()
    return {
        "robot_name": inputs.robot_name,
        "peer_name": inputs.peer_name,
        "target_color": inputs.target_color.value,
        "auto_enabled": inputs.auto_enabled,
        "hal_mode": inputs.hal_status.mode.value,
        "fsm_state": inputs.fsm_state,
        "deliver_phase": inputs.deliver_phase,
        "line_detected": inputs.hal_status.line_detected,
        "line_text": inputs.line_text,
        "obstacle_guard_text": _format_guard(inputs.last_guard),
        "traffic_status_text": _format_coord(inputs.last_coord),
        "zone_status_text": inputs.zone_status_text,
        "pose_lost": inputs.pose_lost,
        "pose_lost_s": round(inputs.pose_lost_s, 1),
        "pose_recovery_active": inputs.pose_recovery_phase != PoseRecoveryPhase.NONE.value,
        "pose_recovery_phase": inputs.pose_recovery_phase,
        "pose_recovery_attempts": inputs.pose_recovery_attempts,
        "safe_anchor_xy": (
            _point_list(inputs.pose_recovery_anchor_xy)
            if inputs.pose_recovery_anchor_xy is not None
            else None
        ),
        "pose_text": _format_pose(inputs.own_pose),
        "angle_text": _format_angle(inputs.own_pose),
        "camera_age_text": _format_age(inputs.world_age_s),
        "target_cube_id": target_id,
        "last_target_release_reason": inputs.last_target_release_reason,
        "delivered_count": inputs.delivered_count,
        "front_camera_active": inputs.front_camera_active,
        "front_camera_text": inputs.front_camera_text,
        "peer_state": fresh_peer.state.value if fresh_peer is not None else "OFFLINE",
        "peer_target_id": peer_target_id,
        "own_pose": _pose_dict(inputs.own_pose),
        "peer_pose": _pose_dict(inputs.peer_pose),
        "own_geometry": _geometry_dict(measured_geometry_for(inputs.robot_name)),
        "peer_geometry": _geometry_dict(measured_geometry_for(inputs.peer_name)),
        "target_pose": _pose_dict(target_pose),
        "pre_zone_xy": _point_list(inputs.pre_zone_xy),
        "delivery_slot_xy": _point_list(slot_xy) if slot_xy is not None else None,
        "path": _points_list(path_pts),
        "push_path": _points_list(push_pts),
        "peer_path": _points_list(peer_path_pts),
        "cubes": cubes_payload,
        "arena": {
            "width_m": ARENA_WIDTH_M,
            "height_m": ARENA_HEIGHT_M,
            "zone_green_line_x_m": ZONE_GREEN_LINE_X_M,
            "zone_max_x_m": ZONE_MAX_X_M,
            "zone_min_y_m": ZONE_MIN_Y_M,
            "zone_max_y_m": ZONE_MAX_Y_M,
            "zone_entry_min_y_m": ZONE_ENTRY_MIN_Y_M,
            "zone_entry_max_y_m": ZONE_ENTRY_MAX_Y_M,
            "zone_funnel_min_y_m": ZONE_FUNNEL_MIN_Y_M,
            "zone_funnel_max_y_m": ZONE_FUNNEL_MAX_Y_M,
            "safe_margin_m": SAFE_TRANSIT_MARGIN_M,
            "red_radius_m": arena_cfg.red_clearance_m,
        },
    }


def _build_cubes_payload(
    inputs: WebPayloadInputs,
    *,
    peer_target_id: int,
    arena_cfg: ArenaMapConfig,
) -> list[dict[str, object]]:
    red_xy = tuple((c.x_m, c.y_m) for c in inputs.cubes if c.color == CubeColor.RED)
    return [
        {
            "id": cube.cube_id,
            "color": cube.color.value,
            "x": round(cube.x_m, 3),
            "y": round(cube.y_m, 3),
            "tag": classify_cube_for_map(
                cube,
                target_color=inputs.target_color,
                pre_zone_xy=inputs.pre_zone_xy,
                red_cubes_xy=red_xy,
                peer_target_id=peer_target_id,
                peer_pose=inputs.peer_pose,
                config=arena_cfg,
            ).value,
            "excluded_s": round(inputs.excluded_cubes_s.get(cube.cube_id, 0.0), 1),
        }
        for cube in inputs.cubes
    ]


def _format_age(world_age_s: float | None) -> str:
    return f"{world_age_s:.2f} s" if world_age_s is not None else "none"


def _point_list(pt: Point2D) -> list[float]:
    return [round(pt[0], 3), round(pt[1], 3)]


def _points_list(pts: tuple[Point2D, ...]) -> list[list[float]]:
    return [[round(px, 3), round(py, 3)] for px, py in pts]


def _resolve_display_plan(
    inputs: WebPayloadInputs,
    fresh_peer: PlanSnapshot | None,
    planner_cfg: PathPlannerConfig,
) -> tuple[int, Pose2D | None, tuple[Point2D, ...], tuple[Point2D, ...]]:
    if inputs.active_plan is not None and inputs.active_plan.path:
        return (
            inputs.active_plan.target_cube_id,
            inputs.active_plan.target_pose,
            inputs.active_plan.path,
            (),
        )
    if inputs.own_pose is None or not inputs.cubes:
        return 0, None, (), ()

    # The mission picks the preview too, so the map shows the pose the robot would really take.
    target = select_mission_target(
        inputs.own_pose,
        inputs.cubes,
        config=replace(
            default_mission_config(inputs.robot_name),
            target_color=inputs.target_color,
            pre_zone_xy=inputs.pre_zone_xy,
            planner=planner_cfg,
        ),
        peer_pose=inputs.peer_pose,
        peer_plan=fresh_peer,
    )
    if target is None:
        return 0, None, (), ()

    cube = target.cube
    approach = target.approach_pose
    push_goal_xy = resolve_push_goal_xy(
        (cube.x_m, cube.y_m),
        pre_zone_xy=inputs.pre_zone_xy,
    )
    cube_push_path = plan_cube_push_waypoints(
        (cube.x_m, cube.y_m),
        push_goal_xy,
        cubes=inputs.cubes,
        peer_pose=inputs.peer_pose,
        excluded_cube_id=cube.cube_id,
        config=planner_cfg,
    )
    if cube_push_path.is_valid and len(cube_push_path.waypoints) > 1:
        push_pts = ((approach.x_m, approach.y_m), *cube_push_path.waypoints)
    else:
        push_pts = (
            (approach.x_m, approach.y_m),
            (cube.x_m, cube.y_m),
            push_goal_xy,
        )
    return cube.cube_id, approach, target.approach_path.waypoints, push_pts


def _fresh_peer_plan(peer_plan: PlanSnapshot | None, now_s: float) -> PlanSnapshot | None:
    if peer_plan is None:
        return None
    if (now_s - peer_plan.received_at_s) > PEER_PLAN_TIMEOUT_S:
        return None
    if peer_plan.state == PlannerState.STOPPED:
        return None
    return peer_plan


def _pose_dict(pose: Pose2D | None) -> dict[str, float] | None:
    if pose is None:
        return None
    return {
        "x": round(pose.x_m, 3),
        "y": round(pose.y_m, 3),
        "theta_rad": round(pose.theta_rad, 3),
        "theta_deg": round(math.degrees(pose.theta_rad), 1),
    }


def _geometry_dict(geometry: RobotGeometry) -> dict[str, float]:
    return {
        "rear_x_m": round(-geometry.rear_reach_m, 4),
        "front_x_m": round(geometry.body_front_x_m, 4),
        "blade_x_m": round(geometry.blade_x_m, 4),
        "tip_x_m": round(geometry.scoop_tip_x_m, 4),
        "body_half_width_m": round(geometry.body_width_m / 2.0, 4),
        "scoop_half_width_m": round(geometry.scoop_width_m / 2.0, 4),
    }


def _format_pose(pose: Pose2D | None) -> str:
    return f"({pose.x_m:.2f}, {pose.y_m:.2f})" if pose is not None else "no camera"


def _format_angle(pose: Pose2D | None) -> str:
    return f"{math.degrees(pose.theta_rad):.1f} deg" if pose is not None else "no camera"


def _format_guard(guard: GuardDecision | None) -> str:
    if guard is None or guard.nearest_dist_m < 0.0:
        return "CLEAR"
    suffix = " RETREAT" if guard.is_retreating else ""
    return f"{guard.level.value} ({guard.nearest_kind} {guard.nearest_dist_m:.2f}m){suffix}"


def _format_coord(coord: CoordinationDecision | None) -> str:
    if coord is None or coord.situation.value == "clear":
        return "CLEAR"
    return f"{coord.action.value.upper()} ({coord.situation.value})"
