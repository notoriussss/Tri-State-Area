"""Clean, bounded autonomous state machine for Phineas and Ferb (fleet_v4).

Nominal flow:
    IDLE -> GO_TO_APPROACH -> PUSH -> REQUEST_ZONE -> DELIVER -> LEAVE -> IDLE
Interrupts (in priority order):
    STOPPED (no camera) > LINE_ESCAPE (3-step border reflex) > WAIT (traffic) > RECOVER
"""

import logging
import math
from dataclasses import dataclass, field

from fleet_v4_core.arena_map import (
    compute_approach_pose,
    is_cube_in_delivery_zone,
    is_point_in_safe_arena,
)
from fleet_v4_core.constants import (
    APPROACH_PROGRESS_MIN_M,
    APPROACH_PROGRESS_MIN_RAD,
    ARENA_CENTER_X_M,
    ARENA_CENTER_Y_M,
    DEFAULT_APPROACH_STALL_TIMEOUT_S,
    DEFAULT_DELIVER_ALIGN_TOL_RAD,
    DEFAULT_DELIVER_MAX_ROBOT_X_M,
    DEFAULT_DELIVER_OCCLUSION_TIMEOUT_S,
    DEFAULT_DELIVER_SLOT_X_M,
    DEFAULT_DELIVER_SLOT_Y_M,
    DEFAULT_DELIVER_TURN_RADPS,
    DEFAULT_EXCLUSION_TTL_S,
    DEFAULT_LEAVE_CLEAR_X_M,
    DEFAULT_LEAVE_SETTLE_S,
    DEFAULT_LEAVE_SPEED_MPS,
    DEFAULT_LINE_BACKUP_MAX_S,
    DEFAULT_LINE_BACKUP_S,
    DEFAULT_LINE_ESCAPE_SPEED_MPS,
    DEFAULT_LINE_STOP_S,
    DEFAULT_LINE_TURN_S,
    DEFAULT_MAX_RECOVER_RETRIES,
    DEFAULT_PRE_ZONE_ARRIVAL_M,
    DEFAULT_RECOVER_BACKUP_M,
    DEFAULT_RECOVER_SPEED_MPS,
    DEFAULT_SCOOP_OCCLUSION_GRACE_S,
    DEFAULT_STAR_TURN_RADPS,
    DELIVER_ZONE_COMMIT_DEPTH_M,
    PRE_ZONE_X_M,
    ZONE_GREEN_LINE_X_M,
    CubeColor,
    PlannerState,
    VirtualSensorEvent,
)
from fleet_v4_core.front_camera import (
    FrontCubeDetection,
    compute_front_alignment_vy,
)
from fleet_v4_core.math_utils import wrap_angle
from fleet_v4_core.mission import (
    MissionConfig,
    default_mission_config,
    find_tracked_cube,
    is_cube_in_scoop,
    resolve_push_goal_xy,
    select_mission_target,
)
from fleet_v4_core.motion import (
    MotionConfig,
    StarMotionController,
    compute_cube_guided_push,
    pure_straight,
    pure_turn,
)
from fleet_v4_core.path_planner import plan_arena_path
from fleet_v4_core.types import (
    ZERO_VELOCITY_CMD,
    CubeObservation,
    PlanSnapshot,
    Point2D,
    Pose2D,
    VelocityCmd,
)
from fleet_v4_core.world_model import WorldModel

LOGGER = logging.getLogger(__name__)
WAYPOINT_REACH_M: float = 0.05


@dataclass(frozen=True)
class StateMachineConfig:
    """Configuration for the clean fleet_v4 autonomous collector FSM."""

    mission: MissionConfig
    motion: MotionConfig = field(default_factory=MotionConfig)
    scoop_occlusion_grace_s: float = DEFAULT_SCOOP_OCCLUSION_GRACE_S
    pre_zone_arrival_m: float = DEFAULT_PRE_ZONE_ARRIVAL_M
    deliver_align_tol_rad: float = DEFAULT_DELIVER_ALIGN_TOL_RAD
    deliver_max_robot_x_m: float = DEFAULT_DELIVER_MAX_ROBOT_X_M
    leave_settle_s: float = DEFAULT_LEAVE_SETTLE_S
    leave_speed_mps: float = DEFAULT_LEAVE_SPEED_MPS
    leave_clear_x_m: float = DEFAULT_LEAVE_CLEAR_X_M
    recover_backup_m: float = DEFAULT_RECOVER_BACKUP_M
    recover_speed_mps: float = DEFAULT_RECOVER_SPEED_MPS
    max_recover_retries: int = DEFAULT_MAX_RECOVER_RETRIES
    exclusion_ttl_s: float = DEFAULT_EXCLUSION_TTL_S
    line_stop_s: float = DEFAULT_LINE_STOP_S
    line_backup_s: float = DEFAULT_LINE_BACKUP_S
    line_backup_max_s: float = DEFAULT_LINE_BACKUP_MAX_S
    line_turn_s: float = DEFAULT_LINE_TURN_S
    line_escape_speed_mps: float = DEFAULT_LINE_ESCAPE_SPEED_MPS
    default_delivery_slot: Point2D = (DEFAULT_DELIVER_SLOT_X_M, DEFAULT_DELIVER_SLOT_Y_M)


def default_state_machine_config(robot_name: str) -> StateMachineConfig:
    """Builds the default StateMachineConfig for Phineas or Ferb."""
    return StateMachineConfig(mission=default_mission_config(robot_name))


@dataclass(frozen=True)
class CycleInputs:
    """External inputs consumed by one 20 Hz state machine tick."""

    now_s: float
    dt_s: float
    line_detected: bool
    peer_plan: PlanSnapshot | None = None
    zone_granted: bool = False
    zone_ready: bool = True
    delivery_slot_xy: Point2D | None = None
    traffic_must_wait: bool = False
    traffic_evasion_cmd: VelocityCmd | None = None
    last_applied_cmd: VelocityCmd | None = None
    """Last moving command the HAL actually applied, after guard and traffic filters."""
    front_cube: FrontCubeDetection | None = None


@dataclass(frozen=True)
class CycleOutput:
    """Command, plan snapshot, and Perry zone intents produced by one FSM tick."""

    state: PlannerState
    cmd: VelocityCmd
    plan: PlanSnapshot
    want_zone: bool = False
    release_zone: bool = False
    delivered_color: CubeColor | None = None
    allow_line_escape: bool = False


class CollectorStateMachine:
    """Deterministic single-robot pick, push, deliver, and recovery FSM."""

    def __init__(self, config: StateMachineConfig) -> None:
        """Initializes in IDLE with no active target or escape timers."""
        self._cfg = config
        self._motion = StarMotionController(config.motion)
        self.state: PlannerState = PlannerState.IDLE
        self.target_cube_id: int = 0
        self.delivered_count: int = 0
        self._last_cube_xy: Point2D | None = None
        self._push_line_start: Point2D | None = None
        self._approach_pose: Pose2D | None = None
        self._path: tuple[Point2D, ...] = ()
        self._delivery_slot: Point2D = config.default_delivery_slot
        self._cube_occluded_since_s: float | None = None
        self._deliver_cube_confirmed: bool = False
        self._deliver_saw_cube_in_scoop: bool = False
        self._approach_started_s: float | None = None
        self._approach_best_dist_m: float | None = None
        self._approach_ref_theta_rad: float | None = None
        self._approach_no_progress_s: float = 0.0
        self._last_approach_tick_s: float | None = None
        self._recover_start_xy: Point2D | None = None
        self._recover_retries: dict[int, int] = {}
        self._excluded_until_s: dict[int, float] = {}
        self._leave_started_s: float | None = None
        self._line_started_s: float | None = None
        self._line_backup_started_s: float | None = None
        self._line_white_since_s: float | None = None
        self._line_turn_started_s: float | None = None
        self._line_escape_cmd: VelocityCmd = ZERO_VELOCITY_CMD
        self._line_turn_dir: float = 1.0
        self._last_drive_cmd: VelocityCmd = ZERO_VELOCITY_CMD

    def reset(self) -> None:
        """Resets active target and transient state back to IDLE."""
        self.state = PlannerState.IDLE
        self.target_cube_id = 0
        self._last_cube_xy = None
        self._push_line_start = None
        self._approach_pose = None
        self._path = ()
        self._cube_occluded_since_s = None
        self._deliver_cube_confirmed = False
        self._deliver_saw_cube_in_scoop = False
        self._approach_started_s = None
        self._approach_best_dist_m = None
        self._approach_ref_theta_rad = None
        self._approach_no_progress_s = 0.0
        self._last_approach_tick_s = None
        self._recover_start_xy = None
        self._leave_started_s = None
        self._line_started_s = None
        self._line_backup_started_s = None
        self._line_white_since_s = None
        self._line_turn_started_s = None
        self._motion.reset()

    def step(self, world: WorldModel, inputs: CycleInputs) -> CycleOutput:
        """Executes one deterministic control cycle and returns CycleOutput."""
        self._prune_exclusions(inputs.now_s)
        own_pose = world.own_pose(inputs.now_s)
        # Escape the physical border even if the camera lost the robot at the image edge.
        if self._line_started_s is not None or inputs.line_detected:
            self._last_approach_tick_s = None
            return self._step_line_escape(own_pose, inputs)

        if own_pose is None:
            self._last_approach_tick_s = None
            self.state = PlannerState.STOPPED
            self._motion.reset()
            return self._emit(ZERO_VELOCITY_CMD, inputs.now_s)

        if inputs.traffic_evasion_cmd is not None:
            self._last_approach_tick_s = None
            self._motion.reset()
            return self._emit(
                inputs.traffic_evasion_cmd,
                inputs.now_s,
                want_zone=self._holds_intent(),
            )

        is_in_zone_commit = self.state in (PlannerState.DELIVER, PlannerState.LEAVE)
        if inputs.traffic_must_wait and not is_in_zone_commit:
            self._last_approach_tick_s = None
            self._motion.reset()
            return self._emit(
                ZERO_VELOCITY_CMD,
                inputs.now_s,
                override_state=PlannerState.WAIT,
                want_zone=self._holds_intent(),
            )

        if self.state == PlannerState.STOPPED:
            self.state = PlannerState.IDLE
        return self._dispatch_state(world, own_pose, inputs)

    def _dispatch_state(
        self,
        world: WorldModel,
        own_pose: Pose2D,
        inputs: CycleInputs,
    ) -> CycleOutput:
        if self.state == PlannerState.RECOVER:
            return self._step_recover(own_pose, inputs)
        handlers = {
            PlannerState.LEAVE: self._step_leave,
            PlannerState.DELIVER: self._step_deliver,
            PlannerState.REQUEST_ZONE: self._step_request_zone,
            PlannerState.PUSH: self._step_push,
            PlannerState.GO_TO_APPROACH: self._step_go_to_approach,
        }
        handler = handlers.get(self.state, self._step_idle)
        return handler(world, own_pose, inputs)

    def _step_idle(self, world: WorldModel, own: Pose2D, inputs: CycleInputs) -> CycleOutput:
        cubes = world.all_cubes(inputs.now_s)
        target = select_mission_target(
            own,
            cubes,
            config=self._cfg.mission,
            current_target_id=self.target_cube_id,
            excluded_ids=frozenset(self._excluded_until_s),
            peer_pose=world.peer_pose(inputs.now_s),
            peer_plan=inputs.peer_plan,
        )
        if target is None:
            self.target_cube_id = 0
            self._approach_pose = self._cfg.mission.park_pose
            park_path = plan_arena_path(
                (own.x_m, own.y_m),
                (self._cfg.mission.park_pose.x_m, self._cfg.mission.park_pose.y_m),
                cubes=cubes,
                peer_pose=world.peer_pose(inputs.now_s),
                config=self._cfg.mission.planner,
            )
            if not park_path.is_valid:
                red_only = tuple(c for c in cubes if c.color == CubeColor.RED)
                park_path = plan_arena_path(
                    (own.x_m, own.y_m),
                    (self._cfg.mission.park_pose.x_m, self._cfg.mission.park_pose.y_m),
                    cubes=red_only,
                    peer_pose=world.peer_pose(inputs.now_s),
                    config=self._cfg.mission.planner,
                )
            self._path = park_path.waypoints
            cmd = self._follow_path(
                own,
                self._path,
                final_heading=self._cfg.mission.park_pose.theta_rad,
            )
            return self._emit(cmd, inputs.now_s)

        self.target_cube_id = target.cube.cube_id
        self._last_cube_xy = (target.cube.x_m, target.cube.y_m)
        self._approach_pose = target.approach_pose
        self._path = target.approach_path.waypoints
        self._reset_approach_tracking()
        self.state = PlannerState.GO_TO_APPROACH
        self._motion.reset()
        return self._step_go_to_approach(world, own, inputs)

    def _step_go_to_approach(
        self,
        world: WorldModel,
        own: Pose2D,
        inputs: CycleInputs,
    ) -> CycleOutput:
        cubes = world.all_cubes(inputs.now_s)
        cube = find_tracked_cube(
            cubes,
            target_id=self.target_cube_id,
            target_color=self._cfg.mission.target_color,
            last_xy=self._last_cube_xy,
        )
        if cube is None or is_cube_in_delivery_zone((cube.x_m, cube.y_m)):
            self.reset()
            return self._emit(ZERO_VELOCITY_CMD, inputs.now_s)

        self.target_cube_id = cube.cube_id
        self._last_cube_xy = (cube.x_m, cube.y_m)
        if self._approach_started_s is None:
            self._approach_started_s = inputs.now_s
        push_goal_xy = resolve_push_goal_xy(
            (cube.x_m, cube.y_m),
            pre_zone_xy=self._cfg.mission.pre_zone_xy,
            delivery_slot_xy=inputs.delivery_slot_xy,
        )
        red_xy = tuple((c.x_m, c.y_m) for c in cubes if c.color == CubeColor.RED)
        peer_pose = world.peer_pose(inputs.now_s)
        arena_cfg = self._cfg.mission.planner.arena
        approach = compute_approach_pose(
            (cube.x_m, cube.y_m),
            push_goal_xy,
            red_cubes_xy=red_xy,
            peer_pose=peer_pose,
            config=arena_cfg,
        )
        if approach is None:
            return self._handle_blocked_approach(
                cube,
                push_goal_xy=push_goal_xy,
                red_xy=red_xy,
                now_s=inputs.now_s,
            )

        path = plan_arena_path(
            (own.x_m, own.y_m),
            (approach.x_m, approach.y_m),
            cubes=cubes,
            peer_pose=peer_pose,
            peer_path=inputs.peer_plan.path if inputs.peer_plan else (),
            excluded_cube_id=cube.cube_id,
            config=self._cfg.mission.planner,
        )
        if not path.is_valid:
            self._exclude_target(inputs.now_s)
            return self._emit(ZERO_VELOCITY_CMD, inputs.now_s)

        self._approach_pose = approach
        self._path = path.waypoints
        dist_m = math.hypot(approach.x_m - own.x_m, approach.y_m - own.y_m)
        angle_err = abs(wrap_angle(approach.theta_rad - own.theta_rad))
        is_arrived = (
            dist_m <= self._cfg.motion.pos_tolerance_m
            and angle_err <= self._cfg.motion.align_tolerance_rad
        )
        is_stalled = self._check_approach_stalled(
            dist_m,
            own.theta_rad,
            now_s=inputs.now_s,
            dt_s=inputs.dt_s,
        )
        if is_arrived or (is_stalled and is_cube_in_scoop(own, (cube.x_m, cube.y_m))):
            self.state = PlannerState.PUSH
            self._reset_approach_tracking()
            self._push_line_start = (cube.x_m, cube.y_m)
            self._cube_occluded_since_s = None
            self._motion.reset()
            return self._step_push(world, own, inputs)
        if is_stalled:
            LOGGER.warning(
                "Excluding cube #%d after approach stall (dist=%.3fm, no_progress=%.1fs).",
                cube.cube_id,
                dist_m,
                self._approach_no_progress_s,
            )
            self._exclude_target(inputs.now_s)
            return self._emit(ZERO_VELOCITY_CMD, inputs.now_s)

        cmd = self._follow_path(
            own,
            self._path,
            final_heading=approach.theta_rad,
            allow_strafe=True,
        )
        is_close_aligned = dist_m <= 0.12 and angle_err <= self._cfg.motion.align_tolerance_rad
        if is_close_aligned and inputs.front_cube is not None:
            vy_mps = compute_front_alignment_vy(inputs.front_cube)
            if vy_mps != 0.0:
                cmd = VelocityCmd(cmd.vx_mps, vy_mps, cmd.wz_radps)
        return self._emit(cmd, inputs.now_s)

    def _step_push(self, world: WorldModel, own: Pose2D, inputs: CycleInputs) -> CycleOutput:
        cube = find_tracked_cube(
            world.all_cubes(inputs.now_s),
            target_id=self.target_cube_id,
            target_color=self._cfg.mission.target_color,
            last_xy=self._last_cube_xy,
        )
        if cube is not None:
            goal_xy = resolve_push_goal_xy(
                (cube.x_m, cube.y_m),
                pre_zone_xy=self._cfg.mission.pre_zone_xy,
                delivery_slot_xy=inputs.delivery_slot_xy,
            )
        else:
            goal_xy = self._cfg.mission.pre_zone_xy
        self._path = ((own.x_m, own.y_m), goal_xy)
        self._approach_pose = Pose2D(goal_xy[0], goal_xy[1], 0.0)

        if cube is None:
            return self._handle_occluded_push(own, goal_xy, inputs.now_s)

        self._cube_occluded_since_s = None
        self.target_cube_id = cube.cube_id
        self._last_cube_xy = (cube.x_m, cube.y_m)
        if not is_cube_in_scoop(own, (cube.x_m, cube.y_m)):
            return self._start_recover(own, inputs.now_s)

        at_pre_zone_x = cube.x_m >= PRE_ZONE_X_M - self._cfg.pre_zone_arrival_m
        at_goal = (
            math.hypot(goal_xy[0] - cube.x_m, goal_xy[1] - cube.y_m)
            <= self._cfg.pre_zone_arrival_m
        )
        if at_pre_zone_x or at_goal:
            self.state = PlannerState.REQUEST_ZONE
            return self._step_request_zone(world, own, inputs)

        push_res = compute_cube_guided_push(
            own,
            (cube.x_m, cube.y_m),
            goal_xy,
            line_start_xy=self._push_line_start,
            config=self._cfg.motion,
        )
        if push_res.should_abort:
            return self._start_recover(own, inputs.now_s)

        cmd = push_res.cmd
        if inputs.front_cube is not None:
            vy_mps = compute_front_alignment_vy(inputs.front_cube)
            if vy_mps != 0.0:
                cmd = VelocityCmd(cmd.vx_mps, vy_mps, cmd.wz_radps)
        return self._emit(cmd, inputs.now_s)

    def _handle_occluded_push(self, own: Pose2D, goal_xy: Point2D, now_s: float) -> CycleOutput:
        if self._cube_occluded_since_s is None:
            self._cube_occluded_since_s = now_s
        if now_s - self._cube_occluded_since_s > self._cfg.scoop_occlusion_grace_s:
            return self._start_recover(own, now_s)

        occluded_reach_m = self._cfg.pre_zone_arrival_m + self._cfg.recover_backup_m
        if math.hypot(goal_xy[0] - own.x_m, goal_xy[1] - own.y_m) <= occluded_reach_m:
            self.state = PlannerState.REQUEST_ZONE
            return self._emit(ZERO_VELOCITY_CMD, now_s, want_zone=True)

        return self._emit(pure_straight(self._cfg.motion.push_speed_mps), now_s)

    def _step_request_zone(
        self,
        world: WorldModel,
        own: Pose2D,
        inputs: CycleInputs,
    ) -> CycleOutput:
        cube = find_tracked_cube(
            world.all_cubes(inputs.now_s),
            target_id=self.target_cube_id,
            target_color=self._cfg.mission.target_color,
            last_xy=self._last_cube_xy,
        )
        if cube is None:
            if self._cube_occluded_since_s is None:
                self._cube_occluded_since_s = inputs.now_s
            if inputs.now_s - self._cube_occluded_since_s > self._cfg.scoop_occlusion_grace_s:
                return self._start_recover(own, inputs.now_s)
        else:
            self._cube_occluded_since_s = None
            if not is_cube_in_scoop(own, (cube.x_m, cube.y_m)):
                return self._start_recover(own, inputs.now_s)

        target_slot = inputs.delivery_slot_xy or self._cfg.default_delivery_slot
        if inputs.zone_granted and inputs.zone_ready:
            self._delivery_slot = target_slot
            self._push_line_start = (
                (cube.x_m, cube.y_m) if cube is not None else (own.x_m, own.y_m)
            )
            self._deliver_cube_confirmed = False
            self._deliver_saw_cube_in_scoop = cube is not None
            self._cube_occluded_since_s = None
            self.state = PlannerState.DELIVER
            return self._step_deliver(world, own, inputs)

        desired_rad = math.atan2(target_slot[1] - own.y_m, target_slot[0] - own.x_m)
        err_rad = wrap_angle(desired_rad - own.theta_rad)
        if abs(err_rad) > self._cfg.deliver_align_tol_rad:
            return self._emit(
                pure_turn(err_rad, DEFAULT_DELIVER_TURN_RADPS),
                inputs.now_s,
                want_zone=False,
            )

        return self._emit(ZERO_VELOCITY_CMD, inputs.now_s, want_zone=True)

    def _step_deliver(self, world: WorldModel, own: Pose2D, inputs: CycleInputs) -> CycleOutput:
        slot = self._delivery_slot
        self._path = ((own.x_m, own.y_m), slot)
        self._approach_pose = Pose2D(slot[0], slot[1], 0.0)
        cube = find_tracked_cube(
            world.all_cubes(inputs.now_s),
            target_id=self.target_cube_id,
            target_color=self._cfg.mission.target_color,
            last_xy=self._last_cube_xy,
        )
        commit_x_m = max(ZONE_GREEN_LINE_X_M + DELIVER_ZONE_COMMIT_DEPTH_M, slot[0])
        if cube is not None:
            self._cube_occluded_since_s = None
            self.target_cube_id = cube.cube_id
            self._last_cube_xy = (cube.x_m, cube.y_m)
            if (
                is_cube_in_delivery_zone((cube.x_m, cube.y_m))
                and cube.x_m >= commit_x_m
            ):
                self._deliver_cube_confirmed = True
                return self._enter_leave(
                    own,
                    inputs,
                    world=world,
                    cube=cube,
                    reason="cube_committed",
                )
            if not is_cube_in_scoop(own, (cube.x_m, cube.y_m)):
                # Never keep a sticky scoop flag after a visible slip (handoff 3 §2.3).
                self._deliver_cube_confirmed = False
                self._deliver_saw_cube_in_scoop = False
                return self._start_recover(own, inputs.now_s)
            self._deliver_saw_cube_in_scoop = True
        else:
            if self._cube_occluded_since_s is None:
                self._cube_occluded_since_s = inputs.now_s
            if (
                inputs.now_s - self._cube_occluded_since_s > DEFAULT_DELIVER_OCCLUSION_TIMEOUT_S
                and own.x_m < self._cfg.deliver_max_robot_x_m
            ):
                self._deliver_cube_confirmed = False
                out = self._start_recover(own, inputs.now_s)
                return CycleOutput(
                    state=out.state,
                    cmd=out.cmd,
                    plan=out.plan,
                    want_zone=False,
                    release_zone=True,
                )

        if own.x_m >= self._cfg.deliver_max_robot_x_m:
            self._deliver_cube_confirmed = self._deliver_saw_cube_in_scoop
            return self._enter_leave(
                own,
                inputs,
                world=world,
                cube=cube,
                reason="robot_max_x",
            )

        desired_rad = math.atan2(slot[1] - own.y_m, slot[0] - own.x_m)
        err_rad = wrap_angle(desired_rad - own.theta_rad)
        if abs(err_rad) > self._cfg.deliver_align_tol_rad:
            return self._emit(
                pure_turn(err_rad, DEFAULT_DELIVER_TURN_RADPS),
                inputs.now_s,
                want_zone=True,
            )

        if cube is not None:
            res = compute_cube_guided_push(
                own,
                (cube.x_m, cube.y_m),
                slot,
                line_start_xy=self._push_line_start,
                config=self._cfg.motion,
            )
            if not res.should_abort:
                return self._emit(res.cmd, inputs.now_s, want_zone=True)

        return self._emit(
            pure_straight(self._cfg.motion.push_speed_mps),
            inputs.now_s,
            want_zone=True,
        )

    def _enter_leave(
        self,
        own: Pose2D,
        inputs: CycleInputs,
        *,
        world: WorldModel,
        cube: CubeObservation | None,
        reason: str,
    ) -> CycleOutput:
        cube_label = f"{cube.x_m:.3f}m" if cube is not None else "none"
        LOGGER.info(
            "DELIVER -> LEAVE (%s): own_x=%.3fm cube_x=%s",
            reason,
            own.x_m,
            cube_label,
        )
        self.state = PlannerState.LEAVE
        self._leave_started_s = inputs.now_s
        return self._step_leave(world, own, inputs)

    def _step_leave(self, world: WorldModel, own: Pose2D, inputs: CycleInputs) -> CycleOutput:
        is_left_event = world.has_virtual_event(VirtualSensorEvent.LEFT_ZONE.value, inputs.now_s)
        is_clear = own.x_m <= self._cfg.leave_clear_x_m and not world.is_own_in_zone(inputs.now_s)
        if is_clear or is_left_event:
            delivered = self._verify_delivery(world, own, inputs.now_s)
            color = self._cfg.mission.target_color if delivered else None
            if delivered:
                self.delivered_count += 1
            self.reset()
            return self._emit(
                ZERO_VELOCITY_CMD,
                inputs.now_s,
                release_zone=True,
                delivered_color=color,
            )

        if self._leave_started_s is None:
            self._leave_started_s = inputs.now_s
        if inputs.now_s - self._leave_started_s < self._cfg.leave_settle_s:
            return self._emit(ZERO_VELOCITY_CMD, inputs.now_s, want_zone=True)

        return self._emit(pure_straight(-self._cfg.leave_speed_mps), inputs.now_s, want_zone=True)

    def _step_recover(self, own: Pose2D, inputs: CycleInputs) -> CycleOutput:
        if self._recover_start_xy is None:
            self._recover_start_xy = (own.x_m, own.y_m)
        backed_m = math.hypot(
            own.x_m - self._recover_start_xy[0],
            own.y_m - self._recover_start_xy[1],
        )
        is_done = backed_m >= self._cfg.recover_backup_m or not is_point_in_safe_arena(
            (own.x_m, own.y_m),
            config=self._cfg.mission.planner.arena,
        )
        if is_done:
            self._recover_start_xy = None
            retries = self._recover_retries.get(self.target_cube_id, 0) + 1
            self._recover_retries[self.target_cube_id] = retries
            if retries >= self._cfg.max_recover_retries:
                self._exclude_target(inputs.now_s)
            else:
                self.state = PlannerState.GO_TO_APPROACH
            return self._emit(ZERO_VELOCITY_CMD, inputs.now_s)

        return self._emit(pure_straight(-self._cfg.recover_speed_mps), inputs.now_s)

    def _start_line_escape(self, own: Pose2D | None, inputs: CycleInputs) -> None:
        self._line_started_s = inputs.now_s
        self._line_backup_started_s = None
        self._line_white_since_s = None
        self._line_turn_started_s = None
        reference_cmd = self._last_drive_cmd
        if inputs.last_applied_cmd is not None:
            # Filters may have reversed the planner command; trust what the HAL applied.
            reference_cmd = inputs.last_applied_cmd
        self._line_escape_cmd = self._opposite_escape_cmd(reference_cmd)
        if own is not None:
            to_center = math.atan2(
                ARENA_CENTER_Y_M - own.y_m,
                ARENA_CENTER_X_M - own.x_m,
            )
            self._line_turn_dir = 1.0 if wrap_angle(to_center - own.theta_rad) >= 0.0 else -1.0
        self._motion.reset()

    def _finish_line_escape(self, own: Pose2D | None, inputs: CycleInputs) -> CycleOutput:
        self._line_started_s = None
        self._line_backup_started_s = None
        self._line_white_since_s = None
        self._line_turn_started_s = None
        if self.state != PlannerState.LEAVE:
            self.reset()
        if own is None:
            self.state = PlannerState.STOPPED
        return self._emit(ZERO_VELOCITY_CMD, inputs.now_s)

    def _step_line_escape(self, own: Pose2D | None, inputs: CycleInputs) -> CycleOutput:
        if self._line_started_s is None:
            self._start_line_escape(own, inputs)

        stop_elapsed_s = inputs.now_s - self._line_started_s
        if stop_elapsed_s < self._cfg.line_stop_s:
            return self._emit(
                ZERO_VELOCITY_CMD,
                inputs.now_s,
                override_state=PlannerState.RECOVER,
            )

        if self._line_turn_started_s is None:
            if self._line_backup_started_s is None:
                self._line_backup_started_s = inputs.now_s
            if inputs.line_detected:
                self._line_white_since_s = None
            elif self._line_white_since_s is None:
                self._line_white_since_s = inputs.now_s

            has_cleared_white = (
                self._line_white_since_s is not None
                and (inputs.now_s - self._line_white_since_s) >= self._cfg.line_backup_s
            )
            has_hit_backup_cap = (
                inputs.now_s - self._line_backup_started_s
            ) >= self._cfg.line_backup_max_s
            if not (has_cleared_white or has_hit_backup_cap):
                return self._emit(
                    self._line_escape_cmd,
                    inputs.now_s,
                    override_state=PlannerState.RECOVER,
                    allow_line_escape=True,
                )
            self._line_turn_started_s = inputs.now_s

        if inputs.now_s - self._line_turn_started_s < self._cfg.line_turn_s:
            return self._emit(
                pure_turn(self._line_turn_dir, DEFAULT_STAR_TURN_RADPS),
                inputs.now_s,
                override_state=PlannerState.RECOVER,
                allow_line_escape=True,
            )

        return self._finish_line_escape(own, inputs)

    def _opposite_escape_cmd(self, reference_cmd: VelocityCmd) -> VelocityCmd:
        """Returns a single-axis command opposite to the motion that reached the line."""
        spd = self._cfg.line_escape_speed_mps
        if abs(reference_cmd.vy_mps) > abs(reference_cmd.vx_mps):
            return VelocityCmd(0.0, -math.copysign(spd, reference_cmd.vy_mps), 0.0)
        if reference_cmd.vx_mps < 0.0:
            return pure_straight(spd)
        return pure_straight(-spd)

    def _follow_path(
        self,
        own: Pose2D,
        path: tuple[Point2D, ...],
        *,
        final_heading: float | None = None,
        allow_strafe: bool = False,
    ) -> VelocityCmd:
        if not path:
            return ZERO_VELOCITY_CMD
        target_xy = path[-1]
        for idx in range(1, len(path)):
            pt = path[idx]
            if math.hypot(pt[0] - own.x_m, pt[1] - own.y_m) > WAYPOINT_REACH_M:
                target_xy = pt
                break
        is_final = target_xy == path[-1]
        return self._motion.step(
            own,
            target_xy,
            allow_strafe_align=allow_strafe and is_final,
            final_heading_rad=final_heading if is_final else None,
        )

    def _verify_delivery(self, world: WorldModel, own: Pose2D, now_s: float) -> bool:
        cube = find_tracked_cube(
            world.all_cubes(now_s),
            target_id=self.target_cube_id,
            target_color=self._cfg.mission.target_color,
            last_xy=self._last_cube_xy,
        )
        if cube is not None:
            if (
                is_cube_in_delivery_zone((cube.x_m, cube.y_m))
                and cube.x_m >= ZONE_GREEN_LINE_X_M + DELIVER_ZONE_COMMIT_DEPTH_M
            ):
                return True
            if is_cube_in_scoop(own, (cube.x_m, cube.y_m), max_ahead_m=0.30):
                return False
        return self._deliver_cube_confirmed

    def _handle_blocked_approach(
        self,
        cube: CubeObservation,
        *,
        push_goal_xy: Point2D,
        red_xy: tuple[Point2D, ...],
        now_s: float,
    ) -> CycleOutput:
        cube_xy = (cube.x_m, cube.y_m)
        is_static_ok = (
            compute_approach_pose(
                cube_xy,
                push_goal_xy,
                red_cubes_xy=red_xy,
                config=self._cfg.mission.planner.arena,
            )
            is not None
        )
        if is_static_ok:
            LOGGER.info(
                "Releasing cube #%d while peer blocks approach.",
                cube.cube_id,
            )
            self.reset()
        else:
            self._exclude_target(now_s)
        return self._emit(ZERO_VELOCITY_CMD, now_s)

    def _reset_approach_tracking(self) -> None:
        self._approach_started_s = None
        self._approach_best_dist_m = None
        self._approach_ref_theta_rad = None
        self._approach_no_progress_s = 0.0
        self._last_approach_tick_s = None

    def _check_approach_stalled(
        self,
        dist_m: float,
        theta_rad: float,
        *,
        now_s: float,
        dt_s: float,
    ) -> bool:
        step_s = (
            dt_s
            if self._last_approach_tick_s is None
            else max(dt_s, now_s - self._last_approach_tick_s)
        )
        self._last_approach_tick_s = now_s
        has_linear_progress = (
            self._approach_best_dist_m is None
            or dist_m <= self._approach_best_dist_m - APPROACH_PROGRESS_MIN_M
        )
        has_angular_progress = (
            self._approach_ref_theta_rad is None
            or abs(wrap_angle(theta_rad - self._approach_ref_theta_rad))
            >= APPROACH_PROGRESS_MIN_RAD
        )
        if has_linear_progress or has_angular_progress:
            if has_linear_progress:
                self._approach_best_dist_m = dist_m
            if has_angular_progress:
                self._approach_ref_theta_rad = theta_rad
            self._approach_no_progress_s = 0.0
        else:
            self._approach_no_progress_s += step_s

        is_close_stalled = (
            self._approach_started_s is not None
            and now_s - self._approach_started_s >= DEFAULT_APPROACH_STALL_TIMEOUT_S
            and dist_m <= 2.0 * self._cfg.motion.pos_tolerance_m
        )
        return is_close_stalled or self._approach_no_progress_s >= DEFAULT_APPROACH_STALL_TIMEOUT_S

    def _start_recover(self, own: Pose2D, now_s: float) -> CycleOutput:
        self.state = PlannerState.RECOVER
        self._recover_start_xy = (own.x_m, own.y_m)
        self._cube_occluded_since_s = None
        self._motion.reset()
        return self._emit(pure_straight(-self._cfg.recover_speed_mps), now_s)

    def _exclude_target(self, now_s: float) -> None:
        if self.target_cube_id > 0:
            self._excluded_until_s[self.target_cube_id] = now_s + self._cfg.exclusion_ttl_s
            self._recover_retries.pop(self.target_cube_id, None)
        self.reset()

    def _prune_exclusions(self, now_s: float) -> None:
        expired = [cid for cid, until_s in self._excluded_until_s.items() if now_s >= until_s]
        for cid in expired:
            del self._excluded_until_s[cid]

    def _holds_intent(self) -> bool:
        return self.state in (PlannerState.REQUEST_ZONE, PlannerState.DELIVER, PlannerState.LEAVE)

    def _emit(
        self,
        cmd: VelocityCmd,
        now_s: float,
        *,
        override_state: PlannerState | None = None,
        want_zone: bool = False,
        release_zone: bool = False,
        delivered_color: CubeColor | None = None,
        allow_line_escape: bool = False,
    ) -> CycleOutput:
        if cmd != ZERO_VELOCITY_CMD and not allow_line_escape:
            self._last_drive_cmd = cmd
        active_state = override_state or self.state
        plan = PlanSnapshot(
            name=self._cfg.mission.robot_name,
            state=active_state,
            target_cube_id=self.target_cube_id,
            target_pose=self._approach_pose,
            path=self._path,
            received_at_s=now_s,
        )
        return CycleOutput(
            state=active_state,
            cmd=cmd,
            plan=plan,
            want_zone=want_zone,
            release_zone=release_zone,
            delivered_color=delivered_color,
            allow_line_escape=allow_line_escape,
        )
