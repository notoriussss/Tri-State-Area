"""Clean, bounded autonomous state machine for Phineas and Ferb (fleet_v3).

Nominal flow:
    IDLE -> GO_TO_APPROACH -> PUSH -> REQUEST_ZONE -> DELIVER -> LEAVE -> IDLE
Interrupts (in priority order):
    STOPPED (no camera) > LINE_ESCAPE (3-step border reflex) > WAIT (traffic) > RECOVER
"""

import math
from dataclasses import dataclass, field

from fleet_v3_core.arena_map import (
    compute_approach_pose,
    is_cube_in_delivery_zone,
    is_point_in_safe_arena,
)
from fleet_v3_core.constants import (
    ARENA_CENTER_X_M,
    ARENA_CENTER_Y_M,
    DEFAULT_DELIVER_ALIGN_TOL_RAD,
    DEFAULT_DELIVER_MAX_ROBOT_X_M,
    DEFAULT_DELIVER_SLOT_X_M,
    DEFAULT_DELIVER_SLOT_Y_M,
    DEFAULT_EXCLUSION_TTL_S,
    DEFAULT_LEAVE_CLEAR_X_M,
    DEFAULT_LEAVE_SPEED_MPS,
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
    CubeColor,
    PlannerState,
    VirtualSensorEvent,
)
from fleet_v3_core.math_utils import wrap_angle
from fleet_v3_core.mission import (
    MissionConfig,
    default_mission_config,
    find_tracked_cube,
    is_cube_in_scoop,
    select_mission_target,
)
from fleet_v3_core.motion import (
    MotionConfig,
    StarMotionController,
    compute_cube_guided_push,
    pure_straight,
    pure_turn,
)
from fleet_v3_core.path_planner import plan_arena_path
from fleet_v3_core.types import (
    ZERO_VELOCITY_CMD,
    PlanSnapshot,
    Point2D,
    Pose2D,
    VelocityCmd,
)
from fleet_v3_core.world_model import WorldModel

WAYPOINT_REACH_M: float = 0.05


@dataclass(frozen=True)
class StateMachineConfig:
    """Configuration for the clean fleet_v3 autonomous collector FSM."""

    mission: MissionConfig
    motion: MotionConfig = field(default_factory=MotionConfig)
    scoop_occlusion_grace_s: float = DEFAULT_SCOOP_OCCLUSION_GRACE_S
    pre_zone_arrival_m: float = DEFAULT_PRE_ZONE_ARRIVAL_M
    deliver_align_tol_rad: float = DEFAULT_DELIVER_ALIGN_TOL_RAD
    deliver_max_robot_x_m: float = DEFAULT_DELIVER_MAX_ROBOT_X_M
    leave_speed_mps: float = DEFAULT_LEAVE_SPEED_MPS
    leave_clear_x_m: float = DEFAULT_LEAVE_CLEAR_X_M
    recover_backup_m: float = DEFAULT_RECOVER_BACKUP_M
    recover_speed_mps: float = DEFAULT_RECOVER_SPEED_MPS
    max_recover_retries: int = DEFAULT_MAX_RECOVER_RETRIES
    exclusion_ttl_s: float = DEFAULT_EXCLUSION_TTL_S
    line_stop_s: float = DEFAULT_LINE_STOP_S
    line_backup_s: float = DEFAULT_LINE_BACKUP_S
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
        self._recover_start_xy: Point2D | None = None
        self._recover_retries: dict[int, int] = {}
        self._excluded_until_s: dict[int, float] = {}
        self._line_started_s: float | None = None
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
        self._recover_start_xy = None
        self._line_started_s = None
        self._motion.reset()

    def step(self, world: WorldModel, inputs: CycleInputs) -> CycleOutput:
        """Executes one deterministic control cycle and returns CycleOutput."""
        self._prune_exclusions(inputs.now_s)
        own_pose = world.own_pose(inputs.now_s)
        if own_pose is None:
            self.state = PlannerState.STOPPED
            self._motion.reset()
            return self._emit(ZERO_VELOCITY_CMD, inputs.now_s)

        if self._line_started_s is not None or inputs.line_detected:
            return self._step_line_escape(own_pose, inputs)

        if inputs.traffic_evasion_cmd is not None:
            self._motion.reset()
            return self._emit(
                inputs.traffic_evasion_cmd,
                inputs.now_s,
                want_zone=self._holds_intent(),
            )

        is_in_zone_commit = self.state in (PlannerState.DELIVER, PlannerState.LEAVE)
        if inputs.traffic_must_wait and not is_in_zone_commit:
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
        approach = compute_approach_pose(
            (cube.x_m, cube.y_m),
            self._cfg.mission.pre_zone_xy,
            config=self._cfg.mission.planner.arena,
        )
        if approach is None:
            self._exclude_target(inputs.now_s)
            return self._emit(ZERO_VELOCITY_CMD, inputs.now_s)

        path = plan_arena_path(
            (own.x_m, own.y_m),
            (approach.x_m, approach.y_m),
            cubes=cubes,
            peer_pose=world.peer_pose(inputs.now_s),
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
        if is_arrived:
            self.state = PlannerState.PUSH
            self._push_line_start = (cube.x_m, cube.y_m)
            self._cube_occluded_since_s = None
            self._motion.reset()
            return self._step_push(world, own, inputs)

        cmd = self._follow_path(
            own,
            self._path,
            final_heading=approach.theta_rad,
            allow_strafe=True,
        )
        return self._emit(cmd, inputs.now_s)

    def _step_push(self, world: WorldModel, own: Pose2D, inputs: CycleInputs) -> CycleOutput:
        cube = find_tracked_cube(
            world.all_cubes(inputs.now_s),
            target_id=self.target_cube_id,
            target_color=self._cfg.mission.target_color,
            last_xy=self._last_cube_xy,
        )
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

        if math.hypot(goal_xy[0] - cube.x_m, goal_xy[1] - cube.y_m) <= self._cfg.pre_zone_arrival_m:
            self.state = PlannerState.REQUEST_ZONE
            return self._emit(ZERO_VELOCITY_CMD, inputs.now_s, want_zone=True)

        push_res = compute_cube_guided_push(
            own,
            (cube.x_m, cube.y_m),
            goal_xy,
            line_start_xy=self._push_line_start,
            config=self._cfg.motion,
        )
        if push_res.should_abort:
            return self._start_recover(own, inputs.now_s)

        return self._emit(push_res.cmd, inputs.now_s)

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
        if cube is not None and not is_cube_in_scoop(own, (cube.x_m, cube.y_m)):
            return self._start_recover(own, inputs.now_s)

        if inputs.zone_granted and inputs.zone_ready:
            self._delivery_slot = inputs.delivery_slot_xy or self._cfg.default_delivery_slot
            self._push_line_start = (own.x_m, own.y_m)
            self._deliver_cube_confirmed = True
            self._cube_occluded_since_s = None
            self.state = PlannerState.DELIVER
            return self._step_deliver(world, own, inputs)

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
        if cube is not None:
            self.target_cube_id = cube.cube_id
            self._last_cube_xy = (cube.x_m, cube.y_m)
            if is_cube_in_delivery_zone((cube.x_m, cube.y_m)):
                self._deliver_cube_confirmed = True
                self.state = PlannerState.LEAVE
                return self._step_leave(world, own, inputs)
            if not is_cube_in_scoop(own, (cube.x_m, cube.y_m)):
                # Never keep a sticky scoop flag after a visible slip (handoff 3 §2.3).
                self._deliver_cube_confirmed = False
                return self._start_recover(own, inputs.now_s)

        if own.x_m >= self._cfg.deliver_max_robot_x_m:
            self.state = PlannerState.LEAVE
            return self._step_leave(world, own, inputs)

        desired_rad = math.atan2(slot[1] - own.y_m, slot[0] - own.x_m)
        err_rad = wrap_angle(desired_rad - own.theta_rad)
        if abs(err_rad) > self._cfg.deliver_align_tol_rad:
            return self._emit(
                pure_turn(err_rad, self._cfg.motion.turn_speed_radps),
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

    def _step_line_escape(self, own: Pose2D, inputs: CycleInputs) -> CycleOutput:
        if self._line_started_s is None:
            self._line_started_s = inputs.now_s
            reference_cmd = self._last_drive_cmd
            if inputs.last_applied_cmd is not None:
                # Filters may have reversed the planner command; trust what the HAL applied.
                reference_cmd = inputs.last_applied_cmd
            self._line_escape_cmd = self._opposite_escape_cmd(reference_cmd)
            to_center = math.atan2(ARENA_CENTER_Y_M - own.y_m, ARENA_CENTER_X_M - own.x_m)
            self._line_turn_dir = 1.0 if wrap_angle(to_center - own.theta_rad) >= 0.0 else -1.0
            self._motion.reset()

        elapsed_s = inputs.now_s - self._line_started_s
        stop_end = self._cfg.line_stop_s
        backup_end = stop_end + self._cfg.line_backup_s
        turn_end = backup_end + self._cfg.line_turn_s

        if elapsed_s < stop_end:
            return self._emit(ZERO_VELOCITY_CMD, inputs.now_s, override_state=PlannerState.RECOVER)
        if elapsed_s < backup_end:
            return self._emit(
                self._line_escape_cmd,
                inputs.now_s,
                override_state=PlannerState.RECOVER,
                allow_line_escape=True,
            )
        if elapsed_s < turn_end:
            return self._emit(
                pure_turn(self._line_turn_dir, DEFAULT_STAR_TURN_RADPS),
                inputs.now_s,
                override_state=PlannerState.RECOVER,
                allow_line_escape=True,
            )

        self._line_started_s = None
        if self.state != PlannerState.LEAVE:
            self.reset()
        return self._emit(ZERO_VELOCITY_CMD, inputs.now_s)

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
            if is_cube_in_delivery_zone((cube.x_m, cube.y_m)):
                return True
            if is_cube_in_scoop(own, (cube.x_m, cube.y_m), max_ahead_m=0.30):
                return False
        return self._deliver_cube_confirmed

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
