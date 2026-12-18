"""Clean ROS 2 collector node onboard Phineas and Ferb (fleet_v4)."""

import logging
import time

import rclpy
from fleet_v4_core.arena_map import ArenaMapConfig, default_pre_zone_xy
from fleet_v4_core.border_guard import limit_reverse_near_border
from fleet_v4_core.constants import (
    CAMERA_PIPELINE_LATENCY_S,
    FOOTPRINT_LOOKAHEAD_S,
    HAL_LINE_POLL_PERIOD_S,
    PEER_PLAN_TIMEOUT_S,
    POSE_LOST_REPORT_S,
    RED_STOP_RADIUS_M,
    ZONE_NOTCH_CLEAR_X_M,
    CubeColor,
    PlannerState,
    RobotMode,
    VirtualSensorEvent,
)
from fleet_v4_core.coordination import (
    CoordinationConfig,
    CoordinationDecision,
    PeerCoordinator,
)
from fleet_v4_core.footprint_guard import guard_arena_footprint
from fleet_v4_core.hal_line import adc_counts_to_mv
from fleet_v4_core.hal_watchdog import HalWatchdog
from fleet_v4_core.manual_control import ManualControlConfig, ManualControlState
from fleet_v4_core.mission import MissionConfig
from fleet_v4_core.obstacle_guard import GuardDecision, ObstacleGuard, ObstacleGuardConfig
from fleet_v4_core.path_planner import PathPlannerConfig
from fleet_v4_core.peer_footprint_guard import PeerFootprintGuard, PeerFootprintGuardConfig
from fleet_v4_core.robot_geometry import measured_geometry_for
from fleet_v4_core.state_machine import CollectorStateMachine, CycleInputs, StateMachineConfig
from fleet_v4_core.types import PlanSnapshot, Pose2D, RobotStatusSnapshot
from fleet_v4_core.world_model import WorldModel, WorldModelConfig
from fleet_v4_core.zone_client import select_free_delivery_slot
from fleet_v4_core.zone_rotation_guard import guard_zone_rotation
from multirobot_interfaces.msg import RobotState
from rclpy.node import Node
from std_msgs.msg import String
from tsa_interfaces.msg import RobotPlan, RobotStatus, VirtualSensors, WorldState

from fleet_v4_ros.conversions import (
    from_robot_plan_msg,
    from_virtual_sensors_msg,
    from_world_state_msg,
    to_robot_plan_msg,
    to_robot_status_msg,
)
from fleet_v4_ros.front_camera_hal import FrontCameraHal
from fleet_v4_ros.node_parameters import build_node_hal, declare_collector_parameters
from fleet_v4_ros.ros_names import (
    OCCUPANT_QOS,
    PERRY_STATE_TOPIC,
    PLAN_QOS,
    SENSOR_QOS,
    STATE_QOS,
    STATUS_QOS,
    WORLD_SENSORS_TOPIC,
    WORLD_STATE_TOPIC,
    ZONE_OCCUPANT_TOPIC,
    plan_topic_for,
    status_topic_for,
)
from fleet_v4_ros.web_payload import WebPayloadInputs, build_web_status_payload
from fleet_v4_ros.web_server import CollectorWebServer
from fleet_v4_ros.zone_bridge import ZoneServiceBridge

NODE_NAME = "collector_node"


class CollectorNode(Node):
    """Bridges ROS 2 contract topics with fleet_v4_core FSM, HAL, guard, and web panel."""

    def __init__(self) -> None:
        """Declares parameters, initializes fleet_v4_core and HAL, and starts timers."""
        super().__init__(NODE_NAME)
        declare_collector_parameters(self)

        self._robot_name = str(self.get_parameter("robot_name").value)
        self._peer_name = str(self.get_parameter("peer_name").value)
        self._target_color = CubeColor(str(self.get_parameter("target_color").value))
        default_lane = default_pre_zone_xy(self._robot_name)
        self._pre_zone_xy = (
            float(self.get_parameter("pre_zone_x_m").value or default_lane[0]),
            float(self.get_parameter("pre_zone_y_m").value or default_lane[1]),
        )
        self._red_radius_m = float(self.get_parameter("red_transit_radius_m").value)
        # One arena config feeds the planner and every guard, so they share one robot geometry.
        self._arena_cfg = ArenaMapConfig(
            red_clearance_m=self._red_radius_m,
            border_stop_m=float(self.get_parameter("border_stop_m").value),
            geometry=measured_geometry_for(self._robot_name),
        )
        self._world_model = WorldModel(
            WorldModelConfig(robot_name=self._robot_name, peer_name=self._peer_name)
        )
        self._zone_bridge = ZoneServiceBridge(
            self,
            self._robot_name,
            heartbeat_timeout_s=float(self.get_parameter("zone_heartbeat_timeout_s").value),
            lease_renew_s=float(self.get_parameter("zone_lease_renew_s").value),
            call_timeout_s=float(self.get_parameter("zone_call_timeout_s").value),
        )
        self._fsm = self._build_fsm()
        self._front_camera = FrontCameraHal(
            enabled=bool(self.get_parameter("front_camera_enabled").value),
            device_index=int(self.get_parameter("front_camera_device").value),
            target_color=self._target_color,
            vflip=bool(self.get_parameter("front_camera_vflip").value),
            hflip=bool(self.get_parameter("front_camera_hflip").value),
        )
        self._coordinator = PeerCoordinator(
            CoordinationConfig(
                robot_name=self._robot_name,
                arena=self._arena_cfg,
            )
        )
        self._obstacle_guard = ObstacleGuard(ObstacleGuardConfig(arena=self._arena_cfg))
        self._peer_guard = PeerFootprintGuard(
            PeerFootprintGuardConfig(
                peer_geometry=measured_geometry_for(self._peer_name),
                arena=self._arena_cfg,
            )
        )
        self._hal, self._line_sensor = build_node_hal(self)
        self._watchdog = HalWatchdog(
            self._hal,
            period_s=HAL_LINE_POLL_PERIOD_S,
            poll_line=True,
        )
        self._manual = ManualControlState(
            ManualControlConfig(
                cmd_timeout_s=float(self.get_parameter("watchdog_timeout_s").value)
            ),
            auto_enabled=bool(self.get_parameter("auto_enabled").value),
        )
        self._peer_plan: PlanSnapshot | None = None
        self._active_plan: PlanSnapshot | None = None
        self._last_guard: GuardDecision | None = None
        self._last_coord: CoordinationDecision | None = None
        self._pose_lost_since_s: float | None = None
        self._last_tick_s: float = time.monotonic()
        self._web_server = self._build_web_server()
        self._create_ros_interfaces()
        self._create_timers()
        self._watchdog.start()
        self.get_logger().info(f"fleet_v4 CollectorNode up for {self._robot_name}.")

    def _build_fsm(self) -> CollectorStateMachine:
        planner_cfg = PathPlannerConfig(
            preferred_red_radius_m=self._red_radius_m,
            min_red_radius_m=min(RED_STOP_RADIUS_M, self._red_radius_m),
            arena=self._arena_cfg,
        )
        mission_cfg = MissionConfig(
            robot_name=self._robot_name,
            target_color=self._target_color,
            pre_zone_xy=self._pre_zone_xy,
            park_pose=Pose2D(
                float(self.get_parameter("park_x_m").value),
                float(self.get_parameter("park_y_m").value),
                0.0,
            ),
            planner=planner_cfg,
        )
        return CollectorStateMachine(
            StateMachineConfig(
                mission=mission_cfg,
                cube_strafe_speed_mps=float(self.get_parameter("cube_strafe_speed_mps").value),
                cube_strafe_hold_vx_mps=float(self.get_parameter("cube_strafe_hold_vx_mps").value),
            )
        )

    def _create_ros_interfaces(self) -> None:
        self._pub_plan = self.create_publisher(
            RobotPlan,
            plan_topic_for(self._robot_name),
            PLAN_QOS,
        )
        self._pub_status = self.create_publisher(
            RobotStatus,
            status_topic_for(self._robot_name),
            STATUS_QOS,
        )
        self.create_subscription(WorldState, WORLD_STATE_TOPIC, self._on_world, STATE_QOS)
        self.create_subscription(
            VirtualSensors,
            WORLD_SENSORS_TOPIC,
            self._on_sensors,
            SENSOR_QOS,
        )
        self.create_subscription(
            RobotPlan,
            plan_topic_for(self._peer_name),
            self._on_peer_plan,
            PLAN_QOS,
        )
        self.create_subscription(String, ZONE_OCCUPANT_TOPIC, self._on_occupant, OCCUPANT_QOS)
        self.create_subscription(RobotState, PERRY_STATE_TOPIC, self._on_perry, PLAN_QOS)

    def _create_timers(self) -> None:
        ctrl_hz = float(self.get_parameter("control_rate_hz").value)
        plan_hz = float(self.get_parameter("plan_rate_hz").value)
        stat_hz = float(self.get_parameter("status_rate_hz").value)
        self.create_timer(1.0 / ctrl_hz, self._on_control_tick)
        self.create_timer(1.0 / plan_hz, self._on_publish_plan)
        self.create_timer(1.0 / stat_hz, self._on_publish_status)

    def _on_world(self, msg: WorldState) -> None:
        self._world_model.update_world(from_world_state_msg(msg, time.monotonic()))

    def _on_sensors(self, msg: VirtualSensors) -> None:
        self._world_model.update_sensors(from_virtual_sensors_msg(msg, time.monotonic()))

    def _on_peer_plan(self, msg: RobotPlan) -> None:
        self._peer_plan = from_robot_plan_msg(msg, time.monotonic())

    def _on_occupant(self, msg: String) -> None:
        self._zone_bridge.on_occupant(str(msg.data), time.monotonic())

    def _on_perry(self, msg: RobotState) -> None:
        self._zone_bridge.on_perry_gate(bool(msg.gate_closed))

    def _update_pose_lost(self, own_pose: Pose2D | None, now_s: float) -> None:
        # Only the control loop writes this timer; other threads read it.
        if own_pose is not None:
            self._pose_lost_since_s = None
            return
        if self._pose_lost_since_s is None:
            self._pose_lost_since_s = now_s

    def _pose_lost_state(self, now_s: float) -> tuple[bool, float]:
        since_s = self._pose_lost_since_s
        if since_s is None:
            return False, 0.0
        lost_s = max(0.0, now_s - since_s)
        return lost_s >= POSE_LOST_REPORT_S, lost_s

    def _apply_mode_request(self, now_s: float) -> None:
        auto_request = self._manual.consume_mode_request()
        if auto_request is None:
            return
        self._manual.set_auto(auto_request)
        if not auto_request:
            self._fsm.reset()
        self._hal.stop(now_s)

    def _on_control_tick(self) -> None:
        now_s = time.monotonic()
        dt_s = max(0.0, now_s - self._last_tick_s)
        self._last_tick_s = now_s
        self._apply_mode_request(now_s)
        line_detected = self._hal.consume_line_state()
        world_age_s = self._world_model.world_age_s(now_s)
        own_pose = self._world_model.own_pose(
            now_s,
            last_cmd=self._hal.last_motion_cmd,
            latency_s=world_age_s if world_age_s is not None else 0.0,
        )
        self._update_pose_lost(own_pose, now_s)
        if own_pose is not None:
            self._fsm.record_pose(own_pose, now_s)

        if not self._manual.auto_enabled:
            self._run_manual_cycle(now_s, own_pose=own_pose)
            return

        self._run_auto_cycle(
            now_s,
            dt_s=dt_s,
            own_pose=own_pose,
            line_detected=line_detected,
        )

    def _run_manual_cycle(self, now_s: float, *, own_pose: Pose2D | None = None) -> None:
        self._active_plan = None
        self._coordinator.reset()
        self._obstacle_guard.reset()
        self._peer_guard.reset()
        self._last_guard = None
        self._last_coord = None
        # The HAL accepts only linear motion away from the black line.
        self._hal.drive(
            self._manual.current_cmd(now_s),
            now_s,
            allow_line_escape=True,
            own_pose=own_pose,
            arena_config=self._arena_cfg,
        )

    def _run_auto_cycle(
        self,
        now_s: float,
        *,
        dt_s: float,
        own_pose: Pose2D | None,
        line_detected: bool,
    ) -> None:
        cubes = self._world_model.all_cubes(now_s)
        red_xy = tuple((c.x_m, c.y_m) for c in cubes if c.color == CubeColor.RED)
        coord = self._evaluate_traffic(own_pose, now_s, red_xy)
        self._last_coord = coord
        inputs = CycleInputs(
            now_s=now_s,
            dt_s=dt_s,
            line_detected=line_detected,
            peer_plan=self._peer_plan,
            zone_granted=self._zone_bridge.is_granted(now_s),
            zone_ready=self._zone_bridge.is_ready_to_enter(now_s),
            delivery_slot_xy=select_free_delivery_slot(cubes),
            traffic_must_wait=coord is not None and coord.must_wait,
            traffic_evasion_cmd=coord.evasion_cmd if coord is not None else None,
            last_applied_cmd=self._hal.last_linear_cmd,
            front_cube=self._front_camera.latest_detection(now_s),
        )
        out = self._fsm.step(self._world_model, inputs)
        self._active_plan = out.plan
        cmd = out.cmd
        peer_pose = self._world_model.peer_pose(now_s)
        if not out.allow_line_escape and out.state != PlannerState.LEAVE:
            is_retreating_from_zone = (
                own_pose is not None
                and own_pose.x_m >= ZONE_NOTCH_CLEAR_X_M
                and cmd.vx_mps < 0.0
            )
            decision = self._obstacle_guard.filter(
                cmd,
                now_s=now_s,
                own_pose=own_pose,
                radar=self._world_model.own_obstacles(now_s),
                red_cubes_xy=red_xy,
                ignore_zone=(
                    (out.state == PlannerState.DELIVER and inputs.zone_granted)
                    or is_retreating_from_zone
                ),
                ignore_robot=own_pose is not None and peer_pose is not None,
            )
            self._last_guard = decision
            cmd = decision.cmd
        else:
            self._obstacle_guard.reset()
            self._last_guard = None

        allow_notch = (
            out.state in (PlannerState.DELIVER, PlannerState.LEAVE) and inputs.zone_granted
        )
        footprint_lookahead_s = FOOTPRINT_LOOKAHEAD_S + CAMERA_PIPELINE_LATENCY_S
        if not out.allow_line_escape:
            cmd = guard_zone_rotation(cmd, own_pose, config=self._arena_cfg)
            cmd = limit_reverse_near_border(
                cmd,
                own_pose,
                allow_zone_notch=allow_notch,
                config=self._arena_cfg,
            )
            cmd = guard_arena_footprint(
                cmd,
                own_pose,
                allow_zone_notch=allow_notch,
                lookahead_s=footprint_lookahead_s,
                config=self._arena_cfg,
            )

        # Runs last and in every state: no other rule may drive a scoop into the peer robot.
        peer_decision = self._peer_guard.filter(
            cmd,
            now_s=now_s,
            own_pose=own_pose,
            peer_pose=peer_pose,
            own_state=out.state,
            red_cubes_xy=red_xy,
            can_step_away=not out.allow_line_escape,
        )
        if peer_decision is not None:
            self._last_guard = peer_decision
            cmd = peer_decision.cmd
            if not out.allow_line_escape:
                cmd = guard_arena_footprint(
                    cmd,
                    own_pose,
                    allow_zone_notch=allow_notch,
                    lookahead_s=footprint_lookahead_s,
                    config=self._arena_cfg,
                )

        self._hal.drive(
            cmd,
            now_s,
            allow_line_escape=out.allow_line_escape,
            own_pose=own_pose,
            arena_config=self._arena_cfg,
        )
        self._zone_bridge.sync(
            want_zone=out.want_zone,
            release_zone=out.release_zone,
            delivered_color=out.delivered_color,
            now_s=now_s,
        )

    def _evaluate_traffic(
        self,
        own_pose: Pose2D | None,
        now_s: float,
        red_xy: tuple[tuple[float, float], ...],
    ) -> CoordinationDecision | None:
        if own_pose is None:
            return None
        is_peer_offline = (
            self._peer_plan is None
            or (now_s - self._peer_plan.received_at_s) > PEER_PLAN_TIMEOUT_S
            or self._peer_plan.state == PlannerState.STOPPED
        )
        own_goal_xy = (
            self._active_plan.path[-1]
            if self._active_plan is not None and self._active_plan.path
            else None
        )
        return self._coordinator.evaluate(
            own_pose,
            self._world_model.peer_pose(now_s),
            own_state=self._fsm.state,
            now_s=now_s,
            red_cubes_xy=red_xy,
            peer_plan=self._peer_plan,
            zone_occupant=self._zone_bridge.client.occupant,
            overhead_alert=self._world_model.has_virtual_event(
                VirtualSensorEvent.NEAR_ROBOT.value,
                now_s,
            ),
            is_peer_offline=is_peer_offline,
            own_goal_xy=own_goal_xy,
        )

    def _on_publish_plan(self) -> None:
        if self._manual.auto_enabled and self._active_plan is not None:
            self._pub_plan.publish(to_robot_plan_msg(self._active_plan))
            return
        plan = PlanSnapshot(self._robot_name, PlannerState.STOPPED, 0, None, (), 0.0)
        self._pub_plan.publish(to_robot_plan_msg(plan))

    def _on_publish_status(self) -> None:
        now_s = time.monotonic()
        status = self._hal.status(now_s)
        is_lost, _ = self._pose_lost_state(now_s)
        if is_lost and status.mode != RobotMode.STOPPED_LINE:
            status = RobotStatusSnapshot(
                status.line_detected,
                status.battery_v,
                status.cmd_age_ms,
                RobotMode.STOPPED_POSE_LOST,
            )
        self._pub_status.publish(to_robot_status_msg(status))

    def _build_web_server(self) -> CollectorWebServer | None:
        port = int(self.get_parameter("web_port").value)
        if port <= 0:
            return None
        host = str(self.get_parameter("web_host").value)
        return CollectorWebServer(
            host=host,
            port=port,
            get_status=self._web_status_payload,
            on_cmd=self._on_web_cmd,
            on_mode=self._on_web_mode,
            get_front_camera_jpeg=self._front_camera.latest_jpeg,
        )

    def _on_web_cmd(
        self,
        vx: float,
        vy: float,
        wz: float,
        *,
        speed_ratio: float | None = None,
    ) -> None:
        self._manual.set_normalized_cmd(
            vx,
            vy,
            wz,
            now_s=time.monotonic(),
            speed_ratio=speed_ratio,
        )

    def _on_web_mode(self, auto_enabled: bool) -> None:
        # Runs on an HTTP thread: queue the change for the control loop, which owns the
        # state machine and the HAL.
        self._manual.request_auto(auto_enabled)

    def _web_status_payload(self) -> dict[str, object]:
        now_s = time.monotonic()
        status = self._hal.status(now_s)
        pose = self._world_model.own_pose(now_s)
        is_lost, lost_s = self._pose_lost_state(now_s)
        ao_counts = self._line_sensor.last_analog_counts()
        line_label = "BLACK" if status.line_detected else "white"
        if ao_counts is not None:
            line_label = f"{line_label} ({adc_counts_to_mv(ao_counts)} mV)"
        fsm_label = self._fsm.state.value if self._manual.auto_enabled else "MANUAL"
        return build_web_status_payload(
            WebPayloadInputs(
                now_s=now_s,
                robot_name=self._robot_name,
                peer_name=self._peer_name,
                target_color=self._target_color,
                pre_zone_xy=self._pre_zone_xy,
                auto_enabled=self._manual.auto_enabled,
                fsm_state=fsm_label,
                hal_status=status,
                line_text=line_label,
                zone_status_text=self._zone_bridge.status_label(now_s),
                own_pose=pose,
                peer_pose=self._world_model.peer_pose(now_s),
                world_age_s=self._world_model.world_age_s(now_s),
                pose_lost=is_lost,
                pose_lost_s=lost_s,
                cubes=self._world_model.all_cubes(now_s),
                active_plan=self._active_plan,
                peer_plan=self._peer_plan,
                last_guard=self._last_guard,
                last_coord=self._last_coord,
                arena_cfg=self._arena_cfg,
                delivered_count=self._fsm.delivered_count,
                front_camera_active=self._front_camera.is_active(now_s),
                front_camera_text=self._front_camera.status_text(now_s),
                pose_recovery_phase=self._fsm.pose_recovery_phase.value,
                pose_recovery_attempts=self._fsm.pose_recovery_attempts,
                pose_recovery_anchor_xy=self._fsm.pose_recovery_anchor_xy,
                deliver_phase=self._fsm.deliver_phase.value,
                last_target_release_reason=self._fsm.last_target_release_reason,
                excluded_cubes_s=self._fsm.excluded_cubes_s(now_s),
            )
        )

    def shutdown_hal(self) -> None:
        """Brakes motors and closes GPIO/I2C and web server handles on teardown."""
        if self._web_server is not None:
            self._web_server.close()
        self._front_camera.close()
        self._watchdog.stop()
        self._hal.close()


def main(args: list[str] | None = None) -> None:
    """Entry point for fleet_v4_ros collector_node."""
    logging.basicConfig(
        level=logging.INFO,
        format="[%(name)s] %(levelname)s: %(message)s",
    )
    rclpy.init(args=args)
    node = CollectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown_hal()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
