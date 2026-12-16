"""Parameter declarations and HAL factory helpers for fleet_v4_ros CollectorNode."""

from fleet_v4_core.constants import (
    CONTROL_RATE_HZ,
    DEFAULT_BATTERY_V,
    DEFAULT_CUBE_STRAFE_HOLD_VX_MPS,
    DEFAULT_CUBE_STRAFE_SPEED_MPS,
    DEFAULT_FL_CHANNELS,
    DEFAULT_FL_INVERTED,
    DEFAULT_FL_PINS,
    DEFAULT_FR_CHANNELS,
    DEFAULT_FR_INVERTED,
    DEFAULT_FR_PINS,
    DEFAULT_LINE_ADC_CHANNEL,
    DEFAULT_LINE_BLACK_MV,
    DEFAULT_LINE_BLACK_VALUE,
    DEFAULT_LINE_CONFIRM_READS,
    DEFAULT_LINE_SENSOR_PIN,
    DEFAULT_MAX_DUTY_RATIO,
    DEFAULT_MAX_WHEEL_SPEED_MPS,
    DEFAULT_NSLEEP_PINS,
    DEFAULT_PARK_UPPER_XY,
    DEFAULT_PWM_FREQUENCY_HZ,
    DEFAULT_RL_CHANNELS,
    DEFAULT_RL_INVERTED,
    DEFAULT_RL_PINS,
    DEFAULT_RR_CHANNELS,
    DEFAULT_RR_INVERTED,
    DEFAULT_RR_PINS,
    HAL_WATCHDOG_TIMEOUT_S,
    HALF_TRACK_M,
    HALF_WHEELBASE_M,
    IN_ZONE_LANE_UPPER_Y_M,
    MEASURED_BORDER_STOP_M,
    PLAN_RATE_HZ,
    PRE_ZONE_X_M,
    RED_PREFERRED_RADIUS_M,
    STATUS_RATE_HZ,
    WHEEL_RADIUS_M,
    ZONE_CALL_TIMEOUT_S,
    ZONE_HEARTBEAT_TIMEOUT_S,
    ZONE_LEASE_RENEW_S,
    CubeColor,
    MotorDriverType,
    RobotName,
)
from fleet_v4_core.hal_guard import HalGuard, HalGuardConfig
from fleet_v4_core.hal_line import (
    FakeLineSensor,
    LineSensorBackend,
    LineSensorConfig,
    Tcrt5000LineSensor,
)
from fleet_v4_core.hal_motors import MotorHardwareConfig, build_motors
from fleet_v4_core.types import MecanumGeometry
from rclpy.node import Node

from fleet_v4_ros.web_server import DEFAULT_WEB_HOST, DEFAULT_WEB_PORT

DISABLED_PIN = -1
NO_ADC_CHANNEL = -1


def declare_collector_parameters(node: Node) -> None:
    """Declares all mission, timing, hardware, and web parameters on node."""
    _declare_mission_parameters(node)
    _declare_hardware_parameters(node)


def build_node_hal(node: Node) -> tuple[HalGuard, LineSensorBackend]:
    """Instantiates motor and line-sensor backends wrapped by HalGuard."""
    driver = MotorDriverType(str(node.get_parameter("motor_driver").value))
    motors = build_motors(
        MotorHardwareConfig(
            driver=driver,
            fl_channels=_int_pair(node, "fl_channels"),
            fr_channels=_int_pair(node, "fr_channels"),
            rl_channels=_int_pair(node, "rl_channels"),
            rr_channels=_int_pair(node, "rr_channels"),
            fl_pins=_int_pair(node, "fl_pins"),
            fr_pins=_int_pair(node, "fr_pins"),
            rl_pins=_int_pair(node, "rl_pins"),
            rr_pins=_int_pair(node, "rr_pins"),
            nsleep_pins=_int_pair(node, "nsleep_pins"),
            fl_inverted=bool(node.get_parameter("fl_inverted").value),
            fr_inverted=bool(node.get_parameter("fr_inverted").value),
            rl_inverted=bool(node.get_parameter("rl_inverted").value),
            rr_inverted=bool(node.get_parameter("rr_inverted").value),
            pwm_frequency_hz=int(node.get_parameter("pwm_frequency_hz").value),
            max_duty_ratio=float(node.get_parameter("max_duty_ratio").value),
        )
    )
    line_sensor = _build_line_sensor(node, driver)
    geometry = MecanumGeometry(
        wheel_radius_m=float(node.get_parameter("wheel_radius_m").value),
        half_wheelbase_m=float(node.get_parameter("half_wheelbase_m").value),
        half_track_m=float(node.get_parameter("half_track_m").value),
    )
    guard = HalGuard(
        motors,
        line_sensor,
        HalGuardConfig(
            geometry=geometry,
            max_wheel_speed_mps=float(node.get_parameter("max_wheel_speed_mps").value),
            watchdog_timeout_s=float(node.get_parameter("watchdog_timeout_s").value),
            battery_v=float(node.get_parameter("battery_v").value),
        ),
    )
    return guard, line_sensor


def _declare_mission_parameters(node: Node) -> None:
    node.declare_parameter("robot_name", RobotName.PHINEAS.value)
    node.declare_parameter("peer_name", RobotName.FERB.value)
    node.declare_parameter("target_color", CubeColor.BLUE.value)
    node.declare_parameter("pre_zone_x_m", PRE_ZONE_X_M)
    node.declare_parameter("pre_zone_y_m", IN_ZONE_LANE_UPPER_Y_M)
    node.declare_parameter("park_x_m", DEFAULT_PARK_UPPER_XY[0])
    node.declare_parameter("park_y_m", DEFAULT_PARK_UPPER_XY[1])
    node.declare_parameter("red_transit_radius_m", RED_PREFERRED_RADIUS_M)
    node.declare_parameter("border_stop_m", MEASURED_BORDER_STOP_M)
    node.declare_parameter("cube_strafe_speed_mps", DEFAULT_CUBE_STRAFE_SPEED_MPS)
    node.declare_parameter("cube_strafe_hold_vx_mps", DEFAULT_CUBE_STRAFE_HOLD_VX_MPS)
    node.declare_parameter("control_rate_hz", CONTROL_RATE_HZ)
    node.declare_parameter("plan_rate_hz", PLAN_RATE_HZ)
    node.declare_parameter("status_rate_hz", STATUS_RATE_HZ)
    node.declare_parameter("zone_heartbeat_timeout_s", ZONE_HEARTBEAT_TIMEOUT_S)
    node.declare_parameter("zone_lease_renew_s", ZONE_LEASE_RENEW_S)
    node.declare_parameter("zone_call_timeout_s", ZONE_CALL_TIMEOUT_S)
    node.declare_parameter("watchdog_timeout_s", HAL_WATCHDOG_TIMEOUT_S)
    node.declare_parameter("battery_v", DEFAULT_BATTERY_V)
    node.declare_parameter("auto_enabled", False)
    node.declare_parameter("web_host", DEFAULT_WEB_HOST)
    node.declare_parameter("web_port", DEFAULT_WEB_PORT)


def _declare_hardware_parameters(node: Node) -> None:
    node.declare_parameter("wheel_radius_m", WHEEL_RADIUS_M)
    node.declare_parameter("half_wheelbase_m", HALF_WHEELBASE_M)
    node.declare_parameter("half_track_m", HALF_TRACK_M)
    node.declare_parameter("max_wheel_speed_mps", DEFAULT_MAX_WHEEL_SPEED_MPS)
    node.declare_parameter("motor_driver", MotorDriverType.FUSION_HAT.value)
    node.declare_parameter("fl_channels", list(DEFAULT_FL_CHANNELS))
    node.declare_parameter("fr_channels", list(DEFAULT_FR_CHANNELS))
    node.declare_parameter("rl_channels", list(DEFAULT_RL_CHANNELS))
    node.declare_parameter("rr_channels", list(DEFAULT_RR_CHANNELS))
    node.declare_parameter("fl_pins", list(DEFAULT_FL_PINS))
    node.declare_parameter("fr_pins", list(DEFAULT_FR_PINS))
    node.declare_parameter("rl_pins", list(DEFAULT_RL_PINS))
    node.declare_parameter("rr_pins", list(DEFAULT_RR_PINS))
    node.declare_parameter("nsleep_pins", list(DEFAULT_NSLEEP_PINS))
    node.declare_parameter("fl_inverted", DEFAULT_FL_INVERTED)
    node.declare_parameter("fr_inverted", DEFAULT_FR_INVERTED)
    node.declare_parameter("rl_inverted", DEFAULT_RL_INVERTED)
    node.declare_parameter("rr_inverted", DEFAULT_RR_INVERTED)
    node.declare_parameter("pwm_frequency_hz", DEFAULT_PWM_FREQUENCY_HZ)
    node.declare_parameter("max_duty_ratio", DEFAULT_MAX_DUTY_RATIO)
    node.declare_parameter("line_pin", DEFAULT_LINE_SENSOR_PIN)
    node.declare_parameter("line_black_value", DEFAULT_LINE_BLACK_VALUE)
    node.declare_parameter("line_confirm_reads", DEFAULT_LINE_CONFIRM_READS)
    node.declare_parameter("line_adc_channel", DEFAULT_LINE_ADC_CHANNEL)
    node.declare_parameter("line_black_mv", DEFAULT_LINE_BLACK_MV)
    node.declare_parameter("front_camera_enabled", True)
    node.declare_parameter("front_camera_device", 0)
    node.declare_parameter("front_camera_vflip", True)
    node.declare_parameter("front_camera_hflip", True)


def _build_line_sensor(node: Node, driver: MotorDriverType) -> LineSensorBackend:
    pin = int(node.get_parameter("line_pin").value)
    raw_adc = int(node.get_parameter("line_adc_channel").value)
    cfg = LineSensorConfig(
        pin=pin,
        black_value=int(node.get_parameter("line_black_value").value),
        confirm_reads=int(node.get_parameter("line_confirm_reads").value),
        adc_channel=None if raw_adc == NO_ADC_CHANNEL else raw_adc,
        black_mv=int(node.get_parameter("line_black_mv").value),
    )
    if driver == MotorDriverType.FAKE or pin == DISABLED_PIN:
        return FakeLineSensor(cfg)

    return Tcrt5000LineSensor(cfg)


def _int_pair(node: Node, name: str) -> tuple[int, int]:
    vals = list(node.get_parameter(name).value)
    return int(vals[0]), int(vals[1])
