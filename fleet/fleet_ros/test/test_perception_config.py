"""Actual collector config/status mapping without importing ROS or hardware."""

import ast
import math
import threading
import time
from pathlib import Path
from types import SimpleNamespace

import pytest
from fleet_core import constants
from fleet_core.mission import MissionConfig
from fleet_core.navigation import NavigationConfig
from fleet_core.perception_envelope import PerceptionEnvelopeConfig
from fleet_core.state_machine import StateMachineConfig
from fleet_core.types import Pose2D

PARAMETERS = ("source_latency_bound_s", "position_error_bound_m", "heading_error_bound_rad")
SOURCE = Path(__file__).resolve().parents[1] / "fleet_ros" / "collector_node.py"


def collector(overrides=None):
    tree = ast.parse(SOURCE.read_text())
    cls = next(item for item in tree.body if isinstance(item, ast.ClassDef)
               and item.name == "CollectorNode")
    methods = {
        "_declare_all_parameters", "_build_fsm_config", "_perception_status_payload",
        "_web_status_payload", "_valid_camera_pose",
    }
    body = [item for item in cls.body if isinstance(item, ast.FunctionDef)
            and item.name in methods]
    namespace = dict(vars(constants))
    namespace.update(
        MissionConfig=MissionConfig, NavigationConfig=NavigationConfig,
        PerceptionEnvelopeConfig=PerceptionEnvelopeConfig, StateMachineConfig=StateMachineConfig,
        Pose2D=Pose2D, math=math, time=time,
    )
    exec("from __future__ import annotations\n" + ast.unparse(ast.ClassDef(
        name="Collector", bases=[], keywords=[], body=body, decorator_list=[]
    )), namespace)
    node = namespace["Collector"]()
    parameters = {}
    node.declare_parameter = parameters.setdefault
    node._declare_hardware_parameters = lambda: None
    node._declare_all_parameters()
    parameters.update(overrides or {})
    node.get_parameter = lambda name: SimpleNamespace(value=parameters[name])
    node._robot_name = "phineas"
    return node, parameters


def payload(node):
    node._control_lock = threading.RLock()
    node._hal = SimpleNamespace(status=lambda _: SimpleNamespace(
        mode=constants.RobotMode.STOPPED_WATCHDOG, line_detected=False
    ))
    node._world_model = SimpleNamespace(
        own_pose=lambda _: None, peer_pose=lambda _: None,
        world_age_s=lambda _: None, all_cubes=lambda _: (),
    )
    node._manual = SimpleNamespace(auto_enabled=False)
    node._stop_reason = None
    node._latest_plan = None
    node._fsm = SimpleNamespace(
        state=SimpleNamespace(value="STOPPED"), target_cube_id=None,
        planning_status=None, execution_revoked=False,
    )
    node._planning_executor = SimpleNamespace(is_alive=True)
    node._mode_result = "idle"
    return node._web_status_payload()


def test_should_declare_ideal_defaults_and_label_them_unmeasured() -> None:
    node, parameters = collector()
    assert all(parameters[name] == 0.0 for name in PARAMETERS)
    config = node._build_fsm_config()
    assert config.perception == PerceptionEnvelopeConfig()
    status = payload(node)["perception_assumptions"]
    assert status["mode"] == "IDEAL_UNMEASURED"
    assert status["calibration_verified"] is False


def test_should_map_explicit_bounds_to_actual_core_config_and_applied_status() -> None:
    bounds = dict(zip(PARAMETERS, (0.12, 0.004, 0.03), strict=True))
    node, parameters = collector(bounds)
    config = node._build_fsm_config()
    assert isinstance(config, StateMachineConfig)
    assert config.perception == PerceptionEnvelopeConfig(**bounds)
    parameters[PARAMETERS[0]] = 0.5
    status = payload(node)["perception_assumptions"]
    assert status["mode"] == "CONFIGURED_BOUNDS_UNVERIFIED"
    assert status["calibration_verified"] is False
    assert all(status[name] == value for name, value in bounds.items())


@pytest.mark.parametrize("name", PARAMETERS)
@pytest.mark.parametrize("value", [-0.01, float("nan"), float("inf")])
def test_should_reject_invalid_bounds_before_constructing_controller(name, value) -> None:
    node, _ = collector({name: value})
    with pytest.raises(ValueError):
        node._build_fsm_config()
