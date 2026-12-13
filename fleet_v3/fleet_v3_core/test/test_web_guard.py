"""Unit tests for fleet_v3_core.web_guard request validation."""

import math

import pytest
from fleet_v3_core.web_guard import (
    WebRequestError,
    is_json_content_type,
    is_same_origin,
    parse_mode_body,
    parse_teleop_body,
)

PANEL_HOST = "ferb.local:8081"


def test_should_accept_json_content_type_with_charset() -> None:
    assert is_json_content_type("application/json") is True
    assert is_json_content_type("Application/JSON; charset=utf-8") is True


def test_should_reject_simple_cross_site_content_types() -> None:
    assert is_json_content_type("text/plain") is False
    assert is_json_content_type("application/x-www-form-urlencoded") is False
    assert is_json_content_type(None) is False


def test_should_accept_origin_matching_panel_host_for_mdns_and_dhcp_ip() -> None:
    assert is_same_origin("http://ferb.local:8081", PANEL_HOST) is True
    assert is_same_origin("http://192.168.1.109:8081", "192.168.1.109:8081") is True


def test_should_accept_requests_without_origin_from_command_line_tools() -> None:
    assert is_same_origin(None, PANEL_HOST) is True


def test_should_reject_foreign_or_null_origin() -> None:
    assert is_same_origin("http://evil.example", PANEL_HOST) is False
    assert is_same_origin("null", PANEL_HOST) is False
    assert is_same_origin("http://ferb.local:8081", None) is False


def test_should_parse_finite_teleop_axes_and_optional_speed() -> None:
    req = parse_teleop_body({"vx": 1, "vy": -0.5, "wz": 0.25, "speed": 0.5})
    default_req = parse_teleop_body({})

    assert (req.vx_ratio, req.vy_ratio, req.wz_ratio) == (1.0, -0.5, 0.25)
    assert req.speed_ratio == pytest.approx(0.5)
    assert (default_req.vx_ratio, default_req.speed_ratio) == (0.0, None)


@pytest.mark.parametrize(
    "body",
    [
        {"vx": math.nan},
        {"vy": math.inf},
        {"wz": "1"},
        {"vx": True},
        {"speed": -math.inf},
        [1, 0, 0],
    ],
)
def test_should_reject_teleop_body_when_value_is_not_finite_number(body: object) -> None:
    with pytest.raises(WebRequestError):
        parse_teleop_body(body)


def test_should_parse_boolean_mode_and_default_to_manual() -> None:
    assert parse_mode_body({"auto": True}) is True
    assert parse_mode_body({}) is False


def test_should_reject_mode_body_when_auto_is_not_boolean() -> None:
    with pytest.raises(WebRequestError):
        parse_mode_body({"auto": "true"})
