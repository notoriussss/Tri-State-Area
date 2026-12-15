"""Pure validation of :8081 panel requests that can move the robot.

A browser may send a cross-site "simple" POST (text/plain, no preflight) from any page the
operator visits. Requiring the JSON media type forces a CORS preflight that the panel never
approves, and the Origin check rejects the rest. Hostnames are compared, never fixed IPs,
because the robots change networks and get their address by DHCP.
"""

import math
from dataclasses import dataclass
from urllib.parse import urlsplit

JSON_MEDIA_TYPE: str = "application/json"
MEDIA_TYPE_SEPARATOR: str = ";"
KEY_VX: str = "vx"
KEY_VY: str = "vy"
KEY_WZ: str = "wz"
KEY_SPEED: str = "speed"
KEY_AUTO: str = "auto"
ERR_BODY_NOT_OBJECT = "request body must be a JSON object"
ERR_NOT_FINITE_NUMBER = "field must be a finite number"
ERR_NOT_BOOLEAN = "field must be a boolean"


class WebRequestError(ValueError):
    """Raised when a panel request body is malformed or carries unsafe values."""


@dataclass(frozen=True)
class TeleopRequest:
    """Normalized teleop command from the panel, each axis expected in [-1, 1]."""

    vx_ratio: float
    vy_ratio: float
    wz_ratio: float
    speed_ratio: float | None


def is_json_content_type(content_type: str | None) -> bool:
    """Returns True when the Content-Type header names the JSON media type."""
    if not content_type:
        return False

    media_type = content_type.split(MEDIA_TYPE_SEPARATOR, 1)[0]
    return media_type.strip().lower() == JSON_MEDIA_TYPE


def is_same_origin(origin: str | None, host: str | None) -> bool:
    """Returns True when the browser Origin matches the Host the panel was served from.

    Args:
        origin: Value of the Origin header, e.g. "http://ferb.local:8081". Tools such as
            curl send none and are accepted; browsers always send it on a POST.
        host: Value of the Host header, e.g. "ferb.local:8081" or "192.168.1.109:8081".

    Returns:
        True when the request may change the robot state.
    """
    if not origin:
        return True

    if not host:
        return False

    origin_netloc = urlsplit(origin).netloc.lower()
    return origin_netloc == host.strip().lower()


def parse_teleop_body(data: object) -> TeleopRequest:
    """Validates a /api/cmd body and returns its finite normalized axes.

    Raises:
        WebRequestError: When the body is not an object or a value is not finite.
    """
    body = _require_object(data)
    raw_speed = body.get(KEY_SPEED)
    return TeleopRequest(
        vx_ratio=_finite_number(body.get(KEY_VX, 0.0)),
        vy_ratio=_finite_number(body.get(KEY_VY, 0.0)),
        wz_ratio=_finite_number(body.get(KEY_WZ, 0.0)),
        speed_ratio=None if raw_speed is None else _finite_number(raw_speed),
    )


def parse_mode_body(data: object) -> bool:
    """Validates a /api/mode body and returns True for AUTO, False for MANUAL.

    Raises:
        WebRequestError: When the body is not an object or "auto" is not a boolean.
    """
    body = _require_object(data)
    value = body.get(KEY_AUTO, False)
    if not isinstance(value, bool):
        raise WebRequestError(f"{KEY_AUTO}: {ERR_NOT_BOOLEAN}")

    return value


def _require_object(data: object) -> dict:
    if not isinstance(data, dict):
        raise WebRequestError(ERR_BODY_NOT_OBJECT)

    return data


def _finite_number(value: object) -> float:
    # bool is an int subclass; "true" must not become a full-speed 1.0 command.
    is_number = isinstance(value, int | float) and not isinstance(value, bool)
    if not is_number or not math.isfinite(value):
        raise WebRequestError(f"{value!r}: {ERR_NOT_FINITE_NUMBER}")

    return float(value)
