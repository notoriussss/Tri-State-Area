"""Pure logic for re-teaching the box drop poses from the web panel.

No serial port, no HTTP and no file IO here: the panel glue in audit_web.py does that.
"""
import re

BOX_POSES = {"amarillo": "amarillo", "verde": "verde"}
JOINTS = ("base", "hombro", "codo", "muneca", "giro")
JOG_MAX_US = 100
POSES_SECTION = "poses:"
STAMP_NOTE = "recalibrada desde el panel"
NO_COMMENT_SEP = "   # "
COMMENT_SEP = " | "
LOOPBACK_ADDRS = ("127.0.0.1", "::1", "::ffff:127.0.0.1")

_BRACES = r"\{[^}]*\}"


def jog_target(current_us, delta_us, lo, hi):
    """Returns the pulse after moving one joint by delta, clamped to its limits.

    Args:
        current_us: Current pulse of the joint, in microseconds.
        delta_us: Requested relative move, in microseconds.
        lo: Minimum allowed pulse.
        hi: Maximum allowed pulse.

    Returns:
        A (target_us, was_clamped) tuple.

    Raises:
        ValueError: If abs(delta_us) exceeds JOG_MAX_US.
    """
    if abs(delta_us) > JOG_MAX_US:
        raise ValueError(f"|delta| {delta_us} us exceeds the {JOG_MAX_US} us jog limit")
    raw = current_us + delta_us
    target = min(max(raw, lo), hi)
    return target, target != raw


def check_pose_in_limits(pulses, limits):
    """Returns the names of the joints whose pulse is outside its [min, max] range.

    Args:
        pulses: Mapping joint name -> pulse in microseconds.
        limits: Mapping joint name -> (min, max) in microseconds.
    """
    return [j for j in JOINTS if not limits[j][0] <= pulses[j] <= limits[j][1]]


def replace_pose_line(yaml_text, name, pulses, stamp):
    """Rewrites only the braces of one pose line inside the `poses:` block.

    The rest of the line is kept and the recalibration stamp is appended to its
    trailing comment (a comment is added when there is none).

    Raises:
        ValueError: If the pose line is not found exactly once.
    """
    lines = yaml_text.splitlines(keepends=True)
    start = next((i for i, ln in enumerate(lines) if ln.rstrip() == POSES_SECTION), None)
    if start is None:
        raise ValueError("poses section not found")
    pattern = re.compile(rf"^(  {re.escape(name)}:\s*)({_BRACES})(.*)$")
    hits = []
    for i in range(start + 1, len(lines)):
        body = lines[i].rstrip("\r\n")
        if body and not body[0].isspace() and not body.startswith("#"):
            break  # next top-level key: end of the poses block
        match = pattern.match(body)
        if match:
            hits.append((i, match, lines[i][len(body):]))
    if len(hits) != 1:
        raise ValueError(f"pose '{name}' found {len(hits)} times, expected exactly once")
    i, match, eol = hits[0]
    braces = "{" + ", ".join(f"{j}: {int(pulses[j])}" for j in JOINTS) + "}"
    note = f"{STAMP_NOTE} {stamp}"
    rest = match.group(3).rstrip()
    if "#" not in rest:
        rest = rest + NO_COMMENT_SEP + note
    elif not rest.endswith(note):
        rest = rest + COMMENT_SEP + note
    lines[i] = match.group(1) + braces + rest + eol
    return "".join(lines)


def is_loopback(addr):
    """True when the client address is the local machine."""
    return addr in LOOPBACK_ADDRS
