"""Synchronized joint-space trajectory planner (pure: no serial, no I/O).

All joints leave together and arrive together: the shared duration is set by the joint that
needs the longest time under its own speed and acceleration limits, and every other joint is
slowed down to that duration. Open loop servos give no feedback, so smoothness comes only from
the sampled target profile that this module produces.
"""
from collections import namedtuple
from math import ceil, sqrt

# Peak values of the normalized quintic "smootherstep" s(u) = 6u^5 - 15u^4 + 10u^3 on u in [0, 1]:
# s'(1/2) = 15/8 and |s''| peaks at 10/sqrt(3). Its acceleration is continuous and starts and
# ends at zero, which is what removes the jolt a trapezoid has at its corners.
SCURVE_PEAK_VELOCITY = 15.0 / 8.0
SCURVE_PEAK_ACCEL = 10.0 / sqrt(3.0)

PROFILE_TRAPEZOID = "trapezoid"
PROFILE_SCURVE = "scurve"

# Guards the ceil() that rounds the duration up to a whole number of servo periods.
PERIOD_ROUNDING_TOLERANCE = 1e-9

JointLimits = namedtuple("JointLimits", ["max_us_per_s", "max_accel_us_per_s2"])


def _min_time_s(distance_us, limits, profile):
    """Shortest duration one joint can take to cover `distance_us` within its limits."""
    v_max, a_max = limits.max_us_per_s, limits.max_accel_us_per_s2
    if distance_us <= 0.0:
        return 0.0
    if profile == PROFILE_SCURVE:
        return max(
            SCURVE_PEAK_VELOCITY * distance_us / v_max,
            sqrt(SCURVE_PEAK_ACCEL * distance_us / a_max),
        )
    if distance_us >= v_max * v_max / a_max:
        return distance_us / v_max + v_max / a_max
    return 2.0 * sqrt(distance_us / a_max)


def _trapezoid_fraction(t_s, distance_us, duration_s, accel_us_per_s2):
    """Fraction of `distance_us` covered at `t_s`: trapezoid, triangle when it cannot cruise."""
    # Smaller root of a*v^2 - a*T*v + a*d = 0 (cruise speed that uses exactly `duration_s`).
    # The clamp absorbs float noise on the joint that defines the duration (triangle case).
    disc = max(0.0, (accel_us_per_s2 * duration_s) ** 2 - 4.0 * accel_us_per_s2 * distance_us)
    v_peak = (accel_us_per_s2 * duration_s - sqrt(disc)) / 2.0
    t_ramp = v_peak / accel_us_per_s2
    if t_s <= t_ramp:
        covered = 0.5 * accel_us_per_s2 * t_s * t_s
    elif t_s < duration_s - t_ramp:
        covered = 0.5 * accel_us_per_s2 * t_ramp * t_ramp + v_peak * (t_s - t_ramp)
    else:
        remaining = duration_s - t_s
        covered = distance_us - 0.5 * accel_us_per_s2 * remaining * remaining
    return covered / distance_us


def _scurve_fraction(t_s, duration_s):
    u = t_s / duration_s
    return u * u * u * (10.0 + u * (-15.0 + 6.0 * u))


def plan_move(
    start,
    goal,
    limits,
    *,
    profile=PROFILE_TRAPEZOID,
    servo_period_s=0.02,
    delays=None,
):
    """Plans a synchronized move of several joints.

    Args:
        start: {channel: us} current pulse of every joint that takes part.
        goal: {channel: us} target pulse; must have the same channels as `start`.
        limits: {channel: JointLimits} speed (us/s) and acceleration (us/s^2) per channel.
        profile: "trapezoid" (default) or "scurve" (continuous acceleration).
        servo_period_s: Sampling period; the duration is rounded up to a multiple of it.
        delays: Optional {channel: seconds} start delay (cascade). A delayed joint holds its
            start pulse, then runs the same profile it would run without delay (shared duration
            T), then holds its goal; the total is T + max delay, rounded up to whole periods.
            Channels missing from the dict start at 0. None keeps the all-together behavior.

    Returns:
        List of (t_s, {channel: us}) samples every `servo_period_s`, starting at t = 0 with
        `start` and ending at t = duration with exactly `goal`. Joints with no distance to
        cover keep their pulse in every sample.
    """
    if profile not in (PROFILE_TRAPEZOID, PROFILE_SCURVE):
        raise ValueError(f"unknown profile: {profile!r}")
    if set(start) != set(goal):
        raise ValueError("start and goal must name the same channels")
    delays = delays or {}
    if not set(delays) <= set(start) or any(d < 0.0 for d in delays.values()):
        raise ValueError("delays must be >= 0 and name channels that take part")
    distance = {ch: abs(goal[ch] - start[ch]) for ch in start}
    duration_s = max(_min_time_s(distance[ch], limits[ch], profile) for ch in start)
    if duration_s <= 0.0:
        return [(0.0, dict(start))]
    move_steps = ceil(duration_s / servo_period_s - PERIOD_ROUNDING_TOLERANCE)
    duration_s = move_steps * servo_period_s
    max_delay_s = max(delays.values(), default=0.0)
    steps = ceil((duration_s + max_delay_s) / servo_period_s - PERIOD_ROUNDING_TOLERANCE)

    samples = []
    for k in range(steps + 1):
        t_s = k * servo_period_s
        point = {}
        for ch in start:
            local_s = t_s - delays.get(ch, 0.0)
            if k == steps or distance[ch] == 0.0 or local_s >= duration_s:
                point[ch] = goal[ch]
                continue
            if local_s <= 0.0 and ch in delays:
                point[ch] = start[ch]
                continue
            if profile == PROFILE_SCURVE:
                fraction = _scurve_fraction(local_s, duration_s)
            else:
                fraction = _trapezoid_fraction(
                    local_s, distance[ch], duration_s, limits[ch].max_accel_us_per_s2
                )
            point[ch] = start[ch] + (goal[ch] - start[ch]) * fraction
        samples.append((t_s, point))
    return samples


def drop_subresolution_steps(samples, min_step_us):
    """Keeps a channel's target unchanged until it has moved at least `min_step_us`.

    why: a servo ignores a pulse change smaller than its dead band and then jumps when the next
    steps add up. Holding the target until the change is worth `min_step_us` makes every step the
    same size instead. The last sample is always the exact goal.

    Args:
        samples: Output of plan_move, a list of (t_s, {channel: us}).
        min_step_us: Smallest change worth sending; 0 or less returns `samples` unchanged.

    Returns:
        New list of samples with the same times.
    """
    if min_step_us <= 0 or len(samples) < 2:
        return samples
    sent = dict(samples[0][1])
    out = [samples[0]]
    last_index = len(samples) - 1
    for index, (t_s, point) in enumerate(samples[1:], start=1):
        if index == last_index:
            out.append((t_s, dict(point)))
            continue
        row = {}
        for channel, us in point.items():
            if abs(us - sent[channel]) >= min_step_us:
                sent[channel] = us
            row[channel] = sent[channel]
        out.append((t_s, row))
    return out
