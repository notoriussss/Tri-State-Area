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


def plan_move(start, goal, limits, *, profile=PROFILE_TRAPEZOID, servo_period_s=0.02):
    """Plans a synchronized move of several joints.

    Args:
        start: {channel: us} current pulse of every joint that takes part.
        goal: {channel: us} target pulse; must have the same channels as `start`.
        limits: {channel: JointLimits} speed (us/s) and acceleration (us/s^2) per channel.
        profile: "trapezoid" (default) or "scurve" (continuous acceleration).
        servo_period_s: Sampling period; the duration is rounded up to a multiple of it.

    Returns:
        List of (t_s, {channel: us}) samples every `servo_period_s`, starting at t = 0 with
        `start` and ending at t = duration with exactly `goal`. Joints with no distance to
        cover keep their pulse in every sample.
    """
    if profile not in (PROFILE_TRAPEZOID, PROFILE_SCURVE):
        raise ValueError(f"unknown profile: {profile!r}")
    if set(start) != set(goal):
        raise ValueError("start and goal must name the same channels")
    distance = {ch: abs(goal[ch] - start[ch]) for ch in start}
    duration_s = max(_min_time_s(distance[ch], limits[ch], profile) for ch in start)
    if duration_s <= 0.0:
        return [(0.0, dict(start))]
    steps = ceil(duration_s / servo_period_s - PERIOD_ROUNDING_TOLERANCE)
    duration_s = steps * servo_period_s

    samples = []
    for k in range(steps + 1):
        t_s = k * servo_period_s
        point = {}
        for ch in start:
            if k == steps or distance[ch] == 0.0:
                point[ch] = goal[ch]
                continue
            if profile == PROFILE_SCURVE:
                fraction = _scurve_fraction(t_s, duration_s)
            else:
                fraction = _trapezoid_fraction(
                    t_s, distance[ch], duration_s, limits[ch].max_accel_us_per_s2
                )
            point[ch] = start[ch] + (goal[ch] - start[ch]) * fraction
        samples.append((t_s, point))
    return samples
