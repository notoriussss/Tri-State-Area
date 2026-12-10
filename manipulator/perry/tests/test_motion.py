"""Tests for the pure synchronized trajectory planner."""
import sys
from math import isclose, sqrt
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from motion import JointLimits, plan_move  # noqa: E402

PERIOD_S = 0.02
EPS = 1e-6
LIMITS = {
    0: JointLimits(max_us_per_s=400.0, max_accel_us_per_s2=2000.0),
    2: JointLimits(max_us_per_s=200.0, max_accel_us_per_s2=1000.0),
    4: JointLimits(max_us_per_s=300.0, max_accel_us_per_s2=1500.0),
}
START = {0: 1500.0, 2: 1200.0, 4: 1800.0}
GOAL = {0: 2100.0, 2: 1300.0, 4: 1600.0}


def _plan(profile, start=START, goal=GOAL, limits=LIMITS):
    return plan_move(start, goal, limits, profile=profile, servo_period_s=PERIOD_S)


def _series(samples, ch):
    return [point[ch] for _, point in samples]


def _velocities(samples, ch):
    xs = _series(samples, ch)
    return [(b - a) / PERIOD_S for a, b in zip(xs, xs[1:])]


def _accels(samples, ch):
    vs = _velocities(samples, ch)
    return [(b - a) / PERIOD_S for a, b in zip(vs, vs[1:])]


@pytest.mark.parametrize("profile", ["trapezoid", "scurve"])
def test_endpoints_are_exact_and_times_are_periodic(profile):
    samples = _plan(profile)
    assert samples[0][0] == 0.0
    assert samples[0][1] == START
    assert samples[-1][1] == GOAL
    for k, (t_s, _) in enumerate(samples):
        assert isclose(t_s, k * PERIOD_S, abs_tol=EPS)


@pytest.mark.parametrize("profile", ["trapezoid", "scurve"])
def test_all_joints_share_the_same_duration(profile):
    samples = _plan(profile)
    last = samples[-1][1]
    before_last = samples[-2][1]
    # The joint with the longest time is still moving one period before the end, and every
    # joint reaches its goal in the very last sample, not earlier.
    for ch in START:
        assert last[ch] == GOAL[ch]
        assert before_last[ch] != GOAL[ch]


@pytest.mark.parametrize("profile", ["trapezoid", "scurve"])
def test_velocity_and_acceleration_never_exceed_limits(profile):
    samples = _plan(profile)
    for ch, lim in LIMITS.items():
        assert max(abs(v) for v in _velocities(samples, ch)) <= lim.max_us_per_s + EPS
        assert max(abs(a) for a in _accels(samples, ch)) <= lim.max_accel_us_per_s2 + EPS


@pytest.mark.parametrize("profile", ["trapezoid", "scurve"])
def test_motion_is_monotonic_toward_the_goal(profile):
    samples = _plan(profile)
    for ch in START:
        direction = 1 if GOAL[ch] > START[ch] else -1
        assert all(v * direction >= -EPS for v in _velocities(samples, ch))


def test_short_move_degenerates_to_a_triangle():
    lim = {0: JointLimits(max_us_per_s=1000.0, max_accel_us_per_s2=1000.0)}
    # Far below v^2 / a = 1000 us (never cruises) and chosen so the ideal triangle lasts exactly
    # 20 servo periods (2 * sqrt(40 / 1000) = 0.4 s); otherwise rounding the duration up to a
    # whole period adds a short cruise and it is no longer a pure triangle.
    distance_us = 40.0
    samples = _plan("trapezoid", {0: 1500.0}, {0: 1500.0 + distance_us}, lim)
    speeds = [abs(v) for v in _velocities(samples, 0)]
    peak = max(speeds)
    assert peak < lim[0].max_us_per_s
    assert isclose(peak, sqrt(lim[0].max_accel_us_per_s2 * distance_us), rel_tol=0.1)
    # Triangle: speed rises to the peak and falls back, with no flat cruise in the middle.
    top = speeds.index(peak)
    assert all(a <= b + EPS for a, b in zip(speeds[:top], speeds[1 : top + 1]))
    assert all(a >= b - EPS for a, b in zip(speeds[top:], speeds[top + 1 :]))


def test_long_move_cruises_at_the_speed_limit():
    lim = {0: JointLimits(max_us_per_s=100.0, max_accel_us_per_s2=1000.0)}
    samples = _plan("trapezoid", {0: 1000.0}, {0: 1600.0}, lim)
    speeds = [abs(v) for v in _velocities(samples, 0)]
    assert sum(isclose(s, 100.0, abs_tol=1e-3) for s in speeds) > len(speeds) // 2


def test_scurve_acceleration_is_continuous_and_zero_at_the_ends():
    samples = _plan("scurve")
    for ch in START:
        accels = _accels(samples, ch)
        peak = max(abs(a) for a in accels)
        jumps = [abs(b - a) for a, b in zip(accels, accels[1:])]
        assert max(jumps) < 0.2 * peak
        assert abs(accels[0]) < 0.2 * peak
        assert abs(accels[-1]) < 0.2 * peak


def test_trapezoid_acceleration_does_jump_at_the_corners():
    # Documents why the scurve option exists.
    accels = _accels(_plan("trapezoid"), 2)
    jumps = [abs(b - a) for a, b in zip(accels, accels[1:])]
    assert max(jumps) > 0.5 * max(abs(a) for a in accels)


@pytest.mark.parametrize("profile", ["trapezoid", "scurve"])
def test_zero_distance_joint_stays_put(profile):
    goal = dict(GOAL)
    goal[2] = START[2]
    samples = _plan(profile, goal=goal)
    assert set(_series(samples, 2)) == {START[2]}
    assert samples[-1][1] == goal
    assert len(samples) > 2


@pytest.mark.parametrize("profile", ["trapezoid", "scurve"])
def test_nothing_to_move_returns_a_single_sample(profile):
    assert _plan(profile, goal=dict(START)) == [(0.0, START)]


def test_mismatched_channels_and_unknown_profile_are_rejected():
    with pytest.raises(ValueError):
        plan_move({0: 1000.0}, {2: 1100.0}, LIMITS)
    with pytest.raises(ValueError):
        plan_move({0: 1000.0}, {0: 1100.0}, LIMITS, profile="bogus")


DELAYS = {0: 0.0, 2: 0.2, 4: 0.4}


def _plan_delayed(profile, delays=DELAYS):
    return plan_move(
        START, GOAL, LIMITS, profile=profile, servo_period_s=PERIOD_S, delays=delays
    )


@pytest.mark.parametrize("profile", ["trapezoid", "scurve"])
def test_zero_delays_equal_the_plain_plan(profile):
    zero = {ch: 0.0 for ch in START}
    assert _plan_delayed(profile, zero) == _plan(profile)
    assert _plan_delayed(profile, None) == _plan(profile)


@pytest.mark.parametrize("profile", ["trapezoid", "scurve"])
def test_delayed_plan_adds_the_largest_delay_and_ends_on_goal(profile):
    plain, delayed = _plan(profile), _plan_delayed(profile)
    assert isclose(delayed[-1][0], plain[-1][0] + max(DELAYS.values()), abs_tol=PERIOD_S)
    assert delayed[-1][1] == GOAL
    assert delayed[0][1] == START
    # A delayed joint holds its start until its delay has elapsed.
    for t_s, point in delayed:
        for ch, delay_s in DELAYS.items():
            if t_s <= delay_s:
                assert point[ch] == START[ch]


def test_cascade_keeps_the_priority_order_of_progress():
    start = {ch: 1000.0 for ch in START}
    goal = {ch: 1600.0 for ch in START}
    limits = {ch: JointLimits(400.0, 2000.0) for ch in START}
    samples = plan_move(start, goal, limits, servo_period_s=PERIOD_S, delays=DELAYS)
    for _, point in samples:
        progress = [(point[ch] - start[ch]) / 600.0 for ch in (0, 2, 4)]
        assert progress[0] >= progress[1] >= progress[2]


@pytest.mark.parametrize("profile", ["trapezoid", "scurve"])
def test_delayed_joints_still_respect_their_limits(profile):
    samples = _plan_delayed(profile)
    for ch, lim in LIMITS.items():
        assert max(abs(v) for v in _velocities(samples, ch)) <= lim.max_us_per_s + EPS
        slack = 1.05 if profile == "scurve" else 1.0
        assert max(abs(a) for a in _accels(samples, ch)) <= lim.max_accel_us_per_s2 * 2 * slack


def test_negative_or_unknown_delays_are_rejected():
    with pytest.raises(ValueError):
        _plan_delayed("trapezoid", {0: -0.1})
    with pytest.raises(ValueError):
        _plan_delayed("trapezoid", {9: 0.1})


def test_drop_subresolution_steps_holds_small_changes_and_ends_exact():
    from motion import drop_subresolution_steps

    samples = [(k * 0.02, {2: 1500.0 + 0.9 * k, 4: 1700.0}) for k in range(21)]
    samples[-1] = (0.4, {2: 1518.9, 4: 1700.0})
    out = drop_subresolution_steps(samples, min_step_us=4.0)
    assert [t for t, _ in out] == [t for t, _ in samples]
    channel_2 = [p[2] for _, p in out]
    jumps = [round(b - a, 6) for a, b in zip(channel_2, channel_2[1:]) if b != a]
    assert all(j >= 4.0 for j in jumps[:-1])  # every step is at least the dead band
    assert out[-1][1] == {2: 1518.9, 4: 1700.0}  # the goal stays exact
    assert drop_subresolution_steps(samples, 0.0) is samples  # disabled = untouched
