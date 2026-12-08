"""Tests for move_joints: flag off keeps the legacy sequence, flag on streams one trajectory."""
import copy
import sys
from pathlib import Path

import pytest
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from reach import go_rest, move_joints, move_via_top, rest_pose, unfold_rest  # noqa: E402
from sort_cubes import go_up  # noqa: E402


class EventMaestro:
    """Fake Maestro that logs every call as an event, in order."""

    def __init__(self, positions):
        self.positions = dict(positions)
        self.events = []

    def get_us(self, channel):
        return self.positions.get(channel, 0)

    def set_us(self, channel, us):
        self.events.append(("set_us", channel, us))
        self.positions[channel] = us

    def wait(self, timeout=8.0):
        self.events.append(("wait",))
        return True

    def set_speed(self, channel, speed):
        self.events.append(("speed", channel, speed))

    def set_acceleration(self, channel, accel):
        self.events.append(("accel", channel, accel))

    def run_trajectory(self, samples):
        self.events.append(("trajectory", samples))
        self.positions.update(samples[-1][1])

    def kinds(self):
        return [e[0] for e in self.events]

    def trajectories(self):
        return [e[1] for e in self.events if e[0] == "trajectory"]

    def set_us_calls(self):
        return [(e[1], e[2]) for e in self.events if e[0] == "set_us"]


@pytest.fixture
def cfg():
    path = Path(__file__).resolve().parent.parent / "config" / "arm.yaml"
    return yaml.safe_load(path.read_text(encoding="utf-8"))


@pytest.fixture
def cfg_sync(cfg):
    cfg = copy.deepcopy(cfg)
    cfg["motion"]["simultaneous"] = True
    return cfg


def _ch(cfg, joint):
    return cfg["joints"][joint]["channel"]


def _arm_at(cfg, pose, **overrides):
    positions = {_ch(cfg, j): us for j, us in pose.items()}
    positions.update({_ch(cfg, j): us for j, us in overrides.items()})
    return EventMaestro(positions)


def _elsewhere(cfg):
    """An arm that is neither at rest nor at travel (so move_via_top does not unfold)."""
    pose = {"base": 1800, "hombro": 1200, "codo": 1100, "muneca": 2200, "giro": 1447}
    return _arm_at(cfg, pose)


def test_config_declares_the_flag_as_a_boolean(cfg):
    # conftest.py forces it off for the suite; arm.yaml itself carries the real-arm setting.
    assert isinstance(cfg["motion"]["simultaneous"], bool)


def test_flag_off_go_up_is_the_legacy_sequence(cfg):
    m = _elsewhere(cfg)
    go_up(cfg, m)
    expected = [("set_us", _ch(cfg, j), cfg["travel"][j]) for j in cfg["travel"]]
    legacy = [e for pair in zip(expected, [("wait",)] * len(expected)) for e in pair]
    assert m.events == legacy


def test_flag_off_never_touches_trajectory_api(cfg):
    class LegacyOnly:
        """No get_us, set_speed or run_trajectory: any call would raise AttributeError."""

        def __init__(self):
            self.sets = []

        def set_us(self, channel, us):
            self.sets.append((channel, us))

        def wait(self, timeout=8.0):
            return True

    m = LegacyOnly()
    move_joints(m, cfg, {"muneca": 2000, "codo": 1300})
    assert m.sets == [(_ch(cfg, "muneca"), 2000), (_ch(cfg, "codo"), 1300)]


def test_flag_off_move_via_top_matches_the_legacy_order(cfg):
    m = _elsewhere(cfg)
    target = {"base": 1700, "giro": 1300, "codo": 1500, "muneca": 2000}
    move_via_top(m, cfg, target, precise_base=False)
    expected = [(_ch(cfg, j), cfg["travel"][j]) for j in ("hombro", "codo", "muneca")]
    expected += [(_ch(cfg, j), target[j]) for j in ("base", "giro", "codo", "muneca")]
    assert m.set_us_calls() == expected
    assert "trajectory" not in m.kinds()


def test_flag_on_go_up_is_one_trajectory_ending_at_travel(cfg_sync):
    m = _elsewhere(cfg_sync)
    go_up(cfg_sync, m)
    assert m.set_us_calls() == []
    (samples,) = m.trajectories()
    assert samples[-1][1] == {_ch(cfg_sync, j): us for j, us in cfg_sync["travel"].items()}
    start = {"hombro": 1200, "codo": 1100, "muneca": 2200}
    assert samples[0][1] == {_ch(cfg_sync, j): us for j, us in start.items()}


def test_flag_on_lifts_and_restores_maestro_speed_limits(cfg_sync):
    m = _elsewhere(cfg_sync)
    go_up(cfg_sync, m)
    kinds = m.kinds()
    first_traj = kinds.index("trajectory")
    lifted = [e for e in m.events[:first_traj] if e[0] in ("speed", "accel")]
    restored = [e for e in m.events[first_traj:] if e[0] in ("speed", "accel")]
    assert {e[2] for e in lifted} == {0}
    assert {(e[0], e[2]) for e in restored} == {
        ("speed", cfg_sync["speed"]),
        ("accel", cfg_sync["acceleration"]),
    }


def test_flag_on_non_precise_via_top_turns_everything_in_one_trajectory(cfg_sync):
    cfg = cfg_sync
    m = _elsewhere(cfg)
    target = {"base": 1700, "giro": 1300, "codo": 1500, "muneca": 2000, "hombro": 1250}
    move_via_top(m, cfg, target, precise_base=False)
    travel_leg, turn_leg = m.trajectories()
    assert set(travel_leg[-1][1]) == {_ch(cfg, j) for j in ("hombro", "codo", "muneca")}
    assert set(turn_leg[-1][1]) == {_ch(cfg, j) for j in ("base", "giro", "codo", "muneca")}
    # hombro is still the last move and still goes through lower_shoulder (plain set_us).
    assert m.set_us_calls() == [(_ch(cfg, "hombro"), 1250)]
    assert m.kinds().index("set_us") > max(
        i for i, k in enumerate(m.kinds()) if k == "trajectory"
    )


def test_flag_on_precise_base_approach_merges_undershoot_with_the_turn(cfg_sync):
    cfg = cfg_sync
    m = _elsewhere(cfg)
    base_ch = _ch(cfg, "base")
    backlash = cfg["joints"]["base"]["backlash_us"]
    move_via_top(m, cfg, {"base": 1700, "giro": 1300, "codo": 1500}, precise_base=True)
    travel_leg, merged_leg, final_leg = m.trajectories()
    # The undershoot shares one trajectory with giro and codo...
    assert merged_leg[-1][1] == {base_ch: 1700 - backlash, _ch(cfg, "giro"): 1300,
                                 _ch(cfg, "codo"): 1500}
    # ...and the base still arrives from below: its own last move goes forward to the target.
    assert final_leg[-1][1] == {base_ch: 1700}
    assert 1700 - backlash < 1700
    assert m.set_us_calls() == []


def test_flag_off_precise_base_approach_is_the_legacy_sequence(cfg):
    m = _elsewhere(cfg)
    base_ch = _ch(cfg, "base")
    backlash = cfg["joints"]["base"]["backlash_us"]
    move_via_top(m, cfg, {"base": 1700, "giro": 1300}, precise_base=True)
    assert m.set_us_calls()[3:] == [
        (base_ch, 1700 - backlash),
        (base_ch, 1700),
        (_ch(cfg, "giro"), 1300),
    ]


def test_flag_on_rest_unfolding_is_a_cascade_in_the_same_order(cfg_sync):
    cfg = cfg_sync
    m = _arm_at(cfg, rest_pose(cfg))
    unfold_rest(m, cfg)
    assert m.set_us_calls() == []
    (samples,) = m.trajectories()
    assert samples[-1][1] == {_ch(cfg, j): cfg["travel"][j] for j in ("muneca", "codo", "hombro")}
    first_move = {}
    for t_s, point in samples:
        for ch, us in point.items():
            if ch not in first_move and us != samples[0][1][ch]:
                first_move[ch] = t_s
    order = [_ch(cfg, j) for j in ("muneca", "codo", "hombro")]
    assert [first_move[ch] for ch in order] == sorted(first_move[ch] for ch in order)
    assert first_move[order[0]] < first_move[order[2]]


def test_flag_on_go_rest_folds_in_one_cascade_ending_at_rest(cfg_sync):
    cfg = cfg_sync
    positions = {_ch(cfg, j): us for j, us in cfg["travel"].items()}
    positions[_ch(cfg, "base")] = cfg["poses"]["vista"]["base"]
    positions[_ch(cfg, "giro")] = 1300
    m = EventMaestro(positions)
    go_rest(m, cfg)
    rest = rest_pose(cfg)
    fold = m.trajectories()[-1]
    assert fold[-1][1] == {_ch(cfg, j): rest[j] for j in ("hombro", "codo", "muneca", "giro")}
    assert m.set_us_calls() == []


def test_cascade_falls_back_to_the_legacy_order_when_not_energized(cfg_sync):
    cfg = cfg_sync
    m = _arm_at(cfg, {"hombro": 0, "codo": 1100, "muneca": 2200})
    unfold_rest(m, cfg)
    assert "trajectory" not in m.kinds()
    assert m.set_us_calls() == [(_ch(cfg, j), cfg["travel"][j]) for j in ("muneca", "codo", "hombro")]


def test_cascade_falls_back_when_limits_are_missing(cfg_sync):
    cfg = cfg_sync
    del cfg["motion"]["joints"]["hombro"]
    m = _arm_at(cfg, rest_pose(cfg))
    unfold_rest(m, cfg)
    assert "trajectory" not in m.kinds()
    assert len(m.set_us_calls()) == 3


def test_flag_off_cascade_is_ignored(cfg):
    m = _arm_at(cfg, rest_pose(cfg))
    move_joints(m, cfg, {"muneca": 2000, "codo": 1300}, cascade_s=0.5)
    assert m.set_us_calls() == [(_ch(cfg, "muneca"), 2000), (_ch(cfg, "codo"), 1300)]


def test_flag_on_falls_back_to_sequential_when_a_joint_is_not_energized(cfg_sync):
    cfg = cfg_sync
    m = _arm_at(cfg, {"hombro": 0, "codo": 1100, "muneca": 2200})
    go_up(cfg, m)
    assert "trajectory" not in m.kinds()
    assert m.set_us_calls() == [(_ch(cfg, j), cfg["travel"][j]) for j in cfg["travel"]]


def test_flag_on_falls_back_when_a_joint_has_no_limits(cfg_sync):
    cfg = cfg_sync
    del cfg["motion"]["joints"]["codo"]
    m = _elsewhere(cfg)
    go_up(cfg, m)
    assert "trajectory" not in m.kinds()
    assert len(m.set_us_calls()) == 3


def test_flag_on_bad_limits_config_falls_back_before_moving(cfg_sync, capsys):
    cfg = cfg_sync
    cfg["motion"]["joints"]["codo"]["extra_key"] = 1
    m = _elsewhere(cfg)
    go_up(cfg, m)
    assert "trajectory" not in m.kinds()
    assert len(m.set_us_calls()) == 3
    assert "config invalida" in capsys.readouterr().out


def test_flag_on_logs_the_fallback_when_not_energized(cfg_sync, capsys):
    cfg = cfg_sync
    go_up(cfg, _arm_at(cfg, {"hombro": 0, "codo": 1100, "muneca": 2200}))
    assert "voy secuencial" in capsys.readouterr().out
