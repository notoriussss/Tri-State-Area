"""Tests for Maestro.set_targets (0x9F) and run_trajectory using a fake serial port."""
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
import maestro  # noqa: E402


class FakeSerial:
    """Records every write() as one bytes object."""

    is_open = True

    def __init__(self, *args, **kwargs):
        self.writes = []

    def write(self, data):
        self.writes.append(bytes(data))


@pytest.fixture
def m(monkeypatch):
    monkeypatch.setattr(maestro.serial, "Serial", FakeSerial)
    return maestro.Maestro(port="fake", limits={4: (1000, 2000)})


def _quarter_us(us):
    q = int(round(us * 4))
    return [q & 0x7F, (q >> 7) & 0x7F]


def test_consecutive_channels_share_one_0x9f_frame(m):
    m.set_targets({1: 1500, 0: 1000})
    expected = bytes([0x9F, 2, 0, *_quarter_us(1000), *_quarter_us(1500)])
    assert m.ser.writes == [expected]
    # 1500 us = 6000 quarter-us = 0x1770 -> low 7 bits 0x70, high 7 bits 0x2E
    m.set_targets({5: 1500})
    assert m.ser.writes[-1] == bytes([0x9F, 1, 5, 0x70, 0x2E])


def test_non_consecutive_channels_become_separate_frames_in_one_write(m):
    m.set_targets({0: 1500, 2: 1500, 3: 1600, 10: 1700})
    frames = (
        bytes([0x9F, 1, 0, *_quarter_us(1500)])
        + bytes([0x9F, 2, 2, *_quarter_us(1500), *_quarter_us(1600)])
        + bytes([0x9F, 1, 10, *_quarter_us(1700)])
    )
    assert m.ser.writes == [frames]


def test_limits_are_clamped_like_set_us(m, capsys):
    m.set_targets({4: 2500})
    assert m.ser.writes == [bytes([0x9F, 1, 4, *_quarter_us(2000)])]
    assert "[aviso] canal 4" in capsys.readouterr().out
    m.set_us(4, 2500)
    assert m.ser.writes[-1] == bytes([0x84, 4, *_quarter_us(2000)])


def test_empty_targets_write_nothing(m):
    m.set_targets({})
    assert m.ser.writes == []


def test_set_us_bytes_are_unchanged(m):
    m.set_us(0, 1500)
    assert m.ser.writes == [bytes([0x84, 0, 0x70, 0x2E])]


def test_run_trajectory_sends_samples_in_order_paced_by_the_clock(m, monkeypatch):
    now = [100.0]
    sleeps = []
    monkeypatch.setattr(maestro.time, "monotonic", lambda: now[0])

    def fake_sleep(s):
        sleeps.append(round(s, 6))
        now[0] += s

    monkeypatch.setattr(maestro.time, "sleep", fake_sleep)
    samples = [(0.0, {0: 1000.0}), (0.02, {0: 1100.0}), (0.04, {0: 1200.0})]
    m.run_trajectory(samples)
    assert m.ser.writes == [bytes([0x9F, 1, 0, *_quarter_us(us)]) for us in (1000, 1100, 1200)]
    assert sleeps == [0.02, 0.02]
