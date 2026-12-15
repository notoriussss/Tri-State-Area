"""Pruebas unitarias para reach.py: verificación física de posición de reposo (Fase 1)."""
import sys
from pathlib import Path
import pytest
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from reach import is_energized, is_parked, ensure_parked  # noqa: E402


class DummyMaestro:
    """Simulador de Maestro para pruebas sin hardware conectado."""

    def __init__(self, positions=None, moving=False, raise_on_get=False):
        self.positions = dict(positions or {})
        self.moving = moving
        self.raise_on_get = raise_on_get
        self.calls = []

    def get_us(self, channel):
        if self.raise_on_get:
            raise IOError("Maestro desconectada")
        return self.positions.get(channel, 0)

    def set_us(self, channel, us):
        self.calls.append(("set_us", channel, us))
        self.positions[channel] = us

    def is_moving(self):
        return self.moving

    def wait(self, timeout=8.0):
        self.calls.append(("wait", timeout))
        return True

    def set_speed(self, channel, speed):
        self.calls.append(("set_speed", channel, speed))

    def set_acceleration(self, channel, accel):
        self.calls.append(("set_acceleration", channel, accel))


@pytest.fixture
def cfg():
    path = Path(__file__).resolve().parent.parent / "config" / "arm.yaml"
    return yaml.safe_load(path.read_text(encoding="utf-8"))


def test_is_energized_all_active(cfg):
    positions = {0: 1500, 2: 1450, 4: 1300, 6: 2000, 8: 1447, 10: 750}
    m = DummyMaestro(positions)
    assert is_energized(m, cfg) is True


def test_is_energized_joint_zero(cfg):
    positions = {0: 1500, 2: 0, 4: 1300, 6: 2000, 8: 1447, 10: 750}  # hombro en 0
    m = DummyMaestro(positions)
    assert is_energized(m, cfg) is False


def test_is_energized_gripper_zero(cfg):
    positions = {0: 1500, 2: 1450, 4: 1300, 6: 2000, 8: 1447, 10: 0}  # pinza en 0
    m = DummyMaestro(positions)
    assert is_energized(m, cfg) is False


def test_is_energized_empty_or_negative(cfg):
    m_empty = DummyMaestro({})
    assert is_energized(m_empty, cfg) is False

    positions_neg = {0: 1500, 2: 1450, 4: 1300, 6: 2000, 8: -5, 10: 750}
    m_neg = DummyMaestro(positions_neg)
    assert is_energized(m_neg, cfg) is False


def test_is_energized_handles_exception(cfg):
    m_err = DummyMaestro(raise_on_get=True)
    assert is_energized(m_err, cfg) is False


def test_is_parked_exact(cfg):
    positions = {
        0: cfg["poses"]["reposo"]["base"],
        2: cfg["poses"]["reposo"]["hombro"],
        4: cfg["poses"]["reposo"]["codo"],
        6: cfg["poses"]["reposo"]["muneca"],
        8: 1447,
        10: 750,
    }
    m = DummyMaestro(positions)
    assert is_parked(m, cfg) is True


def test_is_parked_within_tolerance(cfg):
    tol = 30
    positions = {
        0: cfg["poses"]["reposo"]["base"] - 25,
        2: cfg["poses"]["reposo"]["hombro"] + 25,
        4: cfg["poses"]["reposo"]["codo"] - 20,
        6: cfg["poses"]["reposo"]["muneca"] + 15,
        8: 1447,
        10: 750,
    }
    m = DummyMaestro(positions)
    assert is_parked(m, cfg, tol_us=tol) is True


def test_is_parked_exceeds_tolerance(cfg):
    positions = {
        0: cfg["poses"]["reposo"]["base"],
        2: cfg["poses"]["reposo"]["hombro"] + 45,  # fuera de ±30 us
        4: cfg["poses"]["reposo"]["codo"],
        6: cfg["poses"]["reposo"]["muneca"],
        8: 1447,
        10: 750,
    }
    m = DummyMaestro(positions)
    assert is_parked(m, cfg, tol_us=30) is False

    # Base fuera de tolerancia
    positions[2] = cfg["poses"]["reposo"]["hombro"]
    positions[0] = cfg["poses"]["reposo"]["base"] - 50
    m_base = DummyMaestro(positions)
    assert is_parked(m_base, cfg, tol_us=30) is False


def test_is_parked_moving_returns_false(cfg):
    positions = {
        0: cfg["poses"]["reposo"]["base"],
        2: cfg["poses"]["reposo"]["hombro"],
        4: cfg["poses"]["reposo"]["codo"],
        6: cfg["poses"]["reposo"]["muneca"],
        8: 1447,
        10: 750,
    }
    m = DummyMaestro(positions, moving=True)
    assert is_parked(m, cfg) is False


def test_is_parked_unenergized_returns_false(cfg):
    positions = {
        0: 0,
        2: cfg["poses"]["reposo"]["hombro"],
        4: cfg["poses"]["reposo"]["codo"],
        6: cfg["poses"]["reposo"]["muneca"],
        8: 1447,
        10: 750,
    }
    m = DummyMaestro(positions)
    assert is_parked(m, cfg) is False


def test_ensure_parked_when_unenergized_does_not_move(cfg):
    positions = {0: 0, 2: 0, 4: 0, 6: 0, 8: 0, 10: 0}
    m = DummyMaestro(positions)
    assert ensure_parked(m, cfg) is False
    # No debe haber mandado ningún comando de set_us
    assert not any(c[0] == "set_us" for c in m.calls)


def test_ensure_parked_when_already_parked_does_not_move(cfg):
    positions = {
        0: cfg["poses"]["reposo"]["base"],
        2: cfg["poses"]["reposo"]["hombro"],
        4: cfg["poses"]["reposo"]["codo"],
        6: cfg["poses"]["reposo"]["muneca"],
        8: 1447,
        10: 750,
    }
    m = DummyMaestro(positions)
    assert ensure_parked(m, cfg) is True
    assert not any(c[0] == "set_us" for c in m.calls)


def test_ensure_parked_when_unparked_moves_and_succeeds(cfg):
    test_cfg = dict(cfg)
    test_cfg["park_settle_s"] = 0.0  # evitar sleep en pruebas rápidas
    # Brazo en otra postura cualquiera pero energizado
    positions = {0: 1500, 2: 1200, 4: 1100, 6: 1800, 8: 1447, 10: 750}
    m = DummyMaestro(positions)
    assert ensure_parked(m, test_cfg) is True
    # Comprobar que terminó en la pose de reposo
    assert m.positions[0] == cfg["poses"]["reposo"]["base"]
    assert m.positions[2] == cfg["poses"]["reposo"]["hombro"]
    assert m.positions[4] == cfg["poses"]["reposo"]["codo"]
    assert m.positions[6] == cfg["poses"]["reposo"]["muneca"]


def test_reach_correction_interpolates_and_changes_the_requested_row():
    from reach import interp_reach, reach_correction_cm

    cfg = _load_cfg_for_correction()
    assert reach_correction_cm(cfg, 10.0) == 0.0  # constant before the first point
    assert abs(reach_correction_cm(cfg, 13.22) - 0.25) < 1e-9  # halfway between 12 and 14.44
    assert reach_correction_cm(cfg, 19.0) == 0.75  # constant after the last point
    plain = interp_reach({**cfg, "reach": {**cfg["reach"], "r_correction_cm": []}}, 16.0, "grip")
    fixed = interp_reach(cfg, 16.0, "grip")
    asked = interp_reach(
        {**cfg, "reach": {**cfg["reach"], "r_correction_cm": []}},
        16.0 + reach_correction_cm(cfg, 16.0),
        "grip",
    )
    assert fixed == asked and fixed != plain


def _load_cfg_for_correction():
    import yaml
    from pathlib import Path

    path = Path(__file__).resolve().parent.parent / "config" / "arm.yaml"
    return yaml.safe_load(path.read_text(encoding="utf-8"))


def _cfg():
    return yaml.safe_load((Path(__file__).resolve().parent.parent / "config" / "arm.yaml").read_text(encoding="utf-8"))


def test_approach_is_taught_nearer_the_base_than_the_grip():
    from reach import interp_reach
    cfg = _cfg()
    r = 15.75
    shifted = interp_reach(cfg, r, "approach")
    cfg["reach"]["approach_shift_cm"] = 0.0
    plain = interp_reach(cfg, r, "approach")
    grip = interp_reach(cfg, r, "grip")
    assert plain["codo"] == pytest.approx(grip["codo"])      # no shift: only the shoulder differs
    assert shifted["codo"] != pytest.approx(grip["codo"])    # shifted: the whole arm is posed nearer the base


def test_lower_shoulder_with_a_pose_brings_codo_and_wrist_down_together():
    from reach import lower_shoulder, SPEED_UNIT_US_PER_S
    cfg = _cfg()
    ch = {j: cfg["joints"][j]["channel"] for j in ("hombro", "codo", "muneca")}
    m = DummyMaestro({ch["hombro"]: 1380, ch["codo"]: 1541, ch["muneca"]: 2040})
    lower_shoulder(m, cfg, 1239, pose={"codo": 1401, "muneca": 2051})
    assert m.positions == {ch["hombro"]: 1239, ch["codo"]: 1401, ch["muneca"]: 2051}
    set_speeds = [call for call in m.calls if call[0] == "set_speed"]
    speeds = {c: v for _, c, v in set_speeds}
    seconds = (1380 - 1239) / (cfg["descent_speed"] * SPEED_UNIT_US_PER_S)
    # each servo gets the speed that makes it finish with the shoulder (the last set_speed restores cfg speed)
    first = {c: v for _, c, v in set_speeds[:3]}
    assert first[ch["codo"]] == round((1541 - 1401) / seconds / SPEED_UNIT_US_PER_S)
    assert speeds[ch["hombro"]] == cfg["speed"]              # restored afterwards
