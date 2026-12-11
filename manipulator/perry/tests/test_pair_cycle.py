"""sort_loop with a pair decision: delivery count and the three verification outcomes."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from grasp import Cube  # noqa: E402
from sort_cubes import sort_loop  # noqa: E402
from zone_arbiter import PerryState, ZoneArbiter  # noqa: E402
from .test_sort_arbiter import DummyCamera, DummyLog, DummyMaestro, cfg  # noqa: E402,F401

# Real cubes from the 2026-12-08 trials.
A = Cube("azul", 17.516, 3.973, 42.67)
B = Cube("azul", 16.117, 2.625, 42.67)


def run(cfg, sequence):
    arbiter, log = ZoneArbiter(initial_state=PerryState.STOP), DummyLog()
    done = sort_loop(cfg, DummyMaestro(), DummyCamera(cfg, sequence), log, run=True, arbiter=arbiter)
    return done, arbiter, log


def results(log):
    return [r for r in log.records if r["event"] == "result"]


def test_pair_delivers_two_in_one_cycle(cfg):
    done, arbiter, log = run(cfg, [[A, B], [], []])
    assert done == 2
    assert arbiter.sorted_total == 2
    assert any("PAR de cubos azules" in m and "-> amarillo" in m for m in log.messages)
    decisions = [r for r in log.records if r["event"] == "decision"]
    assert decisions[0]["kind"] == "grab_pair" and len(decisions[0]["members"]) == 2
    assert results(log)[0]["delivered"] == 2


def test_only_one_gone_counts_one_and_replans(cfg):
    # verification still sees B near its old spot; the next look finds it alone and takes it singly
    done, arbiter, log = run(cfg, [[A, B], [B], [B], [], []])
    assert done == 2
    assert arbiter.sorted_total == 2
    assert [r.get("delivered") for r in results(log)] == [1, None]
    assert any("solo salió 1" in m for m in log.messages)


def test_none_gone_is_a_failed_grasp_and_falls_back_to_singles(cfg):
    done, arbiter, log = run(cfg, [[A, B]] * 6)
    assert done == 0
    assert arbiter.sorted_total == 0
    assert any("El agarre falló" in m for m in log.messages)
    assert any("en par por perdido" in m for m in log.messages)


def test_draw_plan_accepts_a_pair_decision_from_the_live_view():
    """The panel's live camera calls draw_plan(img, cam, cfg, cubes) with no decision: a pair there
    used to raise KeyError 'grab_pair' and kill the camera thread."""
    import numpy as np
    import yaml
    from pathlib import Path
    from audit import draw_plan
    from grasp import Cube

    cfg = yaml.safe_load(
        (Path(__file__).resolve().parent.parent / "config" / "arm.yaml").read_text(encoding="utf-8")
    )

    class Cam:
        last_frame = None

        def to_px(self, x, y):
            return 100 + 10 * x, 100 + 10 * y

    cubes = [Cube("azul", 17.516, 3.973, 42.67), Cube("azul", 16.117, 2.625, 42.67)]
    try:
        draw_plan(np.zeros((480, 640, 3), np.uint8), Cam(), cfg, cubes)
    except KeyError as e:
        raise AssertionError(f"draw_plan does not know the pair kind: {e}")
    except Exception:
        pass  # any other failure comes from the fake camera, not from the pair kind
