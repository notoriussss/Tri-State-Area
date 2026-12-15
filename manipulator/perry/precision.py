"""Prueba de precisión del brazo (al estilo de la tesis de Lugo, pero automática).

Con UN solo cubo en la zona, Perry lo lleva cerca de cada punto (arm.yaml: precision.points) y ahí
mide el error del brazo con "cerrar y soltar": baja la pinza abierta sobre el cubo, cierra SIN
levantar (los dedos centran el cubo donde la pinza realmente bajó), abre, sube y la cámara mide
cuánto se corrió. Dos veces, con la pinza girada 90°, para tener X e Y. (Agarrar y dejar en el
mismo lugar no sirve: el error se cancela.) Al final: error por punto, promedio, error cuadrático medio (RMS) y aviso si pasa de
precision.threshold_cm (los servos se desajustan con el uso: ver recomendaciones de la tesis).

  py precision.py            -> corre la prueba (también: botón "Prueba de precisión" del panel)
  py precision.py pair       -> con dos cubos pegados (botón "Precisión con 2 cubos")
Resultados: logs/precision/<fecha>.json y en el registro de la corrida.
"""
import json
import sys
import time
from math import atan2, degrees, hypot
from pathlib import Path

import yaml

HERE = Path(__file__).parent


def squeeze_error(before_a, after_a, dir_a, before_b, after_b, dir_b):
    """Error del brazo (dx, dy) a partir de dos "cerrar y soltar" en direcciones perpendiculares.

    Al cerrar sin levantar, los dedos centran el cubo entre ellos: el cubo se corre, a lo largo de
    la dirección de cierre, exactamente lo que la pinza bajó corrida. Se proyecta cada corrimiento
    sobre su dirección y se suman (las direcciones son perpendiculares).
    """
    from math import cos, sin, radians
    total = [0.0, 0.0]
    for b, a, d in ((before_a, after_a, dir_a), (before_b, after_b, dir_b)):
        u = (cos(radians(d)), sin(radians(d)))
        k = (a[0] - b[0]) * u[0] + (a[1] - b[1]) * u[1]
        total[0] += k * u[0]; total[1] += k * u[1]
    return total[0], total[1]


def safest_closing_dir(cube):
    """Closing direction (deg) of the cube's two face axes that is farthest from the arm's line.

    Closing in line with the arm fails far from the base (the outer finger lands on top of the cube).
    """
    from grasp import closing_dirs, relative_giro
    return max(closing_dirs(cube), key=lambda d: 90.0 - abs(relative_giro(cube, d)))


def summarize(pairs, threshold):
    """pairs: [((x, y) pedido, (x, y) medido o None)]. Devuelve el resumen de errores."""
    rows, missing = [], 0
    for target, got in pairs:
        if got is None:
            missing += 1
            rows.append({"target": tuple(target), "measured": None, "dx": None, "dy": None, "error": None})
            continue
        dx, dy = got[0] - target[0], got[1] - target[1]
        rows.append({"target": tuple(target), "measured": tuple(got), "dx": dx, "dy": dy, "error": hypot(dx, dy)})
    ok_rows = [r for r in rows if r["error"] is not None]
    n = len(ok_rows) or 1
    rms = (sum(r["error"] ** 2 for r in ok_rows) / n) ** 0.5 if ok_rows else None
    return {
        "rows": rows, "missing": missing, "rms": rms,
        "mean_dx": sum(r["dx"] for r in ok_rows) / n if ok_rows else None,
        "mean_dy": sum(r["dy"] for r in ok_rows) / n if ok_rows else None,
        "worst": max(ok_rows, key=lambda r: r["error"]) if ok_rows else None,
        "ok": missing == 0 and rms is not None and rms <= threshold,
        "threshold": threshold,
    }


def precision_run(cfg, m, cam, log, stop=None, status=None, pair=False):
    """Corre la prueba con el brazo. Devuelve el resumen (o None si no se pudo empezar).

    pair=True: con DOS cubos pegados y a ras, los lleva como un par a cada punto de precision.pair_points y
    mide dónde queda el par. Un par solo cierra por su lado corto, así que no hay dos direcciones
    perpendiculares: el error es el de dejarlo (X e Y), no el de «cerrar y soltar».
    """
    from grasp import GraspCfg, find_pairs
    from reach import pulses_at, move_via_top, lower_shoulder, OutOfTable
    from sort_cubes import look, pick, go_up, Cancelled

    p = cfg["precision"]
    say = status or (lambda t: None)

    def check():
        if stop is not None and stop.is_set():
            raise Cancelled()

    pairs = []
    try:
        cubes, _ = look(cfg, m, cam, log, "precision_inicio")
        gc = GraspCfg(**cfg["grasp"])
        if pair:
            found = find_pairs(cubes, gc)
            if len(cubes) != 2 or len(found) != 1:
                log(f"Prueba de precisión de par: hacen falta exactamente DOS cubos del mismo color, pegados y a ras "
                    f"(veo {len(cubes)} cubos y {len(found)} pares).")
                return None
            cube = found[0]
        else:
            if len(cubes) != 1:
                log(f"Prueba de precisión: hace falta exactamente UN cubo en la zona y veo {len(cubes)}.")
                return None
            cube = cubes[0]
        points = p["pair_points"] if pair else p["points"]
        g = cfg["gripper"]

        def nearest(cubes, x, y):
            return min(cubes, key=lambda c: hypot(c.x - x, c.y - y), default=None)

        for i, (tx, ty) in enumerate(points, 1):
            check()
            say(f"Precisión {i}/{len(points)}: llevando el {'par' if pair else 'cubo'} cerca de ({tx}, {ty})")
            try:
                pick(cfg, m, cube, cube.direction if pair else safest_closing_dir(cube), check)
            except OutOfTable as e:
                log(f"  El cubo quedó fuera de alcance ({e}): termino la prueba con lo medido.")
                break
            # why: the two measurements close along the dropped cube's face axes (angle, angle + 90); dropping it
            # at 45 deg to the arm keeps both away from the arm's line. A pair lies along X (closing across Y).
            drop_dir = 90.0 if pair else degrees(atan2(ty, tx)) + 45.0
            high = pulses_at(cfg, tx, ty, level="approach", grasp_dir=drop_dir)
            low = pulses_at(cfg, tx, ty, level="grip", grasp_dir=drop_dir)
            move_via_top(m, cfg, high)
            lower_shoulder(m, cfg, low["hombro"] + p["place_lift_us"], pose=low)
            m.set_us(g["channel"], g["open"]); m.wait(); time.sleep(0.3)
            go_up(cfg, m)
            cubes, _ = look(cfg, m, cam, log, f"precision_{i}_dejado")
            if pair:
                landed = find_pairs(cubes, gc)
                c0 = min(landed, key=lambda c: hypot(c.x - tx, c.y - ty), default=None)
            else:
                c0 = nearest(cubes, tx, ty)
            if c0 is None or hypot(c0.x - tx, c0.y - ty) > p["lost_cm"]:
                log(f"  ({tx}, {ty}): no encuentro el cubo cerca del punto. Detengo la prueba.")
                pairs.append(((tx, ty), None)); break
            if pair:
                pairs.append(((tx, ty), (c0.x, c0.y)))
                log(f"  par en ({c0.x:5.1f}, {c0.y:5.1f}): dejarlo erró X {(c0.x - tx) * 10:+.1f} mm, "
                    f"Y {(c0.y - ty) * 10:+.1f} mm ({hypot(c0.x - tx, c0.y - ty) * 10:.1f} mm)")
                cube = c0
                continue
            # medir el error del brazo AHÍ: cerrar y soltar en dos direcciones perpendiculares
            say(f"Precisión {i}/{len(p['points'])}: midiendo en ({c0.x:.1f}, {c0.y:.1f})")
            seen, prev = [], c0
            for d in (c0.angle, c0.angle + 90.0):
                check()
                hi = pulses_at(cfg, prev.x, prev.y, level="approach", grasp_dir=d)
                lo = pulses_at(cfg, prev.x, prev.y, level="grip", grasp_dir=d)
                m.set_us(g["channel"], g["open"]); m.wait()
                move_via_top(m, cfg, hi)
                lower_shoulder(m, cfg, lo["hombro"], pose=lo)
                m.set_us(g["channel"], g["closed"]); m.wait(); time.sleep(0.3)
                m.set_us(g["channel"], g["open"]); m.wait(); time.sleep(0.2)
                go_up(cfg, m)
                cubes, _ = look(cfg, m, cam, log, f"precision_{i}_cierre{len(seen) + 1}")
                now = nearest(cubes, prev.x, prev.y)
                if now is None:
                    break
                turn = abs((now.angle - prev.angle + 45) % 90 - 45)
                if turn > p["max_turn_deg"]:
                    # los dedos lo tomaron por una arista y lo hicieron girar: el corrimiento no es el error del brazo
                    log(f"  medición descartada: el cubo giró {turn:.0f}° al cerrar")
                    seen = []; break
                seen.append((prev, now, d)); prev = now
            if len(seen) < 2:
                log(f"  ({c0.x:.1f}, {c0.y:.1f}): sin medición válida en este punto; sigo con el próximo.")
                cube = nearest(cubes, c0.x, c0.y) or c0
                continue
            (b1, a1, d1), (b2, a2, d2) = seen
            dx, dy = squeeze_error((b1.x, b1.y), (a1.x, a1.y), d1, (b2.x, b2.y), (a2.x, a2.y), d2)
            pairs.append(((c0.x, c0.y), (c0.x + dx, c0.y + dy)))
            log(f"  en ({c0.x:5.1f}, {c0.y:5.1f}): la pinza baja corrida X {dx * 10:+.1f} mm, Y {dy * 10:+.1f} mm "
                f"({hypot(dx, dy) * 10:.1f} mm)  [dejarlo erró {hypot(c0.x - tx, c0.y - ty) * 10:.0f} mm]")
            cube = prev
    except Cancelled:
        log("Prueba de precisión CANCELADA."); go_up(cfg, m)
    except OutOfTable as e:
        log(f"  Fuera de alcance al medir ({e}): termino la prueba con lo medido."); go_up(cfg, m)
    s = summarize(pairs, p["threshold_cm"])
    s["kind"] = "pair" if pair else "cube"
    if s["rms"] is not None:
        log(f"Precisión: error cuadrático medio {s['rms'] * 10:.1f} mm (umbral {p['threshold_cm'] * 10:.0f} mm), "
            f"sesgo medio X {s['mean_dx'] * 10:+.1f} mm, Y {s['mean_dy'] * 10:+.1f} mm. "
            + ("OK." if s["ok"] else "PASA EL UMBRAL: conviene recalibrar."))
    out = HERE / cfg["sort"]["log_dir"] / "precision"
    out.mkdir(parents=True, exist_ok=True)
    (out / f"{time.strftime('%Y-%m-%d_%H-%M-%S')}.json").write_text(json.dumps(s, indent=1), encoding="utf-8")
    move_via_top(m, cfg, cfg["poses"]["vista"], precise_base=False)
    say("Detenido")
    return s


def main():
    from sort_cubes import Log, open_arm
    from vision import TopCamera
    cfg = yaml.safe_load((HERE / "config" / "arm.yaml").read_text(encoding="utf-8"))
    m = open_arm(cfg)
    try:
        with TopCamera(cfg) as cam:
            precision_run(cfg, m, cam, Log(cfg), pair="pair" in sys.argv[1:])
    finally:
        m.close()


if __name__ == "__main__":
    main()
