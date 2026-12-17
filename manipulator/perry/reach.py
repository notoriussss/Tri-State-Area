"""Llevar la pinza a un punto (x, y) de la mesa usando posturas enseñadas.

La pinza baja siempre igual, así que hombro, codo y muñeca dependen solo de la
distancia r al eje de la base. En arm.yaml (`reach`) hay una tabla de posturas
reales (r -> pulsos) y aquí se interpola entre filas. La base se calcula con su
calibración (ángulo -> pulso) y el giro con la de la muñeca giratoria.

Se usa en lugar de la cinemática para hombro, codo y muñeca porque medir esos
ángulos con fotos daba ±3° de error; una postura enseñada es exacta.

La base tiene juego mecánico (~7°): siempre se llega a su pulso desde abajo,
pasando antes por pulso - backlash_us.
"""
from math import atan2, degrees, hypot
import time

from kinematics import angle_to_us
from motion import JointLimits, drop_subresolution_steps, plan_move

ARM = ["hombro", "codo", "muneca"]


class OutOfTable(ValueError):
    pass


def reach_correction_cm(cfg, r):
    """Extra distance (cm) to ask the taught table for at `r`, from reach.r_correction_cm.

    why: measured with a side camera (08-12), the gripper lands short of the requested r after the
    support spring change. The list is [[r_cm, correction_cm], ...] sorted by r; it is linearly
    interpolated and constant beyond its ends. Empty or missing means no correction.
    """
    points = sorted(cfg["reach"].get("r_correction_cm", []))
    if not points:
        return 0.0
    if r <= points[0][0]:
        return points[0][1]
    for (r0, c0), (r1, c1) in zip(points, points[1:]):
        if r <= r1:
            return c0 + (c1 - c0) * (r - r0) / (r1 - r0)
    return points[-1][1]


def interp_reach(cfg, r, level="grip"):
    """Pulsos de hombro, codo y muñeca para la distancia r (cm), interpolando la tabla."""
    rows = sorted(cfg["reach"]["rows"], key=lambda row: row["r"])
    r_max = min(rows[-1]["r"], cfg["reach"].get("max_r", rows[-1]["r"]))
    if not rows[0]["r"] <= r <= r_max:
        raise OutOfTable(f"r = {r:.1f} cm fuera de alcance [{rows[0]['r']}, {r_max}]")
    if level == "approach":
        # why: raising the shoulder swings the tip outward along an arc, so a plain approach hovers ~1.5 cm
        # ahead of the target and the descent sweeps the fingers across the cubes behind it. Hovering from a
        # pose taught nearer the base puts the tip above the target; lower_shoulder(pose=) then descends.
        r -= cfg["reach"].get("approach_shift_cm", 0.0)
    r = min(max(r + reach_correction_cm(cfg, r), rows[0]["r"]), rows[-1]["r"])
    for lo, hi in zip(rows, rows[1:]):
        if lo["r"] <= r <= hi["r"]:
            t = (r - lo["r"]) / (hi["r"] - lo["r"]) if hi["r"] > lo["r"] else 0.0
            us = {j: lo[j] + t * (hi[j] - lo[j]) for j in ARM}
            break
    us["hombro"] += cfg["reach"].get("grip_shoulder_offset_us", 0)
    if level == "approach":
        us["hombro"] += cfg["reach"]["approach_shoulder_us"]
    return us


def pulses_at(cfg, x, y, cube_angle=0.0, level="grip", grasp_dir=None):
    """Pulsos de base, hombro, codo, muñeca y giro para dejar la pinza sobre (x, y).

    grasp_dir: dirección (grados, en la mesa) en que deben cerrar los dedos. Si se da, el giro
    va a [-90, 90) y permite elegir cualquiera de los dos ejes del cubo. Si no, se usa el eje
    del cubo más cercano (giro en [-45, 45]).
    """
    base = degrees(atan2(y, x))
    if grasp_dir is not None:
        # con giro 0 los dedos cierran perpendiculares al brazo (base + 90°); la pinza es simétrica cada 180°
        giro = ((grasp_dir - 90.0 - base + 90.0) % 180.0) - 90.0
    else:
        # el cubo es simétrico cada 90°: el giro relativo se lleva a [-45, 45]
        giro = ((cube_angle - base + 45) % 90) - 45
    us = interp_reach(cfg, hypot(x, y), level)
    us["base"] = angle_to_us(cfg["joints"]["base"], base)
    us["giro"] = angle_to_us(cfg["joints"]["giro"], giro)
    return us


def move_via_top(m, cfg, target, precise_base=True):
    """Va a `target` ({articulación: pulso}) pasando por arriba, de a una articulación.

    1) sube a la pose de traslado (hombro, codo, muñeca), 2) gira base y giro allá arriba,
    3) baja: primero codo y muñeca, el hombro al final. Así nunca barre contenedores ni cubos.
    precise_base=False gira la base directo (sin compensar el juego): sirve para contenedores
    y poses fijas, donde un ida y vuelta solo sacude el cubo.
    """
    if at_rest(m, cfg):
        unfold_rest(m, cfg)
    move_joints(m, cfg, {j: cfg["travel"][j] for j in ARM})
    turn = {"base": target["base"]} if "base" in target and not precise_base else {}
    turn.update({j: target[j] for j in ("giro", "codo", "muneca") if j in target})
    if "base" in target and precise_base:
        if cfg.get("motion", {}).get("simultaneous", False):
            # The undershoot only has to happen BEFORE the final base move, not before giro, codo
            # and muneca (hombro is still at travel height), so they share its trajectory.
            turn["base"] = target["base"] - cfg["joints"]["base"]["backlash_us"]
            move_joints(m, cfg, turn)
            move_joints(m, cfg, {"base": target["base"]})
            turn = {}
        else:
            set_base(m, cfg, target["base"])
    # With the flag on, everything that is not the precise (ordered) base approach moves together:
    # base turning at travel height, giro and the wrist/elbow opening. hombro stays last and slow.
    move_joints(m, cfg, turn)
    if "hombro" in target:
        lower_shoulder(m, cfg, target["hombro"])


def move_joints(m, cfg, goal, cascade_s=0.0):
    """Moves independent joints to `goal` ({joint: pulse}), together when the flag is on.

    With cfg["motion"]["simultaneous"] false (default) it does exactly the legacy thing: one
    set_us + wait per joint, in the order of `goal`. With it true, one synchronized trajectory
    from motion.plan_move is streamed so every joint arrives at the same time. Callers must
    only pass joints whose order does not matter, or use cascade_s for ordered ones (never the
    base backlash final move, the slow shoulder descent or the push).

    cascade_s > 0 (with the flag on) turns it into a CASCADE for ordered joints: the order of
    `goal` is the priority order and each joint starts cascade_s after the previous one, so the
    order is kept while the moves overlap in time. Flag off ignores it (legacy sequence).

    Falls back to the sequential path if any joint reads de-energized (<= 0 us) or has no
    limits in cfg["motion"]["joints"]: a jump from 0 us is what the legacy path avoids too.
    """
    ch = {j: cfg["joints"][j]["channel"] for j in goal}
    motion = cfg.get("motion", {})
    if goal and motion.get("simultaneous", False):
        samples = _plan_synchronized(m, cfg, goal, ch, cascade_s)
        if samples is not None:
            _run_synchronized(m, cfg, ch, samples)
            return
    for j, us in goal.items():
        m.set_us(ch[j], us); m.wait()


def _read_start(m, ch):
    """Current pulse per channel, or None if any reading fails or is not energized."""
    try:
        start = {ch[j]: m.get_us(ch[j]) for j in ch}
    except Exception:
        return None
    return start if all(us is not None and us > 0 for us in start.values()) else None


def _plan_synchronized(m, cfg, goal, ch, cascade_s=0.0):
    """Plans the trajectory BEFORE any servo moves; None (with a log line) means go sequential.

    Planning first means a bad config or a de-energized servo is caught while the arm is still,
    never half way through a move.
    """
    motion = cfg["motion"]
    start = _read_start(m, ch)
    if start is None:
        print("  [aviso] motion.simultaneous: un servo sin energia o sin lectura, voy secuencial")
        return None
    try:
        limits = {ch[j]: JointLimits(**motion["joints"][j]) for j in goal}
        samples = plan_move(
            start,
            {ch[j]: us for j, us in goal.items()},
            limits,
            profile=motion.get("profile", "trapezoid"),
            servo_period_s=motion["servo_period_s"],
            delays={ch[j]: i * cascade_s for i, j in enumerate(goal)} if cascade_s > 0 else None,
        )
        return drop_subresolution_steps(samples, motion.get("min_step_us", 0.0))
    except (KeyError, TypeError, ValueError) as e:
        print(f"  [aviso] motion.simultaneous: config invalida ({e!r}), voy secuencial")
        return None


def _run_synchronized(m, cfg, ch, samples):
    # The Maestro's own speed/acceleration caps (cfg speed/acceleration) would lag behind the
    # streamed targets and distort the profile, so they are lifted while it plays.
    for c in ch.values():
        m.set_speed(c, 0)
        m.set_acceleration(c, 0)
    try:
        m.run_trajectory(samples)
        m.wait()
        # why: with speed 0 the Maestro reports "arrived" as soon as the last target is sent, but the
        # real servos still need a moment; the next step (lowering, closing the gripper) must not
        # start while the arm is still settling.
        time.sleep(cfg["motion"].get("settle_s", 0.0))
    finally:
        for c in ch.values():
            m.set_speed(c, cfg["speed"])
            m.set_acceleration(c, cfg["acceleration"])


def _stagger_s(cfg):
    """Delay between consecutive joints of a cascade (0 disables the overlap)."""
    return cfg.get("motion", {}).get("stagger_s", 0.0)


def rest_pose(cfg):
    """Returns the folded rest pose (`poses.reposo`) as a {joint: pulse} dict."""
    return cfg["poses"]["reposo"]


def at_rest(m, cfg, tol_us=None):
    """Checks whether hombro, codo, muneca and base read the rest pose within tolerance.

    Unlike is_parked it ignores the energized/moving state. Any missing reading or
    exception counts as "not at rest".

    Args:
        m: Maestro-like object exposing get_us(channel).
        cfg: Parsed arm.yaml.
        tol_us: Allowed error in microseconds; defaults to cfg["park_tolerance_us"] (30).

    Returns:
        True only if every checked joint is within tolerance of the rest pose.
    """
    if tol_us is None:
        tol_us = cfg.get("park_tolerance_us", 30)
    rest = rest_pose(cfg)
    try:
        for j in (*ARM, "base"):
            current = m.get_us(cfg["joints"][j]["channel"])
            if current is None or abs(current - rest[j]) > tol_us:
                return False
        return True
    except Exception:
        return False


def unfold_rest(m, cfg):
    """Leaves the rest pose for the travel pose: muneca, codo, hombro, in that order.

    With the shoulder forward and the elbow still folded the gripper would drop onto the
    cubes in the zone, so the wrist and elbow open first and the shoulder comes last.
    """
    order = ("muneca", "codo", "hombro")
    move_joints(m, cfg, {j: cfg["travel"][j] for j in order}, _stagger_s(cfg))


def go_rest(m, cfg):
    """Parks the arm in the rest pose; does nothing if it is already there.

    Goes up to travel and turns the base there, then folds hombro, codo, muneca and
    finally giro. hombro uses set_us directly: lower_shoulder is meant for descents and
    the rest hombro is higher than the travel one.
    """
    if at_rest(m, cfg):
        return
    rest = rest_pose(cfg)
    move_via_top(m, cfg, {"base": rest["base"]}, precise_base=False)
    fold = {j: rest[j] for j in (*ARM, "giro")}
    move_joints(m, cfg, fold, _stagger_s(cfg))


def push(m, cfg, start, end, direction):
    """Empuja cubos: baja la pinza CERRADA en `start` y la desliza hasta `end` sin subir.

    direction: dirección del empuje (grados). Los dedos cierran a lo largo de ella, así la pinza
    cerrada presenta su cara ancha al cubo. Avanza de a push_step_cm, todo el brazo a la vez.
    """
    g = cfg["gripper"]
    ch = {j: cfg["joints"][j]["channel"] for j in cfg["joints"]}
    lift = cfg["push_lift_us"]
    # cerrada DEL TODO: con "closed" (1700) las puntas quedan a ~1,5 cm y el dedo de adelante cae sobre el cubo
    m.set_us(g["channel"], g.get("push_closed", g["closed"])); m.wait()
    high = pulses_at(cfg, *start, level="approach", grasp_dir=direction)
    move_via_top(m, cfg, high)
    low = pulses_at(cfg, *start, level="grip", grasp_dir=direction)
    lower_shoulder(m, cfg, low["hombro"] + lift, pose=low)
    dist = hypot(end[0] - start[0], end[1] - start[1])
    steps = max(1, int(dist / cfg["push_step_cm"]))
    # Juego de la base (~7°): se llegó al inicio subiendo el pulso. Si el empuje necesita BAJAR el
    # pulso, los primeros backlash_us solo recorren la holgura y el cubo no se mueve: se compensa.
    b0 = low["base"]
    b_end = pulses_at(cfg, *end, level="grip", grasp_dir=direction)["base"]
    slack = -cfg["joints"]["base"]["backlash_us"] if b_end < b0 else 0.0
    for i in range(1, steps + 1):
        t = i / steps
        x, y = start[0] + t * (end[0] - start[0]), start[1] + t * (end[1] - start[1])
        p = pulses_at(cfg, x, y, level="grip", grasp_dir=direction)
        p["hombro"] += lift
        p["base"] += slack
        for j in ("base", "giro", "codo", "muneca", "hombro"):
            m.set_us(ch[j], p[j])
        m.wait()
    for j, us in cfg["travel"].items():          # subir en vertical antes de cualquier giro
        m.set_us(ch[j], us); m.wait()


SPEED_UNIT_US_PER_S = 25.0   # Maestro speed unit: 0.25 us every 10 ms


def lower_shoulder(m, cfg, us, pose=None):
    """Mueve el hombro; si baja, lo hace lento para que el brazo estirado no caiga contra la mesa.

    pose: pulsos de agarre ({codo, muneca, ...}). Si se da, codo y muñeca llegan a ella en la misma bajada
    lenta (cada servo con la velocidad justa para terminar junto con el hombro): la punta baja casi en
    vertical desde la pose de aproximación, que está corrida hacia la base (reach.approach_shift_cm).
    """
    joints = cfg["joints"]
    ch = joints["hombro"]["channel"]
    others = {j: pose[j] for j in ("codo", "muneca")} if pose else {}
    drop_us = m.get_us(ch) - us
    if drop_us > 0:
        m.set_speed(ch, cfg["descent_speed"])
        seconds = drop_us / (cfg["descent_speed"] * SPEED_UNIT_US_PER_S)
        for j, goal in others.items():
            c = joints[j]["channel"]
            m.set_speed(c, max(1, round(abs(goal - m.get_us(c)) / seconds / SPEED_UNIT_US_PER_S)))
    for j, goal in others.items():
        m.set_us(joints[j]["channel"], goal)
    m.set_us(ch, us); m.wait(timeout=cfg["descent_timeout_s"])
    for j in ("hombro", *others):
        m.set_speed(joints[j]["channel"], cfg["speed"])


def set_base(m, cfg, us):
    """Mueve la base llegando siempre desde abajo, para que el juego quede igual."""
    ch = cfg["joints"]["base"]["channel"]
    m.set_us(ch, us - cfg["joints"]["base"]["backlash_us"])
    m.wait()
    m.set_us(ch, us)
    m.wait()


def is_energized(m, cfg):
    """Comprueba que todos los canales en arm.yaml (articulaciones y pinza) tengan pulsos (> 0 us).

    Devuelve False si algún servo lee 0 us (desenergizado tras encendido) o si la lectura falla.
    """
    try:
        channels = [j["channel"] for j in cfg.get("joints", {}).values()]
        if "gripper" in cfg and "channel" in cfg["gripper"]:
            channels.append(cfg["gripper"]["channel"])
        if not channels:
            return False
        for ch in channels:
            us = m.get_us(ch)
            if us is None or us <= 0:
                return False
        return True
    except Exception:
        return False


def is_parked(m, cfg, tol_us=None):
    """Comprueba que el brazo esté energizado, quieto y en la pose de reposo ('reposo').

    Requisitos:
    1. is_energized(m, cfg) es True.
    2. not m.is_moving().
    3. Pulsos actuales de hombro, codo y muñeca coinciden con cfg['poses']['reposo'] dentro de ±tol_us.
    4. Pulso actual de base coincide con cfg['poses']['reposo']['base'] dentro de ±tol_us.
    """
    if tol_us is None:
        tol_us = cfg.get("park_tolerance_us", 30)

    try:
        if not is_energized(m, cfg):
            return False
        if m.is_moving():
            return False
        return at_rest(m, cfg, tol_us)
    except Exception:
        return False


def ensure_parked(m, cfg):
    """Garantiza que el brazo esté en la pose de reposo ('reposo').

    - Si is_energized() es False: no mueve nada (evita tirones bruscos) y devuelve False.
    - Si ya está estacionado (is_parked() == True): devuelve True sin mover nada.
    - Si está energizado pero fuera de lugar: ejecuta go_rest, espera estabilización
      y retorna is_parked().
    """
    if not is_energized(m, cfg):
        return False

    if is_parked(m, cfg):
        return True

    try:
        go_rest(m, cfg)
        settle_s = cfg.get("park_settle_s", 0.0)
        if settle_s > 0:
            time.sleep(settle_s)
        return is_parked(m, cfg)
    except Exception:
        return False


def energize_to_park(m, cfg):
    """Energiza suavemente el brazo desde 0 us llevándolo a la pose de reposo ('reposo')."""
    try:
        rest = rest_pose(cfg)
        for j in (*ARM, "base", "giro"):
            m.set_us(cfg["joints"][j]["channel"], rest[j])
            m.wait()
        if "gripper" in cfg and "channel" in cfg["gripper"]:
            m.set_us(cfg["gripper"]["channel"], cfg["gripper"]["open"])
            m.wait()
        settle_s = cfg.get("park_settle_s", 0.0)
        if settle_s > 0:
            time.sleep(settle_s)
        return is_parked(m, cfg)
    except Exception:
        return False
