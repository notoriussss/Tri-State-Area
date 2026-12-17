"""Planificación de agarre para cubos agrupados (geometría pura: sin brazo ni cámara).

Los rastrillos dejan los cubos en filas o bloques. Un cubo se puede agarrar por un EJE
(los dos dedos cierran sobre dos caras opuestas) si en ambos lados de ese eje hay lugar para
que bajen los dedos. Cada cubo tiene dos ejes: su ángulo y su ángulo + 90°.

Huella de un dedo, a lo largo del eje y medida desde el centro del cubo:
  de  apertura/2 - error   (no más adentro que la cara del cubo)
  a   apertura/2 + grosor_dedo + error
y de ancho  ancho_dedo + 2·error.  El eje está libre si ninguna huella pisa otro cubo.

Si ningún cubo tiene un eje libre (p. ej. un bloque 2x2), se planifica un EMPUJE: la pinza
cerrada se apoya en una cara libre y desliza el cubo (y los que estén en línea con él) a lo
largo de la normal de esa cara, hasta que algún cubo quede agarrable.
Ejes: X hacia la zona, Y a la izquierda; ángulos en grados.
"""
from dataclasses import dataclass, replace
from math import atan2, cos, degrees, hypot, radians, sin


@dataclass
class Cube:
    color: str
    x: float
    y: float
    angle: float     # giro del cubo visto desde arriba (una de sus normales de cara)


@dataclass
class GraspCfg:
    cube: float          # lado del cubo (cm)
    finger_thick: float  # grosor de un dedo (cm)
    finger_width: float  # ancho de un dedo (cm)
    opening: float       # apertura de la pinza al bajar (cm)
    error: float         # error de posición esperado (cm)
    push: float          # cuánto se desliza un cubo al empujarlo (cm)
    eps: float = 0.05    # tolerancia: tocarse no es chocar
    w_giro: float = 0.3  # penalización por girar mucho la pinza
    w_r: float = 0.02    # penalización por distancia al eje
    push_dir_step: float = 0.0   # además de las 4 caras, probar empujes cada estos grados (0 = solo caras)
    error_lateral: float = None  # margen a lo ANCHO de cada dedo (None = igual a error). Rozar una
                                 # esquina vecina de costado no impide el agarre; caer encima, sí
    push_gap: float = 0.0        # luz extra entre la pinza que empuja y el cubo al bajar
    behind_gap: float = 0.0      # luz mínima detrás del cubo (más lejos del brazo): ahí pega el cuerpo de
                                 # la pinza al bajar, más si baja inclinada (05-11). 0 = no se mira
    radial_min_deg: float = 0.0  # a más de radial_min_r, la dirección de cierre debe quedar al menos a estos
    radial_min_r: float = 0.0    # grados de la línea brazo-cubo (06-11: en línea, el dedo de afuera caía
                                 # sobre la cara de arriba). 0 = sin restricción
    push_far_tol: float = 0.0    # un cubo que YA estaba fuera de lugar puede quedar hasta esto más lejos al
                                 # empujar (06-11: 2 mm, menos que el ruido de la cámara, trababan la zona)
    pair_enabled: bool = False   # agarrar dos cubos pegados del mismo color de una vez
    pair_dist_max_cm: float = 2.05     # distancia máxima entre centros de un par (lado 1.9 + ruido)
    pair_radial_min_deg: float = 30.0  # como radial_min_deg pero para pares (08-12: 25 en arm.yaml; 3 de 3 pruebas a mano)
    pair_angle_tol_deg: float = 8.0    # tolerancia de ángulo de caras y de alineación (par a ras)


def blocked_behind(c, cubes, g):
    """¿Hay otro cubo justo detrás de `c` (en la línea brazo-cubo, más lejos) con menos de behind_gap de luz?"""
    if g.behind_gap <= 0:
        return False
    r = hypot(c.x, c.y)
    if r == 0:
        return False
    u = (c.x / r, c.y / r)
    for o in cubes:
        if o is c:
            continue
        dx, dy = o.x - c.x, o.y - c.y
        along = dx * u[0] + dy * u[1]            # cuánto más lejos del brazo
        across = abs(dx * u[1] - dy * u[0])      # cuánto de costado
        if 0 < along < g.cube + g.behind_gap and across < g.cube:
            return True
    return False


@dataclass
class PushPlan:
    cube: Cube
    direction: tuple     # (dx, dy) unitario
    start: tuple         # (x, y) donde baja la pinza cerrada
    end: tuple           # (x, y) hasta donde la desliza
    predicted: list      # posición esperada de todos los cubos después del empuje
    length: float = 0.0  # cuánto se desliza el cubo (cm)


def _rect(cx, cy, ang, half_u, half_v):
    """Rectángulo orientado: half_u a lo largo de `ang`, half_v perpendicular."""
    u, v = (cos(radians(ang)), sin(radians(ang))), (-sin(radians(ang)), cos(radians(ang)))
    return [(cx + su * half_u * u[0] + sv * half_v * v[0], cy + su * half_u * u[1] + sv * half_v * v[1])
            for su, sv in ((1, 1), (1, -1), (-1, -1), (-1, 1))]


def _overlap(a, b, eps):
    """Teorema del eje separador para dos rectángulos (convexos)."""
    for poly in (a, b):
        for i in range(4):
            (x1, y1), (x2, y2) = poly[i], poly[(i + 1) % 4]
            nx, ny = y1 - y2, x2 - x1
            pa = [nx * x + ny * y for x, y in a]
            pb = [nx * x + ny * y for x, y in b]
            n = hypot(nx, ny)
            if min(max(pa), max(pb)) - max(min(pa), min(pb)) <= eps * n:
                return False
    return True


def _square(c, g):
    return _rect(c.x, c.y, c.angle, g.cube / 2, g.cube / 2)


def closing_dirs(c):
    """Las dos direcciones en que pueden cerrar los dedos sobre caras opuestas."""
    return [c.angle, c.angle + 90.0]


def _fingers(c, direction, g, extra=0.0):
    inner = max(g.cube / 2, g.opening / 2 - g.error)
    outer = g.opening / 2 + g.finger_thick + g.error + extra
    lat = g.error if g.error_lateral is None else g.error_lateral
    mid, half_u, half_v = (inner + outer) / 2, (outer - inner) / 2, g.finger_width / 2 + lat + extra
    u = (cos(radians(direction)), sin(radians(direction)))
    return [_rect(c.x + s * mid * u[0], c.y + s * mid * u[1], direction, half_u, half_v) for s in (1, -1)]


def finger_boxes(c, direction, g):
    """Las 2 huellas de los dedos (rectángulos en cm, con el margen de error) para auditar."""
    return _fingers(c, direction, g)


def _pinch_box(c, direction, g):
    """Lo que quedaría entre los dedos al cerrar (a lo ancho, con el mismo margen que los dedos)."""
    lat = g.error if g.error_lateral is None else g.error_lateral
    return _rect(c.x, c.y, direction, g.opening / 2 + g.finger_thick, g.finger_width / 2 + lat)


def axis_is_free(c, others, direction, g, extra=0.0):
    """Libre si ningún dedo cae sobre otro cubo y si entre los dedos no puede quedar atrapado
    un cubo de OTRO color (uno del mismo color sí: iría a la misma caja)."""
    fingers = _fingers(c, direction, g, extra)
    if any(_overlap(f, _square(o, g), g.eps) for f in fingers for o in others if o is not c):
        return False
    pinch = _pinch_box(c, direction, g)
    touch = max(g.eps, 0.1)   # rozarse 1 mm no es atraparlo
    return not any(o.color != c.color and _overlap(pinch, _square(o, g), touch) for o in others if o is not c)


def radial_ok(c, direction, g, min_deg=None):
    """¿Se puede cerrar en `direction`? Lejos del eje, no en línea con el brazo (ver radial_min_deg).

    min_deg: ángulo mínimo con la línea del brazo; por defecto g.radial_min_deg (los pares usan el suyo).
    """
    limit = g.radial_min_deg if min_deg is None else min_deg
    if limit <= 0 or hypot(c.x, c.y) <= g.radial_min_r:
        return True
    return 90.0 - abs(relative_giro(c, direction)) >= limit


def axis_clearance(c, others, direction, g, cap=2.0):
    """Holgura extra (cm) que queda alrededor de los dedos; -1 si el eje no está libre
    (o si cerrar en esa dirección queda demasiado en línea con el brazo)."""
    if not radial_ok(c, direction, g) or not axis_is_free(c, others, direction, g):
        return -1.0
    lo, hi = 0.0, cap
    for _ in range(12):
        mid = (lo + hi) / 2
        lo, hi = (mid, hi) if axis_is_free(c, others, direction, g, mid) else (lo, mid)
    return lo


def relative_giro(c, direction):
    """Giro de pinza (grados, en [-90, 90)) para cerrar en `direction`, ya restada la base."""
    base = degrees(atan2(c.y, c.x))
    return (direction - 90.0 - base + 90.0) % 180.0 - 90.0


def choose_grasp(cubes, g, reachable):
    """El agarre más conveniente: (cubo, dirección de cierre) o None si no hay ninguno."""
    best, best_score = None, None
    for c in cubes:
        if not reachable(c) or blocked_behind(c, cubes, g):
            continue
        for d in closing_dirs(c):
            clear = axis_clearance(c, cubes, d, g)
            if clear < 0:
                continue
            score = clear - g.w_giro * abs(relative_giro(c, d)) / 90.0 - g.w_r * hypot(c.x, c.y)
            if best_score is None or score > best_score:
                best, best_score = (c, d), score
    return best


def push_dirs(c, g):
    """Direcciones (grados) en que se prueba empujar un cubo: sus 4 caras y, si push_dir_step > 0,
    cualquier ángulo cada push_dir_step (el cubo se desliza y gira algo; después se vuelve a mirar)."""
    dirs = [c.angle + 90.0 * k for k in range(4)]
    if g.push_dir_step > 0:
        dirs += [k * g.push_dir_step for k in range(int(round(360 / g.push_dir_step)))]
    return dirs


def _slide(cubes, first, n, g):
    """Cubos que se mueven si se empuja `first` en la dirección n (los que están en línea)."""
    moved, frontier = {id(first)}, [first]
    while frontier:
        c = frontier.pop()
        swept = _rect(c.x + n[0] * g.push / 2, c.y + n[1] * g.push / 2,
                      degrees(atan2(n[1], n[0])), g.cube / 2 + g.push / 2, g.cube / 2)
        for o in cubes:
            if id(o) not in moved and _overlap(swept, _square(o, g), g.eps):
                moved.add(id(o)); frontier.append(o)
    return [replace(o, x=o.x + n[0] * g.push, y=o.y + n[1] * g.push) if id(o) in moved else o for o in cubes], len(moved)


def _further_out(p, o, g, r_band):
    """¿Dejó el empuje al cubo `o` (ya fuera de la banda) más lejos de ella en `p`? (tolerancia push_far_tol)"""
    r_new, r_old = hypot(p.x, p.y), hypot(o.x, o.y)
    if r_band is None:
        return r_new > r_old + g.push_far_tol
    out = lambda r: max(r_band[0] - r, r - r_band[1], 0.0)  # noqa: E731  cm fuera de la banda
    return out(r_new) > out(r_old) + g.push_far_tol


def plan_push(cubes, g, reachable, point_ok=None, cube_ok=None, stay_ok=None, r_band=None):
    """Si nada es agarrable, el empuje más simple que deja algún cubo agarrable (o None).

    reachable(cubo): si el cubo es candidato (para empujar y para agarrar después).
    point_ok(cubo):  si una posición está al alcance del brazo (dónde baja el empujador y dónde
                     quedan los cubos empujados). Por defecto, igual que reachable.
    stay_ok(cubo):   dónde puede quedar, como mínimo, un cubo que ya estaba fuera de cube_ok (en la zona).
    r_band:          (r_min, r_max) de la banda válida para los cubos. Si se da, un cubo que ya estaba fuera no puede
                     quedar MÁS lejos de la banda que antes (por el borde cercano o por el lejano). Sin ella solo se
                     cuida el borde lejano (no terminar más lejos de la base).
    """
    point_ok = point_ok or reachable
    cube_ok = cube_ok or point_ok   # dónde pueden quedar los cubos empujados (más estricto que la pinza)
    stay_ok = stay_ok or (lambda p: True)
    if choose_grasp(cubes, g, reachable) is not None:
        return None
    best, best_key = None, None
    half = g.finger_thick              # pinza cerrada: dos dedos juntos, ~2 grosores
    for c in cubes:
        if not reachable(c):
            continue
        for a in push_dirs(c, g):
            n = (cos(radians(a)), sin(radians(a)))
            t = radians(a - c.angle)    # distancia del centro al borde del cubo en esa dirección
            diag = abs((a - c.angle) % 90) > 1e-6 and abs((a - c.angle) % 90 - 90) > 1e-6   # diagonal: último recurso
            back = g.cube / 2 * (abs(cos(t)) + abs(sin(t))) + half + g.error + g.push_gap
            start = (c.x - n[0] * back, c.y - n[1] * back)
            pusher = _rect(start[0], start[1], a, half + g.error, g.finger_width / 2 + g.error)
            if any(_overlap(pusher, _square(o, g), g.eps) for o in cubes):
                continue                    # no hay lugar para bajar la pinza de ese lado
            travel = g.push + g.error + g.push_gap   # primero cierra la luz, después mueve el cubo g.push
            end = (start[0] + n[0] * travel, start[1] + n[1] * travel)
            predicted, n_moved = _slide(cubes, c, n, g)
            # un cubo empujado debe quedar en lugar válido; si ya estaba fuera (perdido o al borde),
            # alcanza con que no termine MÁS LEJOS de la base que antes (± push_far_tol) ni fuera de la zona
            moved_ok = all(cube_ok(p) or (not cube_ok(o) and stay_ok(p) and not _further_out(p, o, g, r_band))
                           for p, o in zip(predicted, cubes) if p is not o)
            if not moved_ok or not point_ok(Cube("", *start, a)) or not point_ok(Cube("", *end, a)):
                continue
            if choose_grasp(predicted, g, reachable) is not None:
                key = (0, diag, n_moved, hypot(*start))              # ideal: deja algo agarrable
            else:
                key = (1, diag, -_freedom(predicted, g, reachable), hypot(*start))   # mejor esfuerzo
            if best_key is None or key < best_key:
                best, best_key = PushPlan(c, n, start, end, predicted, g.push), key
    return best


def grab_succeeded(before, after, target):
    """¿Se levantó el cubo? Solo si ahora hay UNO MENOS de su color en la zona.

    No alcanza con "ya no está en el mismo lugar": un agarre fallido puede empujar el cubo
    más allá de cualquier radio y parecer un éxito (pasó el 27-10 a 19,4 cm del eje).
    """
    count = lambda cubes: sum(1 for c in cubes if c.color == target.color)  # noqa: E731
    return count(after) < count(before)


@dataclass
class Pair:
    """Two touching same-color cubes lifted in one grasp. Duck-types as a Cube at the pair center."""
    color: str
    x: float
    y: float
    direction: float     # closing direction of the fingers (deg): across the SHORT side of the pair
    members: tuple       # the two Cube objects

    @property
    def angle(self):
        # why: lets axis_is_free/_fingers/pick treat the pair like a cube whose face normal is the closing line
        return self.direction


def _fold90(angle):
    """Angle difference folded into [-45, 45): cube faces repeat every 90 degrees."""
    return (angle + 45.0) % 90.0 - 45.0


def _is_flush_pair(a, b, g):
    d = hypot(b.x - a.x, b.y - a.y)
    if a.color != b.color or d > g.pair_dist_max_cm:
        return False
    line = degrees(atan2(b.y - a.y, b.x - a.x))
    tol = g.pair_angle_tol_deg
    # why: the line of centers must run along a face normal (flush); a staggered pair cannot be gripped
    # across its short side without the fingers landing on a corner
    return abs(_fold90(a.angle - b.angle)) <= tol and abs(_fold90(line - a.angle)) <= tol


def find_pairs(cubes, g):
    """Isolated pairs of flush, touching, same-color cubes.

    A cube touching two partners makes an ambiguous group (a row of three): the whole group is skipped,
    so no cube ever belongs to more than one pair. The fingers close across the short side (line of
    centers - 90 deg); closing across the long side (3.8 cm) never fits in the open gripper (max 3.6).
    """
    partners = {i: [j for j, b in enumerate(cubes) if j != i and _is_flush_pair(cubes[i], b, g)]
                for i in range(len(cubes))}
    pairs = []
    for i, found in partners.items():
        if len(found) != 1 or partners[found[0]] != [i] or found[0] < i:
            continue
        a, b = cubes[i], cubes[found[0]]
        line = degrees(atan2(b.y - a.y, b.x - a.x))
        closing = (line - 90.0 + 90.0) % 180.0 - 90.0   # same line either way: keep it in [-90, 90)
        pairs.append(Pair(a.color, (a.x + b.x) / 2, (a.y + b.y) / 2, closing, (a, b)))
    return pairs


def pair_axis_is_free(pair, others, g, reachable=None):
    """Can the fingers close across the pair? `others` excludes the two members.

    Same rules as one cube (fingers on no other cube, nothing trapped between them, closing not in line
    with the arm), plus nothing of the pair's own color between the fingers and, if given, `reachable`
    holds for the center and for both members.
    """
    if reachable is not None and not all(reachable(k) for k in (pair, *pair.members)):
        return False
    if not radial_ok(pair, pair.direction, g, g.pair_radial_min_deg) or not axis_is_free(pair, others, pair.direction, g):
        return False
    pinch, touch = _pinch_box(pair, pair.direction, g), max(g.eps, 0.1)
    return not any(_overlap(pinch, _square(o, g), touch) for o in others)


def pair_members_gone(before, after, pair, same_cm):
    """How many members of a lifted pair are gone (0, 1 or 2).

    A member counts as gone only if no cube of its color is left near its old position AND the color
    count dropped by that much: the first test alone is fooled by a cube pushed away by a failed grasp
    (same trap as grab_succeeded), the second alone by a cube that appeared elsewhere.
    """
    near = lambda m: any(k.color == m.color and hypot(k.x - m.x, k.y - m.y) <= same_cm  # noqa: E731
                         for k in after)
    by_position = sum(1 for m in pair.members if not near(m))
    count = lambda cubes: sum(1 for k in cubes if k.color == pair.color)  # noqa: E731
    return min(by_position, max(0, count(before) - count(after)))


def _freedom(cubes, g, reachable):
    """Qué tan 'suelto' está el grupo: suma de la mejor holgura de cada cubo (bloqueado = -1).
    Sirve para elegir un empuje cuando ninguno deja algo agarrable en la simulación: el empuje
    real no es una simulación perfecta, así que se empuja, se vuelve a mirar y se itera."""
    return sum(max(axis_clearance(c, cubes, d, g) for d in closing_dirs(c)) for c in cubes if reachable(c))
