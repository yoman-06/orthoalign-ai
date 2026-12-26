"""Cinématique inverse et gardes du firmware OA6-P09, portées en Python.

Le firmware reste la seule autorité de commande : ce module sert à prévisualiser
et à valider les trajectoires avant l'envoi, sans ouvrir de port. Les constantes
de géométrie et les valeurs NVS de référence sont celles de ``Geometrie.h`` et
``Path.h`` du firmware OA6-P09 fourni dans OrthoAlign_GPU.zip. Aucune valeur NVS
n'est écrite ni remplacée ici.

Unités : millimètres et degrés en entrée/sortie de ce module, comme dans le
firmware. Les messages ROS2 convertissent en mètres et radians.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Dict, Iterable, List, Optional, Sequence, Tuple

RAD = math.pi / 180.0
A = 12.0
L = 121.027
RP = 60.0
RB = 72.0
B = 9.0
H = 10.0
D0 = -60.0
STEPS = 100

AMP_PLUS = (11.3, 18.4, 23.6, 17.1, 11.3, 8.1)
AMP_MOINS = (8.2, 18.4, 17.6, 17.1, 7.9, 8.1)
CAPS = (7.0, 10.0, 10.0, 8.2, 3.3, 3.3)

# Valeurs lues dans la NVS du firmware de référence. Elles servent uniquement à
# la prévisualisation des impulsions ; le firmware relit sa propre NVS.
REFERENCE_NVS = (
    (1021, 1573, 2124, 1757, -1),
    (1100, 1646, 2192, 1464, 1),
    (962, 1506, 2051, 1688, -1),
    (1123, 1658, 2192, 1480, 1),
    (1001, 1550, 2100, 1734, -1),
    (1001, 1575, 2148, 1384, 1),
)
PWM_MIN_US = 550.0
PWM_MAX_US = 2450.0
PERIODE_US = 20000.0


class KinematicsError(ValueError):
    """Pose hors enveloppe ou cinématique impossible."""


@dataclass
class IKResult:
    delta_deg: List[float]
    lengths_mm: List[float]
    clearances_mm: List[float]
    kappa: float
    reason: str = ""
    ok: bool = True

    @property
    def servo_preview_deg(self) -> List[float]:
        """Angle absolu prévisualisé des six palonniers (NVS de référence)."""
        result = []
        for i in range(6):
            u45, u90, u135, home, sens = REFERENCE_NVS[i]
            result.append(_angle_for_us((u45, u90, u135), home) + sens * self.delta_deg[i])
        return result


def _v_add(a: Sequence[float], b: Sequence[float]) -> Tuple[float, float, float]:
    return a[0] + b[0], a[1] + b[1], a[2] + b[2]


def _v_sub(a: Sequence[float], b: Sequence[float]) -> Tuple[float, float, float]:
    return a[0] - b[0], a[1] - b[1], a[2] - b[2]


def _v_mul(a: Sequence[float], k: float) -> Tuple[float, float, float]:
    return a[0] * k, a[1] * k, a[2] * k


def _dot(a: Sequence[float], b: Sequence[float]) -> float:
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _cross(a: Sequence[float], b: Sequence[float]) -> Tuple[float, float, float]:
    return (a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0])


def _hypot(x: float, y: float) -> float:
    return math.hypot(x, y)


def _anchors(i: int) -> Dict[str, Tuple[float, float, float]]:
    m = 1 if i % 2 == 0 else -1
    centres = (150.0, 270.0, 30.0)
    milieu = centres[i // 2]
    t = (milieu - m * 15.0) * RAD
    f = (milieu - m * 45.0) * RAD
    rayon = (0.0, math.cos(t), math.sin(t))
    arbre = (0.0, -m * math.sin(t), m * math.cos(t))
    base = _v_add(_v_mul(rayon, RB), _v_mul(arbre, B))
    return {
        "base": base,
        "u": (1.0, 0.0, 0.0),
        "v": _v_mul(rayon, -1.0),
        "p": (-H, RP * math.cos(f), RP * math.sin(f)),
    }


def _rotation(v: Sequence[float], pose: Sequence[float]) -> Tuple[float, float, float]:
    """Même rotation que ``geo::rotation`` (signes du firmware)."""
    r = -pose[3] * RAD
    p = -pose[4] * RAD
    w = pose[5] * RAD
    a = (v[0], math.cos(r) * v[1] - math.sin(r) * v[2],
         math.sin(r) * v[1] + math.cos(r) * v[2])
    b = (math.cos(p) * a[0] + math.sin(p) * a[2], a[1],
         -math.sin(p) * a[0] + math.cos(p) * a[2])
    return (math.cos(w) * b[0] - math.sin(w) * b[1],
            math.sin(w) * b[0] + math.cos(w) * b[1], b[2])


def height() -> float:
    j = _anchors(0)
    p = _v_sub(j["p"], _v_add(j["base"], _v_mul(j["v"], A * math.sin(D0 * RAD))))
    return H + A * math.cos(D0 * RAD) + math.sqrt(
        max(0.0, L * L - p[1] * p[1] - p[2] * p[2]))


def _condition(jacobian: Sequence[Sequence[float]]) -> float:
    """Norme de Frobenius majorant kappa_2, comme dans le firmware."""
    g = [[0.0] * 12 for _ in range(6)]
    n = 0.0
    for i in range(6):
        for k in range(6):
            g[i][k] = jacobian[i][k]
            n += jacobian[i][k] * jacobian[i][k]
        g[i][i + 6] = 1.0
    for c in range(6):
        pivot = max(range(c, 6), key=lambda row: abs(g[row][c]))
        if abs(g[pivot][c]) < 1e-10:
            return float("inf")
        if pivot != c:
            g[c], g[pivot] = g[pivot], g[c]
        div = g[c][c]
        g[c] = [item / div for item in g[c]]
        for r in range(6):
            if r == c:
                continue
            f = g[r][c]
            if f:
                g[r] = [row_k - f * col_k for row_k, col_k in zip(g[r], g[c])]
    inv_sum = 0.0
    for row in g:
        for k in range(6, 12):
            inv_sum += row[k] * row[k]
    return math.sqrt(max(0.0, n * inv_sum))


def ik(pose: Sequence[float]) -> IKResult:
    if len(pose) != 6:
        raise KinematicsError("pose 6D attendue")
    p = tuple(float(value) for value in pose[:6])
    if any(not math.isfinite(value) for value in p):
        return IKResult([0.0] * 6, [0.0] * 6, [0.0] * 6, float("inf"), "pose non finie", False)
    tr = (height() - p[0], -p[1], p[2])
    jacobian: List[List[float]] = []
    delta: List[float] = []
    lengths: List[float] = []
    clearances: List[float] = []
    for i in range(6):
        leg = _anchors(i)
        arm = _rotation(leg["p"], p)
        point = _v_add(tr, arm)
        d = _v_sub(point, leg["base"])
        f = _dot(d, leg["v"])
        e = d[0]
        ratio = (_dot(d, d) + A * A - L * L) / (2.0 * A * _hypot(e, f))
        if not math.isfinite(ratio) or abs(ratio) > 0.985:
            return IKResult([0.0] * 6, [0.0] * 6, [0.0] * 6, float("inf"),
                            "portee ou point mort", False)
        alpha = math.atan2(f, e) - math.acos(max(-1.0, min(1.0, ratio)))
        delta.append(math.atan2(math.sin(alpha - D0 * RAD), math.cos(alpha - D0 * RAD)) / RAD)
        ball = _v_add(leg["base"], _v_add(_v_mul(leg["u"], math.cos(alpha) * A),
                                         _v_mul(leg["v"], math.sin(alpha) * A)))
        clearances.append(90.5 - 6.5 - _hypot(ball[1], ball[2]))
        rod = _v_sub(point, ball)
        length = math.sqrt(_dot(rod, rod))
        lengths.append(length)
        if abs(length - L) > 1e-6:
            return IKResult([0.0] * 6, [0.0] * 6, [0.0] * 6, float("inf"),
                            "fermeture bielle", False)
        n = _v_mul(rod, 1.0 / L)
        moment = _v_mul(_cross(arm, n), 1.0 / RP)
        jacobian.append([n[0], n[1], n[2], moment[0], moment[1], moment[2]])
    kappa = _condition(jacobian)
    if not (kappa <= 40.0):
        return IKResult(delta, lengths, clearances, kappa, "conditionnement du plateau", False)
    return IKResult(delta, lengths, clearances, kappa, "", True)


def clearance(pose: Sequence[float]) -> float:
    x, y, z, roll, pitch, yaw = (float(v) for v in pose)
    tilt = abs(pitch) + abs(yaw)
    lateral = abs(z) + 1.8 * abs(pitch) + 0.21 * abs(roll)
    return 5.0 + x - 0.24 * tilt - 0.91 * lateral


def _angle_for_us(nvs: Sequence[int], us: float) -> float:
    u45, u90, u135 = nvs[0], nvs[1], nvs[2]
    return 90.0 + 45.0 * (us - u90) / ((u90 - u45) if us <= u90 else (u135 - u90))


def _us_for_angle(nvs: Sequence[int], angle_deg: float) -> float:
    u45, u90, u135 = nvs[0], nvs[1], nvs[2]
    return u90 + (angle_deg - 90.0) * ((u90 - u45) if angle_deg <= 90.0 else (u135 - u90)) / 45.0


def preview_pwm(pose: Sequence[float]) -> Dict[str, object]:
    """Prévisualise les impulsions depuis la NVS de référence, sans écriture."""
    result = ik(pose)
    errors = _encode_errors(pose)
    if errors:
        raise KinematicsError(errors)
    if not result.ok:
        raise KinematicsError(result.reason)
    us: List[float] = []
    ticks: List[int] = []
    angles: List[float] = []
    for i in range(6):
        nvs = REFERENCE_NVS[i]
        theta = _angle_for_us(nvs[:3], nvs[3]) + nvs[4] * result.delta_deg[i]
        u = _us_for_angle(nvs[:3], theta)
        if not (PWM_MIN_US <= u <= PWM_MAX_US):
            raise KinematicsError("garde PWM 550..2450 us")
        tick = int(round(u * 4096.0 / PERIODE_US))
        quantized = tick * PERIODE_US / 4096.0
        if not (PWM_MIN_US <= quantized <= PWM_MAX_US):
            raise KinematicsError("garde de quantification PWM")
        us.append(u)
        ticks.append(tick)
        angles.append(theta)
    return {
        "delta_deg": result.delta_deg,
        "servo_angles_deg": angles,
        "ticks": ticks,
        "us": us,
        "kappa": result.kappa,
        "clearance_mm": clearance(pose),
        "source": "previsualisation NVS de reference (non envoyee)",
    }


def _encode_errors(pose: Sequence[float]) -> Optional[str]:
    """Reproduit ``oa::encode`` pas à pas, sans écrire aucune NVS."""
    p = tuple(float(value) for value in pose[:6])
    if len(p) != 6 or any(not math.isfinite(value) for value in p):
        return "LIMIT"
    for i, value in enumerate(p):
        if abs(value) > CAPS[i] or value > AMP_PLUS[i] or value < -AMP_MOINS[i]:
            return "LIMIT"
    if p[0] < -2.0 or clearance(p) < 2.0:
        return "GAP"
    if p[0] < 0.0 and (abs(p[1]) > .65 or abs(p[2]) > .4 or abs(p[3]) > .01
                       or abs(p[4]) > .18 or abs(p[5]) > .4):
        return "AXIAL"
    result = ik(p)
    if not result.ok:
        return result.reason or "IK"
    for i in range(6):
        nvs = REFERENCE_NVS[i]
        theta = _angle_for_us(nvs[:3], nvs[3]) + nvs[4] * result.delta_deg[i]
        u = _us_for_angle(nvs[:3], theta)
        if not math.isfinite(u) or not (PWM_MIN_US <= u <= PWM_MAX_US):
            return "PWM_CAL_QUANT"
        tick = int(round(u * 4096.0 / PERIODE_US))
        quantized = tick * PERIODE_US / 4096.0
        if not (PWM_MIN_US <= quantized <= PWM_MAX_US):
            return "PWM_CAL_QUANT"
    return None


def encode_error(pose: Sequence[float]) -> Optional[str]:
    return _encode_errors(pose)


def valid_pose(pose: Sequence[float]) -> bool:
    """Enveloppe OA6-P09 (limites articulaires, jeu et cinématique)."""
    return encode_error(pose) is None


def interpolate(a: Sequence[float], b: Sequence[float], step: int,
                steps: int = STEPS) -> Tuple[float, ...]:
    t = step / float(steps)
    t = t * t * t * (10.0 + t * (-15.0 + 6.0 * t))
    return tuple(float(a[i]) + (float(b[i]) - float(a[i])) * t for i in range(6))


def check_path(start: Sequence[float], end: Sequence[float],
               steps: int = STEPS) -> Tuple[bool, str]:
    """Rejoue la rampe du firmware, IK et gardes PWM comprises."""
    last: Optional[List[int]] = None
    for k in range(steps + 1):
        pose = interpolate(start, end, k, steps)
        error = encode_error(pose)
        if error:
            return False, error
        preview = preview_pwm(pose)
        ticks = [int(value) for value in preview["ticks"]]
        if last is not None and any(abs(ticks[j] - last[j]) > 10 for j in range(6)):
            return False, "STEP"
        last = ticks
    return True, ""


def scaled_pose(pose: Sequence[float], percent: float) -> Tuple[float, ...]:
    value = max(0.0, min(100.0, float(percent))) / 100.0
    return tuple(round(float(component) * value, 4) for component in pose[:6])


def validate_test_poses(percent: float, tests: Iterable[Sequence[float]]) -> Tuple[bool, str]:
    for test in tests:
        scaled = scaled_pose(test, percent)
        error = encode_error(scaled)
        if error:
            return False, error
        ok, reason = check_path((0.0,) * 6, scaled)
        if not ok:
            return False, reason
        ok, reason = check_path(scaled, (0.0,) * 6)
        if not ok:
            return False, reason
    return True, ""


def near_home(q: Sequence[float]) -> bool:
    """Même garde que nearQ et ERR GAP du firmware avant approche S7."""
    limits = (0.4, 0.35, 0.3, 0.45, 0.15, 0.15)
    return len(q) == 6 and q[0] >= 0 and all(abs(v) <= m for v, m in zip(q, limits))


def validate_trajectory(pose: Sequence[float], percent: float,
                        alignment: Sequence[float] = (0.0,) * 6) -> Dict[str, object]:
    """Valide le trajet inverse et la correction optionnelle depuis et vers HOME."""
    target = scaled_pose(pose, percent)
    axial = (target[0], 0.0, 0.0, 0.0, 0.0, 0.0)
    home = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    stages = [
        ("HOME", home),
        ("AXIAL", axial),
        ("POSE", target),
        ("AXIAL", axial),
        ("HOME", home),
    ]
    errors: List[Dict[str, object]] = []
    paths = {}
    edges = [
        ("home_axial", home, axial),
        ("axial_pose", axial, target),
        ("pose_axial", target, axial),
        ("axial_home", axial, home),
    ]
    returned = [list(target), list(axial), list(home)]
    if not near_home(alignment):
        errors.append({"edge": "alignment", "reason": "hors garde HOME/S7"})
    elif tuple(alignment) != home:
        stages.append(("ALIGNMENT", tuple(alignment)))
        returned.append(list(alignment))
        edges.extend([("home_alignment", home, alignment),
                      ("alignment_home", alignment, home)])
    for name, a, b in edges:
        ok, reason = check_path(a, b)
        paths[name] = {"ok": ok, "reason": reason}
        if not ok:
            errors.append({"edge": name, "reason": reason})
    try:
        preview = preview_pwm(target)
    except KinematicsError as exc:
        preview = None
        errors.append({"edge": "target_pwm", "reason": str(exc)})
    return {
        "valid": not errors,
        "errors": errors,
        "percent": float(percent),
        "target": list(target),
        "forward": [list(home), list(axial), list(target)],
        "return": returned,
        "stages": [{"label": label, "q": list(q)} for label, q in stages],
        "paths": paths,
        "ik_preview": preview,
        "convention": "poses absolues en ordre inverse puis alignement préréglé",
    }
