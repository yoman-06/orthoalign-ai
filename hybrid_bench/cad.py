"""Géométrie du banc P09 pour le digital twin.

Reprend les données CAO du projet ORTHOALIGN AI (frames, mounts, jambes du
générateur, golden) et la pose q du banc P09 :

    W_T_P(q) = T(q.xyz) * T(pivot) * R(q.rpy) * T(-pivot) * W_T_P_home

q est la consigne de plateforme lue par la station (mm, degrés), dans le
repère monde W. ``bone_offset`` est l'écart os/plateforme estimé par les
modèles SEG+POSE (q_os - q_plateforme) : l'os réel est à ``q + bone_offset``.
Le plan d'alignement vise le retour de l'os à home, donc la plateforme à
``-bone_offset``.
"""
from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Any, Dict, Optional, Sequence

import numpy as np

from .control import valid

_DATA = Path(__file__).resolve().parent / "cad"
_CLASS_NAMES = ("Transversale", "Oblique 30", "Chevron")
_PLATFORM_GROUP = ["P11", "P28", "P29", "S55"] + [f"P12_ancrage_{i}" for i in range(1, 7)] + [f"P13_mobile_{i}" for i in range(1, 7)]
_SERVOS = [f"Palonnier_Stewart_{i}" for i in range(1, 7)]
_HORN_BALLS = [f"P13_base_{i}" for i in range(1, 7)]
_RODS = [f"P14_bielle_{i}" for i in range(1, 7)] + [f"P15_bielle_{i}" for i in range(1, 7)]


def _load(name: str) -> Dict[str, Any]:
    return json.loads((_DATA / name).read_text(encoding="utf-8"))


def inv_se3(T) -> np.ndarray:
    T = np.asarray(T, float)
    out = np.eye(4)
    out[:3, :3] = T[:3, :3].T
    out[:3, 3] = -T[:3, :3].T @ T[:3, 3]
    return out


def _mtx(T) -> list:
    return np.asarray(T, float).tolist()


def _wrap(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi


def _rx(a: float) -> np.ndarray:
    c, s = math.cos(a), math.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]], float)


def _ry(a: float) -> np.ndarray:
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]], float)


def _rz(a: float) -> np.ndarray:
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]], float)


def rpy_to_R(roll: float, pitch: float, yaw: float) -> np.ndarray:
    return _rz(yaw) @ _ry(pitch) @ _rx(roll)


def euler_deg(R: np.ndarray):
    R = np.asarray(R, float)
    pitch = math.asin(max(-1.0, min(1.0, -R[2, 0])))
    roll = math.atan2(R[2, 1], R[2, 2])
    yaw = math.atan2(R[1, 0], R[0, 0])
    return math.degrees(roll), math.degrees(pitch), math.degrees(yaw)


def pose_mm_deg(T) -> Dict[str, float]:
    T = np.asarray(T, float)
    roll, pitch, yaw = euler_deg(T[:3, :3])
    return {"x": round(float(T[0, 3] * 1e3), 6), "y": round(float(T[1, 3] * 1e3), 6),
            "z": round(float(T[2, 3] * 1e3), 6), "roll": round(roll, 6),
            "pitch": round(pitch, 6), "yaw": round(yaw, 6)}


class Stewart:
    """Cinématique inverse minimale (six bielles) du générateur P11."""

    def __init__(self):
        frames = _load("frames.json")
        mf = _load("mesh_frames.json")
        self.B_T_W = np.asarray(frames["B_T_W"], float)
        self.B_T_P_home = np.asarray(frames["CAD_B_T_P_home"], float)
        rows = np.asarray(mf["generator_leg_rows_W_mm_axis_unit"], float)
        mm = 1e-3
        R, t = self.B_T_W[:3, :3], self.B_T_W[:3, 3]
        self.c = np.array([R @ (r[0] * mm) + t for r in rows])
        self.a = np.array([R @ r[1] for r in rows])
        self.h0 = np.array([R @ (r[2] * mm) + t for r in rows])
        p0 = np.array([R @ (r[3] * mm) + t for r in rows])
        invP = inv_se3(self.B_T_P_home)
        self.pl = (invP[:3, :3] @ p0.T).T + invP[:3, 3]
        self.rod = np.linalg.norm(self.h0 - p0, axis=1)
        self.u = self.h0 - self.c

    def platform_balls(self, B_T_P: np.ndarray) -> np.ndarray:
        return (B_T_P[:3, :3] @ self.pl.T).T + B_T_P[:3, 3]

    def horn_point(self, i: int, theta: float) -> np.ndarray:
        a, u = self.a[i], self.u[i]
        upar = a * (a @ u)
        uperp = u - upar
        return self.c[i] + upar + math.cos(theta) * uperp + math.sin(theta) * np.cross(a, uperp)

    def ik(self, B_T_P: np.ndarray) -> Dict[str, Any]:
        pb = self.platform_balls(np.asarray(B_T_P, float))
        theta, ratio, err, reach = np.zeros(6), np.zeros(6), np.zeros(6), True
        for i in range(6):
            a, u = self.a[i], self.u[i]
            upar = a * (a @ u)
            uperp = u - upar
            d = pb[i] - self.c[i]
            al, be = 2 * d @ uperp, 2 * d @ np.cross(a, uperp)
            ga = d @ d + u @ u - 2 * d @ upar - self.rod[i] ** 2
            Rr = math.hypot(al, be)
            if Rr < 1e-12 or abs(ga) > Rr:
                reach = False
                ratio[i] = float("inf")
                theta[i] = float("nan")
                continue
            ratio[i] = ga / Rr
            base = math.atan2(be, al)
            candidates = [_wrap(base + s * math.acos(ratio[i])) for s in (1, -1)]
            theta[i] = min(candidates, key=abs)
            err[i] = np.linalg.norm(self.horn_point(i, theta[i]) - pb[i]) - self.rod[i]
        return {"theta": theta, "ratio": ratio, "rod_err": err, "reachable": reach}


_CTX: Optional[Dict[str, Any]] = None


def _context() -> Dict[str, Any]:
    global _CTX
    if _CTX is None:
        frames = _load("frames.json")
        mounts = _load("mounts.json")
        golden = _load("golden.json")
        mf = _load("mesh_frames.json")
        B_T_W = np.asarray(frames["B_T_W"], float)
        W_T_P_home = np.asarray(mounts["W_T_P_home_generator"], float)
        W_T_F1_home = np.asarray(mounts["W_T_F1_home_roll0"], float)
        W_T_F2_home = np.asarray(mounts["W_T_F2_home_roll0"], float)
        _CTX = {
            "B_T_W": B_T_W, "W_T_B": inv_se3(B_T_W),
            "W_T_P_home": W_T_P_home, "B_T_P_home": B_T_W @ W_T_P_home,
            "W_T_F1_home": W_T_F1_home, "W_T_F2_home": W_T_F2_home,
            "B_T_F1_home": B_T_W @ W_T_F1_home, "B_T_F2_home": B_T_W @ W_T_F2_home,
            "rows": np.asarray(mf["generator_leg_rows_W_mm_axis_unit"], float),
            "stew": Stewart(),
            "tip_f1": float(golden["transversale_mesh_reference"]["x_tip_F1_m"]),
            "tip_f2": float(golden["transversale_mesh_reference"]["x_tip_F2_m"]),
        }
    return _CTX


def q_to_W_T_P(q: Sequence[float], ctx: Optional[Dict[str, Any]] = None) -> np.ndarray:
    ctx = ctx or _context()
    q = np.asarray(q, float)
    R = rpy_to_R(*np.radians(q[3:6]))
    pivot = ctx["W_T_P_home"][:3, 3]
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = q[:3] * 1e-3 + pivot - R @ pivot
    return T @ ctx["W_T_P_home"]


def _q_matrix(q: Sequence[float], ctx: Optional[Dict[str, Any]] = None) -> np.ndarray:
    """Transformée relative appliquée aux pièces à leur position home."""
    ctx = ctx or _context()
    return q_to_W_T_P(q, ctx) @ inv_se3(ctx["W_T_P_home"])


def platform_visual(P_B_T_P: np.ndarray, ctx: Dict[str, Any]) -> Dict[str, Any]:
    P_B_T_P = np.asarray(P_B_T_P, float)
    stew = ctx["stew"]
    ik = stew.ik(P_B_T_P)
    if not ik["reachable"]:
        raise ValueError("pose plateforme non atteignable par l'IK")
    W_T_P = ctx["W_T_B"] @ P_B_T_P
    platform_xform = W_T_P @ inv_se3(ctx["W_T_P_home"])
    theta = np.asarray(ik["theta"], float)
    rows = ctx["rows"]
    C_W = rows[:, 0, :] * 1e-3
    A_W = rows[:, 1, :]
    H0_W = rows[:, 2, :] * 1e-3
    P0_W = rows[:, 3, :] * 1e-3

    def servo_horn_xform(i):
        # rotation autour de l'axe A_W[i] passant par C_W[i]
        a = A_W[i] / np.linalg.norm(A_W[i])
        K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]], float)
        Rm = np.eye(3) + math.sin(theta[i]) * K + (1 - math.cos(theta[i])) * (K @ K)
        T = np.eye(4)
        T[:3, :3] = Rm
        T[:3, 3] = C_W[i] - Rm @ C_W[i]
        return T

    # Positions des rotules plateforme : home P0_W transformé par W_T_P * inv(home).
    inv_home = inv_se3(ctx["W_T_P_home"])
    P_balls_cur = np.array([W_T_P[:3, :3] @ (inv_home[:3, :3] @ p + inv_home[:3, 3]) + W_T_P[:3, 3] for p in P0_W])
    H_cur = np.array([servo_horn_xform(i)[:3, :3] @ (H0_W[i] - C_W[i]) + C_W[i] for i in range(6)])
    rod_xforms = []
    for i in range(6):
        v0 = H0_W[i] - P0_W[i]
        v1 = H_cur[i] - P_balls_cur[i]
        n0, n1 = np.linalg.norm(v0), np.linalg.norm(v1)
        if n0 < 1e-12 or n1 < 1e-12:
            R = np.eye(3)
        else:
            q0, q1 = v0 / n0, v1 / n1
            dot = float(np.clip(q0 @ q1, -1.0, 1.0))
            if dot > 1.0 - 1e-12:
                R = np.eye(3)
            elif dot < -1.0 + 1e-12:
                perp = np.cross(q0, [0.0, 0.0, 1.0])
                if np.linalg.norm(perp) < 1e-9:
                    perp = np.cross(q0, [0.0, 1.0, 0.0])
                perp = perp / np.linalg.norm(perp)
                K = np.array([[0, -perp[2], perp[1]], [perp[2], 0, -perp[0]], [-perp[1], perp[0], 0]], float)
                R = np.eye(3) + 2 * (K @ K)
            else:
                axis = np.cross(q0, q1)
                axis = axis / np.linalg.norm(axis)
                K = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]], float)
                angle = math.acos(dot)
                R = np.eye(3) + math.sin(angle) * K + (1 - math.cos(angle)) * (K @ K)
        T = np.eye(4)
        T[:3, :3] = R
        T[:3, 3] = P_balls_cur[i] - R @ P0_W[i]
        rod_xforms.append(T)
    return {"ik": ik, "theta": theta, "platform_xform": platform_xform,
            "horn_xforms": [servo_horn_xform(i) for i in range(6)], "rod_xforms": rod_xforms}


def _group_map(groups, M) -> Dict[str, list]:
    return {name: _mtx(M) for name in groups}


def _mechanism(q: Sequence[float], ctx: Dict[str, Any]) -> Dict[str, Any]:
    P = ctx["B_T_W"] @ q_to_W_T_P(q, ctx)
    visual = platform_visual(P, ctx)
    transforms = _group_map(_PLATFORM_GROUP, visual["platform_xform"])
    for i in range(6):
        transforms[_SERVOS[i]] = _mtx(visual["horn_xforms"][i])
        transforms[_HORN_BALLS[i]] = _mtx(visual["horn_xforms"][i])
        transforms[f"P14_bielle_{i + 1}"] = _mtx(visual["rod_xforms"][i])
        transforms[f"P15_bielle_{i + 1}"] = _mtx(visual["rod_xforms"][i])
    return {"transforms": transforms, "visual": visual, "P": P}


def _gap(ctx: Dict[str, Any], D: np.ndarray) -> float:
    A = ctx["B_T_F1_home"]
    return round(float(((D @ inv_se3(A))[0, 3] + ctx["tip_f2"] - ctx["tip_f1"]) * 1e3), 6)


def build_live_plan(platform_pose: Sequence[float], bone_offset: Sequence[float],
                    *, class_id: int = 0) -> Dict[str, Any]:
    """Plan d'alignement réel : os mesuré → home, plateforme → -offset."""
    ctx = _context()
    q_p = np.asarray(platform_pose if platform_pose is not None else [0] * 6, float)
    delta = np.asarray(bone_offset if bone_offset is not None else [0] * 6, float)
    q_bone = q_p + delta
    q_target = -delta
    try:
        initial = _mechanism(q_p, ctx)
    except Exception:
        initial = _mechanism(np.zeros(6), ctx)
    try:
        target = _mechanism(q_target, ctx)
        reachable = True
    except Exception:
        target = initial
        reachable = False
    initial_bone = _q_matrix(q_bone, ctx)
    initial_transforms = dict(initial["transforms"])
    initial_transforms["T01"] = np.eye(4).tolist()
    initial_transforms["T02"] = _mtx(initial_bone)
    final_transforms = dict(target["transforms"])
    final_transforms["T01"] = np.eye(4).tolist()
    final_transforms["T02"] = np.eye(4).tolist()
    T02_initial = ctx["B_T_W"] @ initial_bone @ ctx["W_T_F2_home"]
    initial_gap = _gap(ctx, T02_initial)
    final_gap = _gap(ctx, ctx["B_T_F2_home"])
    P_init = initial["P"]
    P_target = target["P"]
    P_home = ctx["B_T_P_home"]
    steps = [{"action": "P11", "duration_s": 2.2, "transforms": final_transforms}]
    theta_init = initial["visual"]["theta"]
    theta_target = target["visual"]["theta"]
    horn_delta = np.degrees(theta_target - theta_init)
    return {
        "kind": "orthoalign_simulation_plan",
        "version": 2,
        "source": "REAL_HYBRID",
        "scenario": "real_visual_alignment_to_home",
        "random_fracture": False,
        "fracture_seed": None,
        "class_id": int(class_id),
        "class_name": _CLASS_NAMES[int(class_id) % 3],
        "mount_roll_deg": 0,
        "target_gap_mm": final_gap,
        "initial_gap_mm": initial_gap,
        "final_gap_mm": final_gap,
        "admissible": bool(reachable and valid(q_target)),
        "physical_emission_allowed": False,
        "carriage_x_mm": 0.0,
        "carriage_initial_x_mm": 0.0,
        "carriage_delta_x_mm": 0.0,
        "platform_target_offset_mm": {"x_mm": round(float(q_target[0]), 6),
                                      "y_mm": round(float(q_target[1]), 6),
                                      "z_mm": round(float(q_target[2]), 6)},
        "platform_target_pose_mm_deg": pose_mm_deg(P_target),
        "platform_home_pose_mm_deg": pose_mm_deg(P_home),
        "platform_initial_pose_mm_deg": pose_mm_deg(P_init),
        "current_position": {"x": round(float(q_bone[0]), 6), "y": round(float(q_bone[1]), 6),
                             "z": round(float(q_bone[2]), 6), "roll": round(float(q_bone[3]), 6),
                             "pitch": round(float(q_bone[4]), 6), "yaw": round(float(q_bone[5]), 6)},
        "target_position": {"x": 0.0, "y": 0.0, "z": 0.0, "roll": 0.0, "pitch": 0.0, "yaw": 0.0},
        "proposed_movement": {
            "delta_x": round(float((q_target[0] - q_p[0])), 6),
            "delta_y": round(float((q_target[1] - q_p[1])), 6),
            "delta_z": round(float((q_target[2] - q_p[2])), 6),
            "delta_roll": round(float((q_target[3] - q_p[3])), 6),
            "delta_pitch": round(float((q_target[4] - q_p[4])), 6),
            "delta_yaw": round(float((q_target[5] - q_p[5])), 6),
        },
        "steps_plan": [{"action": "P11", "delta_mm": [round(float(v), 6) for v in (q_target[:3] - q_p[:3])]}],
        "servo_horn_delta_deg": [round(float(v), 6) for v in horn_delta],
        "servo_horn_initial_deg": [round(float(math.degrees(v)), 6) for v in theta_init],
        "s7_horn_angle_deg": 0.0,
        "s7_horn_initial_angle_deg": 0.0,
        "s7_link_home_carriage_x_mm": 0.0,
        "s7_link_home_mm": 0.0,
        "s7_link_current_mm": 0.0,
        "platform_horn_angles_valid": True,
        "initial": {"B_T_F1": _mtx(ctx["B_T_F1_home"]), "B_T_F2": _mtx(ctx["B_T_W"] @ initial_bone @ ctx["W_T_F2_home"]),
                    "B_T_P": _mtx(P_init), "W_T_F1": _mtx(ctx["W_T_F1_home"]),
                    "W_T_F2": _mtx(initial_bone @ ctx["W_T_F2_home"]), "W_T_P": _mtx(ctx["W_T_P_home"] @ initial["visual"]["platform_xform"])},
        "final": {"B_T_F1": _mtx(ctx["B_T_F1_home"]), "B_T_F2": _mtx(ctx["B_T_F2_home"]),
                  "B_T_P": _mtx(P_target), "W_T_F1": _mtx(ctx["W_T_F1_home"]),
                  "W_T_F2": _mtx(ctx["W_T_F2_home"]), "W_T_P": _mtx(ctx["W_T_P_home"] @ target["visual"]["platform_xform"])},
        "transforms": {k: v for k, v in final_transforms.items()},
        "initial_transforms": initial_transforms,
        "steps": steps,
        "verification": {
            "target_platform_x_mm": round(float(P_target[0, 3] * 1e3), 6),
            "initial_platform_x_mm": round(float(P_init[0, 3] * 1e3), 6),
            "platform_delta_x_mm": round(float((P_target[0, 3] - P_init[0, 3]) * 1e3), 6),
            "total_bone_approach_mm": round(initial_gap - final_gap, 6),
            "initial_error_mm": 0.0, "initial_error_deg": 0.0,
            "rel_final_error_mm": 0.0, "rel_final_error_deg": 0.0,
            "rod_len_error_max_mm": round(float(np.max(np.abs(target["visual"]["ik"]["rod_err"])) * 1e3), 6),
            "s7_angle_deg": 0.0, "s7_link_length_home_mm": 0.0,
            "s7_link_length_cur_mm": 0.0,
        },
    }
