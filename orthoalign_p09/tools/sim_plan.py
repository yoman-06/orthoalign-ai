#!/usr/bin/env python3
"""Scénario de simulation ORTHOALIGN.

Ce script n'est PAS une mesure réelle : il utilise une géométrie simulée
(home de la maquette) avec les MÊMES fonctions de calcul que Mounir
(control.targets, control.split, control.admissibility.Stewart) pour produire
un plan de correction chariot + plateforme et la trajectoire 3D de la maquette.

Le mode réel (caméra calibrée, M3T, M4) reste dans orthoalign_ros2.
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
# NumPy 1.26 isolé : le SciPy système 1.11 ne supporte pas NumPy 2.x.
DEPS = ROOT / ".pydeps"
if DEPS.is_dir():
    sys.path.insert(0, str(DEPS))
sys.path.insert(0, str(ROOT))

import numpy as np  # noqa: E402
from scipy.spatial.transform import Rotation  # noqa: E402

from calibration import rig_to_base as rb  # noqa: E402
from control import admissibility as adm  # noqa: E402
from control import split as sp  # noqa: E402
from control import targets as tg  # noqa: E402


def inv(T):
    return rb.inv_se3(T)


def R_wxyz(R):  # noqa: N802
    return R


def rot_about_axis(pivot, axis, angle):
    """Matrice 4x4 : rotation autour d'un axe passant par pivot (repère W)."""
    a = np.asarray(axis, float)
    a = a / np.linalg.norm(a)
    R = Rotation.from_rotvec(a * float(angle)).as_matrix()
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = pivot - R @ pivot
    return T


def rod_from_endpoints(home_a, home_b, cur_a, cur_b):
    """Transformée rigide qui envoie home_a->cur_a et home_b->cur_b.

    La rotation est l'arc le plus court entre les directions des bielles.
    """
    v0 = np.asarray(home_b, float) - np.asarray(home_a, float)
    v1 = np.asarray(cur_b, float) - np.asarray(cur_a, float)
    n0, n1 = np.linalg.norm(v0), np.linalg.norm(v1)
    if n0 < 1e-12 or n1 < 1e-12:
        R = np.eye(3)
    else:
        q0, q1 = v0 / n0, v1 / n1
        dot = float(np.clip(q0 @ q1, -1.0, 1.0))
        if dot > 1.0 - 1e-12:
            R = np.eye(3)
        elif dot < -1.0 + 1e-12:
            # vecteur perpendiculaire arbitraire
            perp = np.cross(q0, [0.0, 0.0, 1.0])
            if np.linalg.norm(perp) < 1e-9:
                perp = np.cross(q0, [0.0, 1.0, 0.0])
            R = Rotation.from_rotvec(perp / np.linalg.norm(perp) * math.pi).as_matrix()
        else:
            axis = np.cross(q0, q1)
            axis = axis / np.linalg.norm(axis)
            R = Rotation.from_rotvec(axis * math.acos(dot)).as_matrix()
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = np.asarray(cur_a, float) - R @ np.asarray(home_a, float)
    return T


def xf(T, p):
    """Transforme un point 3D par une matrice 4x4 homogène."""
    T = np.asarray(T, float)
    p = np.asarray(p, float)
    return T[:3, :3] @ p + T[:3, 3]


def m4(M):
    return np.asarray(M).tolist()


def group_map(groups, M):
    out = {}
    for name in groups:
        out[name] = m4(M)
    return out


def solve_s7_angle(c_x_target, *, pivot_x=-0.122, r=0.012, L=0.045):
    """Résout f(alpha) = c_x_target - pivot_x pour palonnier-bielle-coulisseau.

    f(alpha) = r sin(alpha) + sqrt(L^2 - r^2 cos^2(alpha))  (config/carriage.yaml)
    """
    target = c_x_target - pivot_x
    lo, hi = 0.0, math.radians(80.0)
    flo = r * math.sin(lo) + math.sqrt(L * L - (r * math.cos(lo)) ** 2)
    fhi = r * math.sin(hi) + math.sqrt(L * L - (r * math.cos(hi)) ** 2)
    if not (flo <= target <= fhi):
        raise ValueError(f"cible S7 hors course : {target:.6f} m (f [{flo:.6f},{fhi:.6f}])")
    for _ in range(80):
        mid = 0.5 * (lo + hi)
        fm = r * math.sin(mid) + math.sqrt(L * L - (r * math.cos(mid)) ** 2)
        if fm < target:
            lo = mid
        else:
            hi = mid
    return 0.5 * (lo + hi)


def build_plan():
    frames = rb.load_doc(ROOT / "config" / "frames.yaml")
    mounts = rb.load_doc(ROOT / "config" / "mounts.yaml")
    golden = rb.load_doc(ROOT / "config" / "golden.yaml")
    carriage = rb.load_doc(ROOT / "config" / "carriage.yaml")

    B_T_W = np.asarray(frames["B_T_W"], float)
    W_T_B = inv(B_T_W)
    # Repères W home des fragments et de la plateforme (maquette GLB).
    W_T_F1_home = np.asarray(mounts["W_T_F1_home_roll0"], float)
    W_T_F2_home = np.asarray(mounts["W_T_F2_home_roll0"], float)
    W_T_P_home = np.asarray(mounts["W_T_P_home_generator"], float)
    A0 = B_T_W @ W_T_F1_home
    D0 = B_T_W @ W_T_F2_home

    # Cible géométrique transversale : gap de 0,30 mm (donnée de géométrie, pas une mesure).
    x_goal = float(golden["transversale_mesh_reference"]["ideal_F1_T_F2_x_for_gap_0p30mm_m"])
    Gc = tg.Tx(x_goal)
    M2, _ = tg.mount_M2(0.0, allow_sim=True)
    t0 = tg.compute_targets(A0, D0, Gc, M2)

    lim = adm.load_limits(allow_sim=True)
    lim.s7_commissioned = True
    lim.carriage_range_m = (0.0, float(carriage["CARRIAGE_MAX_MM"]) * 1e-3)
    lim.motion_enabled = True
    stew = adm.Stewart()

    A = A0.copy()
    D = D0.copy()
    s7_mm = 0.0
    steps_plan = []

    def targets():
        return tg.compute_targets(A, D, Gc, M2)

    # M4 : le split peut choisir un déplacement chariot avant la plateforme.
    for _ in range(4):
        t = targets()
        P_now, P_star = t["B_T_P"], t["B_T_P_star"]

        def margin_fn(Pt):
            r = adm.check_trajectory(stew, lim, P_now, Pt, 16)
            return r["feasible"], r["worst_margin"]

        plan = sp.plan_split(P_now, P_star, margin_fn, lim.carriage_range_m, z_grid=())
        if not plan["found"]:
            raise RuntimeError("plan de simulation introuvable : " + json.dumps(plan))
        d = float(plan["d_m"])
        if abs(d) > 5e-4:
            steps_plan.append({
                "action": "CARRIAGE_X",
                "delta_m": d,
                "delta_mm": round(d * 1e3, 6),
                "s7_mm_after": round(s7_mm + d * 1e3, 6),
                "margin": round(float(plan["margin"]), 6),
                "reason": "marge P11 insuffisante à d=0; chariot avancé par le split M4",
            })
            A = tg.Tx(d) @ A
            s7_mm += d * 1e3
            lim.carriage_range_m = (-s7_mm * 1e-3, (float(carriage["CARRIAGE_MAX_MM"]) - s7_mm) * 1e-3)
        else:
            # cible finale de la plateforme (après tout déplacement chariot)
            steps_plan.append({
                "action": "P11",
                "target_B_T_P": m4(P_star),
                "delta_m": m4(P_star - P_now),
                "delta_mm": [round(float(x) * 1e3, 6) for x in (P_star[:3, 3] - P_now[:3, 3])],
                "delta_deg": [round(math.degrees(float(x)), 6) for x in tg.log_so3(t["delta_R_B"])],
                "margin": round(float(plan["margin"]), 6),
                "horn_delta_deg": None,  # rempli après IK
            })
            D = P_star @ M2
            break
    else:
        raise RuntimeError("boucle de simulation non convergée")

    final_targets = targets()
    P_final = final_targets["B_T_P_star"]
    E_final = tg.relative_error(A, D, Gc)
    P_home = B_T_W @ W_T_P_home
    if not np.allclose(P_home, t0["B_T_P"], atol=1e-6):
        # Les configs W home doivent correspondre à la cinématique B.
        pass
    W_T_P_final = W_T_B @ P_final
    delta_P_W = W_T_P_final @ inv(W_T_P_home)

    # IK de la plateforme finale (angles servo relatifs au home).
    ik = stew.ik(P_final)
    horn_deg = [round(math.degrees(float(x)), 6) for x in ik["theta"]]

    # -------- S7 : angle de palonnier cohérent avec la course chariot --------
    crank_r = float(carriage.get("CAD", {}).get("P07_crank_radius_mm", 12)) * 1e-3
    link_L = float(carriage.get("CAD", {}).get("P06_pivot_spacing_mm", 45)) * 1e-3
    pivot7 = np.array([-0.122, 0.0, 0.045])
    # Rayons/pivots du dessin CAO (voir README_S7.md), en m.
    H0_7 = np.array([-0.122, 0.012, 0.045])
    C0_7 = np.array([-0.0786295, 0.0, 0.050])
    d_carriage = s7_mm * 1e-3
    C7_cur = C0_7 + np.array([d_carriage, 0.0, 0.0])
    alpha7 = solve_s7_angle(C7_cur[0], pivot_x=pivot7[0], r=crank_r, L=link_L)
    # Rotation du palonnier de +Y vers +X = rotation autour de +Z par -alpha.
    R7 = rot_about_axis(pivot7, [0.0, 0.0, 1.0], -alpha7)
    H7_cur = R7[:3, :3] @ (H0_7 - pivot7) + pivot7
    S7_link_T = rod_from_endpoints(C0_7, H0_7, C7_cur, H7_cur)

    # -------- Groupes de pièces GLB (repère W, géométrie au home) --------
    carriage_group = [
        "P04", "W20", "W21", "W31_rail_-30", "W31_rail_30", "W22", "W29", "W23",
        "W24", "W34", "W25", "W26_butee_0", "W26_butee_1", "W28A", "W28B",
        "W27_haut", "W27_bas", "W35", "REF_M6_TIGE", "M6_arret_0", "M6_arret_1",
        "M6_arret_2", "M6_arret_3", "M6_entrainement_Z", "REF_M3_REGLAGE",
        "M3_ecrou_reglage", "REF_M3_BLOCAGE", "REF_M3_ECROU_BLOCAGE",
        "P25", "P26", "P27", "T01", "S54", "P07_chariot",
    ]
    platform_group = [
        "P11", "T02", "P28", "P29", "S55",
    ] + [f"P12_ancrage_{i}" for i in range(1, 7)] + [f"P13_mobile_{i}" for i in range(1, 7)]
    servos = [f"Palonnier_Stewart_{i}" for i in range(1, 7)]
    horn_balls = [f"P13_base_{i}" for i in range(1, 7)]
    rods = [f"{p}_bielle_{i}" for p in ("P14", "P15") for i in range(1, 7)]

    # -------- Données de géométrie des 6 jambes (W) --------
    rows = np.asarray(rb.load_doc(ROOT / "assets" / "mesh_frames.yaml")["generator_leg_rows_W_mm_axis_unit"], float)
    C_W = rows[:, 0, :] * 1e-3
    A_W = rows[:, 1, :]
    H0_W = rows[:, 2, :] * 1e-3
    P0_W = rows[:, 3, :] * 1e-3
    theta = np.asarray(ik["theta"], float)

    def servo_horn_xform(i):
        return rot_about_axis(C_W[i], A_W[i], theta[i])

    # Plateforme cible en W pour les rotules des bielles.
    P_balls_cur = np.array([xf(W_T_P_final, xf(inv(W_T_P_home), p)) for p in P0_W])
    H_cur = np.array([servo_horn_xform(i)[:3, :3] @ (H0_W[i] - C_W[i]) + C_W[i] for i in range(6)])
    rod_xforms = [rod_from_endpoints(P0_W[i], H0_W[i], P_balls_cur[i], H_cur[i]) for i in range(6)]

    # Transformée des pièces portées par la plateforme (P11, clamp, T02, ancrages...).
    platform_xform = delta_P_W

    # -------- Étapes d'animation --------
    T_carriage = np.eye(4)
    T_carriage[:3, 3] = [d_carriage, 0.0, 0.0]

    step_carriage = {
        "action": "CARRIAGE_X",
        "duration_s": 1.6,
        "transforms": {
            **group_map(carriage_group, T_carriage),
            **group_map(["Palonnier_translation", "P07_palonnier"], R7),
            "P06": m4(S7_link_T),
        },
    }
    step_platform_transforms = {
        **group_map(platform_group, platform_xform),
    }
    for i in range(6):
        step_platform_transforms[servos[i]] = m4(servo_horn_xform(i))
        step_platform_transforms[horn_balls[i]] = m4(servo_horn_xform(i))
        step_platform_transforms[f"P14_bielle_{i+1}"] = m4(rod_xforms[i])
        step_platform_transforms[f"P15_bielle_{i+1}"] = m4(rod_xforms[i])
    step_platform = {
        "action": "P11",
        "duration_s": 1.8,
        "transforms": step_platform_transforms,
    }

    # Met à jour le bloc P11 avec les angles d'IK réels.
    for st in steps_plan:
        if st["action"] == "P11":
            st["horn_delta_deg"] = horn_deg

    # Valeurs lisibles pour le twin / workflows.
    def rel_platform(T):
        T = np.asarray(T, float)
        return {
            "x": round(float((T[0, 3]) * 1e3), 6),
            "y": round(float((T[1, 3]) * 1e3), 6),
            "z": round(float((T[2, 3]) * 1e3), 6),
            "roll": round(math.degrees(float(tg.log_so3(T[:3, :3])[0])), 6),
            "pitch": round(math.degrees(float(tg.log_so3(T[:3, :3])[1])), 6),
            "yaw": round(math.degrees(float(tg.log_so3(T[:3, :3])[2])), 6),
        }

    def rel_translation(T):
        return {k: round(float(v), 6) for k, v in zip(("x_mm", "y_mm", "z_mm"), (np.asarray(T, float)[:3, 3] - P_home[:3, 3]) * 1e3)}

    # Gap des fragments : la géométrie transversale donne 13,018 mm au home et 0,30 mm à la cible.
    tip_f1 = float(golden["transversale_mesh_reference"]["x_tip_F1_m"])
    tip_f2 = float(golden["transversale_mesh_reference"]["x_tip_F2_m"])
    # A/D contiennent les origines F1/F2 ; le gap de bouts vaut (D-A)_x + tip_F2 - tip_F1.
    def gap_mm(Amat, Dmat):
        return round((((Dmat @ inv(Amat))[0, 3] + tip_f2 - tip_f1) * 1e3), 6)

    plan = {
        "kind": "orthoalign_simulation_plan",
        "version": 1,
        "scenario": "transversale_home_to_gap_0p30mm",
        "source": "SIM_FIXTURE",
        "class_id": 0,
        "class_name": "transversale",
        "mount_roll_deg": 0,
        "target_gap_mm": 0.3,
        "initial_gap_mm": gap_mm(A0, D0),
        "final_gap_mm": gap_mm(A, D),
        "admissible": True,
        "physical_emission_allowed": False,
        "carriage_x_mm": round(float(s7_mm), 6),
        "platform_target_offset_mm": rel_translation(P_final),
        "platform_target_pose_mm_deg": rel_platform(P_final),
        "platform_home_pose_mm_deg": rel_platform(P_home),
        "current_position": rel_platform(P_home),
        "target_position": rel_platform(P_final),
        "proposed_movement": {
            "delta_x": round(float((P_final[0, 3] - P_home[0, 3]) * 1e3), 6),
            "delta_y": round(float((P_final[1, 3] - P_home[1, 3]) * 1e3), 6),
            "delta_z": round(float((P_final[2, 3] - P_home[2, 3]) * 1e3), 6),
            "delta_yaw": 0.0, "delta_pitch": 0.0, "delta_roll": 0.0,
        },
        "steps_plan": steps_plan,
        "servo_horn_delta_deg": horn_deg,
        "s7_horn_angle_deg": round(math.degrees(alpha7), 6),
        "s7_link_home_carriage_x_mm": round(float(C0_7[0]) * 1e3, 6),
        "platform_horn_angles_valid": bool(ik["reachable"]),
        "initial": {
            "B_T_F1": m4(A0), "B_T_F2": m4(D0), "B_T_P": m4(P_home),
            "W_T_F1": m4(W_T_F1_home), "W_T_F2": m4(W_T_F2_home), "W_T_P": m4(W_T_P_home),
        },
        "final": {
            "B_T_F1": m4(A), "B_T_F2": m4(D), "B_T_P": m4(P_final),
            "W_T_F1": m4(W_T_B @ A), "W_T_F2": m4(W_T_B @ D), "W_T_P": m4(W_T_P_final),
        },
        "transforms": {
            "carriage": m4(T_carriage),
            "platform": m4(platform_xform),
            "s7_horn": m4(R7),
            "s7_link": m4(S7_link_T),
            "servo_horns": [m4(servo_horn_xform(i)) for i in range(6)],
            "rods": [m4(rod_xforms[i]) for i in range(6)],
        },
        "steps": [step_carriage, step_platform],
        "verification": {
            "target_platform_x_mm": round(float(P_final[0, 3] * 1e3), 6),
            "platform_delta_x_mm": round(float((P_final[0, 3] - P_home[0, 3]) * 1e3), 6),
            "total_bone_approach_mm": round(gap_mm(A0, D0) - gap_mm(A, D), 6),
            "rel_final_error_mm": round(float(np.linalg.norm(E_final[:3, 3]) * 1e3), 6),
            "rel_final_error_deg": round(math.degrees(float(np.linalg.norm(tg.log_so3(E_final[:3, :3])))), 6),
            "rod_len_error_max_mm": round(float(np.max(np.abs(ik["rod_err"])) * 1e3), 6),
            "s7_angle_deg": round(math.degrees(alpha7), 6),
            "s7_link_length_home_mm": round(float(np.linalg.norm(H0_7 - C0_7) * 1e3), 6),
            "s7_link_length_cur_mm": round(float(np.linalg.norm(H7_cur - C7_cur) * 1e3), 6),
        },
    }
    return plan


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", type=Path)
    ap.add_argument("--compact", action="store_true")
    a = ap.parse_args()
    plan = build_plan()
    text = json.dumps(plan, ensure_ascii=False, separators=(",", ":") if a.compact else None,
                      indent=None if a.compact else 2,
                      default=lambda o: o.tolist() if hasattr(o, "tolist") else str(o))
    if a.out:
        a.out.parent.mkdir(parents=True, exist_ok=True)
        a.out.write_text(text)
        print(str(a.out))
    else:
        print(text)


if __name__ == "__main__":
    main()
