#!/usr/bin/env python3
"""Scénario de simulation ORTHOALIGN.

Ce script n'est PAS une mesure réelle : il utilise la géométrie du banc et les
MÊMES fonctions de calcul que Mounir (control.targets, control.split,
control.admissibility.Stewart) pour produire un plan de correction chariot +
plateforme et la trajectoire 3D de la maquette.

Deux modes :
  * défaut : le scénario historique home -> gap 0,30 mm (aucun changement) ;
  * ``--random`` : une fracture aléatoire est créée en déplaçant les porteurs
    (chariot S7 + plateforme P11) dans leur domaine accessible, puis les mêmes
    algorithmes M4 calculent le plan de réalignement. La graine est incluse
    dans le plan et la même graine redonne exactement la même fracture.

La géométrie des fragments, des jambes de l'hexapode et du chariot S7 vient
des configurations mesurées sur le STEP (``assets/mesh_frames.yaml``,
``config/frames.yaml``, ``config/mounts.yaml``, ``config/golden.yaml``,
``config/carriage.yaml``). Le mode réel (caméra calibrée, M3T, M4) reste dans
``orthoalign_ros2``.

Exemples :
    python3 tools/sim_plan.py --compact
    python3 tools/sim_plan.py --compact --random
    python3 tools/sim_plan.py --compact --random --seed 42
"""
from __future__ import annotations

import argparse
import json
import math
import secrets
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


class _Infeasible(RuntimeError):
    """Tirage aléatoire non réalisable : on en essaie un autre."""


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


def euler_deg(R):
    """R = Rz(yaw) Ry(pitch) Rx(roll) -> (roll, pitch, yaw) en degrés."""
    return Rotation.from_matrix(np.asarray(R, float)).as_euler("xyz", degrees=True).tolist()


def pose_mm_deg(T):
    """Pose absolue d'une matrice B_T_* : mm et degrés (roll, pitch, yaw)."""
    T = np.asarray(T, float)
    roll, pitch, yaw = euler_deg(T[:3, :3])
    return {
        "x": round(float(T[0, 3] * 1e3), 6),
        "y": round(float(T[1, 3] * 1e3), 6),
        "z": round(float(T[2, 3] * 1e3), 6),
        "roll": round(float(roll), 6),
        "pitch": round(float(pitch), 6),
        "yaw": round(float(yaw), 6),
    }


def relative_movement(T0, T1):
    """Mouvement de la plateforme T0 -> T1, exprimé dans B (mm, degrés)."""
    T0 = np.asarray(T0, float)
    T1 = np.asarray(T1, float)
    dt = (T1[:3, 3] - T0[:3, 3]) * 1e3
    roll, pitch, yaw = euler_deg(T1[:3, :3] @ T0[:3, :3].T)
    return {
        "delta_x": round(float(dt[0]), 6),
        "delta_y": round(float(dt[1]), 6),
        "delta_z": round(float(dt[2]), 6),
        "delta_roll": round(float(roll), 6),
        "delta_pitch": round(float(pitch), 6),
        "delta_yaw": round(float(yaw), 6),
    }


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


def _s7_state(s7_mm, carriage):
    """Angle/transformations du chariot S7 pour une position absolue en mm."""
    pivot7 = np.array([-0.122, 0.0, 0.045])
    # Rayons/pivots du dessin CAO (voir README_S7.md), en m.
    H0_7 = np.array([-0.122, 0.012, 0.045])
    C0_7 = np.array([-0.0786295, 0.0, 0.050])
    crank_r = float(carriage.get("CAD", {}).get("P07_crank_radius_mm", 12)) * 1e-3
    link_L = float(carriage.get("CAD", {}).get("P06_pivot_spacing_mm", 45)) * 1e-3
    d_carriage = float(s7_mm) * 1e-3
    C7_cur = C0_7 + np.array([d_carriage, 0.0, 0.0])
    alpha7 = solve_s7_angle(C7_cur[0], pivot_x=pivot7[0], r=crank_r, L=link_L)
    # Rotation du palonnier de +Y vers +X = rotation autour de +Z par -alpha.
    R7 = rot_about_axis(pivot7, [0.0, 0.0, 1.0], -alpha7)
    H7_cur = R7[:3, :3] @ (H0_7 - pivot7) + pivot7
    link_T = rod_from_endpoints(C0_7, H0_7, C7_cur, H7_cur)
    T_carriage = np.eye(4)
    T_carriage[:3, 3] = [d_carriage, 0.0, 0.0]
    return {
        "alpha_deg": math.degrees(float(alpha7)),
        "R7": R7,
        "link_T": link_T,
        "T_carriage": T_carriage,
        "C7": C7_cur,
        "H7": H7_cur,
        "link_home_mm": float(np.linalg.norm(H0_7 - C0_7) * 1e3),
        "link_cur_mm": float(np.linalg.norm(H7_cur - C7_cur) * 1e3),
    }


def _platform_visual(P_B_T_P, *, W_T_B, W_T_P_home, rows, stew):
    """Transformations de la plateforme, des palonniers et des bielles pour une pose B_T_P."""
    P_B_T_P = np.asarray(P_B_T_P, float)
    ik = stew.ik(P_B_T_P)
    if not ik["reachable"]:
        raise _Infeasible("pose plateforme non atteignable par l'IK")
    W_T_P = W_T_B @ P_B_T_P
    platform_xform = W_T_P @ inv(W_T_P_home)
    theta = np.asarray(ik["theta"], float)
    C_W = rows[:, 0, :] * 1e-3
    A_W = rows[:, 1, :]
    H0_W = rows[:, 2, :] * 1e-3
    P0_W = rows[:, 3, :] * 1e-3

    def servo_horn_xform(i):
        return rot_about_axis(C_W[i], A_W[i], theta[i])

    P_balls_cur = np.array([xf(W_T_P, xf(inv(W_T_P_home), p)) for p in P0_W])
    H_cur = np.array([servo_horn_xform(i)[:3, :3] @ (H0_W[i] - C_W[i]) + C_W[i] for i in range(6)])
    rod_xforms = [rod_from_endpoints(P0_W[i], H0_W[i], P_balls_cur[i], H_cur[i]) for i in range(6)]
    horn_xforms = [servo_horn_xform(i) for i in range(6)]
    return {
        "ik": ik,
        "theta": theta,
        "platform_xform": platform_xform,
        "horn_xforms": horn_xforms,
        "rod_xforms": rod_xforms,
    }


def _platform_transform_map(platform_group, visual, *, servos, horn_balls):
    out = group_map(platform_group, visual["platform_xform"])
    for i in range(6):
        out[servos[i]] = m4(visual["horn_xforms"][i])
        out[horn_balls[i]] = m4(visual["horn_xforms"][i])
        out[f"P14_bielle_{i + 1}"] = m4(visual["rod_xforms"][i])
        out[f"P15_bielle_{i + 1}"] = m4(visual["rod_xforms"][i])
    return out


def _s7_transform_map(carriage_group, s7):
    return {
        **group_map(carriage_group, s7["T_carriage"]),
        "Palonnier_translation": m4(s7["R7"]),
        "P07_palonnier": m4(s7["R7"]),
        "P06": m4(s7["link_T"]),
    }


def _load_context():
    frames = rb.load_doc(ROOT / "config" / "frames.yaml")
    mounts = rb.load_doc(ROOT / "config" / "mounts.yaml")
    golden = rb.load_doc(ROOT / "config" / "golden.yaml")
    carriage = rb.load_doc(ROOT / "config" / "carriage.yaml")
    rows = np.asarray(rb.load_doc(ROOT / "assets" / "mesh_frames.yaml")["generator_leg_rows_W_mm_axis_unit"], float)
    B_T_W = np.asarray(frames["B_T_W"], float)
    W_T_B = inv(B_T_W)
    A_home = B_T_W @ np.asarray(mounts["W_T_F1_home_roll0"], float)
    D_home = B_T_W @ np.asarray(mounts["W_T_F2_home_roll0"], float)
    P_home = B_T_W @ np.asarray(mounts["W_T_P_home_generator"], float)
    M2, _ = tg.mount_M2(0.0, allow_sim=True)
    Gc = tg.Tx(float(golden["transversale_mesh_reference"]["ideal_F1_T_F2_x_for_gap_0p30mm_m"]))
    return {
        "frames": frames, "mounts": mounts, "golden": golden, "carriage": carriage,
        "rows": rows, "B_T_W": B_T_W, "W_T_B": W_T_B,
        "A_home": A_home, "D_home": D_home, "P_home": P_home,
        "W_T_F1_home": np.asarray(mounts["W_T_F1_home_roll0"], float),
        "W_T_F2_home": np.asarray(mounts["W_T_F2_home_roll0"], float),
        "W_T_P_home": np.asarray(mounts["W_T_P_home_generator"], float),
        "M2": M2, "Gc": Gc,
        "max_carriage_mm": float(carriage["CARRIAGE_MAX_MM"]),
    }


def _sample_fracture(ctx, rng):
    """Tire une fracture réalisable : positions initiales du chariot et de P11.

    La fracture n'est pas un déplacement arbitraire des maillages : ce sont les
    deux porteurs (chariot S7 et plateforme P11) qui sont décalés dans leur
    domaine. Les fragments restent solidaires de leurs porteurs, comme sur le
    banc. Le plan M4 calcule ensuite la correction à partir de cet état.
    """
    s7_init_mm = float(rng.uniform(0.0, min(8.0, ctx["max_carriage_mm"])))
    P_init = ctx["P_home"].copy()
    P_init[:3, 3] += np.array([
        rng.uniform(-2.0, 2.0),
        rng.uniform(-4.0, 4.0),
        rng.uniform(-3.0, 3.0),
    ]) * 1e-3
    R_off = tg.rpy_to_R(*np.radians([
        rng.uniform(-4.0, 4.0),
        rng.uniform(-4.0, 4.0),
        rng.uniform(-4.0, 4.0),
    ]))
    P_init[:3, :3] = R_off @ P_init[:3, :3]
    A_init = tg.Tx(s7_init_mm * 1e-3) @ ctx["A_home"]
    D_init = P_init @ ctx["M2"]
    return {
        "s7_init_mm": s7_init_mm,
        "P_init": P_init,
        "A_init": A_init,
        "D_init": D_init,
    }


def _build_from_state(ctx, state, *, random_fracture, seed=None):
    """Construit le plan complet depuis un état initial (home ou fracture)."""
    carriage = ctx["carriage"]
    golden = ctx["golden"]
    rows = ctx["rows"]
    W_T_B = ctx["W_T_B"]
    A_home, D_home, P_home = ctx["A_home"], ctx["D_home"], ctx["P_home"]
    A_init, D_init, P_init = state["A_init"], state["D_init"], state["P_init"]
    s7_init_mm = float(state["s7_init_mm"])
    Gc, M2 = ctx["Gc"], ctx["M2"]
    lim = adm.load_limits(allow_sim=True)
    lim.s7_commissioned = True
    lim.motion_enabled = True
    lim.carriage_range_m = (-s7_init_mm * 1e-3,
                            (ctx["max_carriage_mm"] - s7_init_mm) * 1e-3)
    stew = adm.Stewart()

    # Les deux porteurs doivent être atteignables dès l'état fracturé.
    initial_platform = _platform_visual(P_init, W_T_B=W_T_B, W_T_P_home=ctx["W_T_P_home"],
                                        rows=rows, stew=stew)
    initial_s7 = _s7_state(s7_init_mm, carriage)

    A = A_init.copy()
    D = D_init.copy()
    s7_mm = s7_init_mm
    s7_final = None
    P_final = None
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
            raise _Infeasible("plan de simulation introuvable : " + json.dumps(plan))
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
            lim.carriage_range_m = (-s7_mm * 1e-3,
                                    (ctx["max_carriage_mm"] - s7_mm) * 1e-3)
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
            P_final = P_star
            s7_final = s7_mm
            break
    else:
        raise _Infeasible("boucle de simulation non convergée")

    if P_final is None:
        raise _Infeasible("aucune cible P11 trouvée")

    E_initial = tg.relative_error(A_init, D_init, Gc)
    E_final = tg.relative_error(A, D, Gc)
    final_platform = _platform_visual(P_final, W_T_B=W_T_B, W_T_P_home=ctx["W_T_P_home"],
                                      rows=rows, stew=stew)
    final_s7 = _s7_state(s7_final, carriage)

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

    # -------- Transforms initiales (fracture) et finales (alignement) --------
    initial_transforms = {
        **_s7_transform_map(carriage_group, initial_s7),
        **_platform_transform_map(platform_group, initial_platform, servos=servos,
                                  horn_balls=horn_balls),
    }
    step_carriage_transforms = _s7_transform_map(carriage_group, final_s7)
    step_platform_transforms = _platform_transform_map(platform_group, final_platform,
                                                       servos=servos, horn_balls=horn_balls)

    T_carriage = final_s7["T_carriage"]
    platform_xform = final_platform["platform_xform"]

    # Met à jour le bloc P11 avec les angles d'IK réels.
    horn_deg = [round(math.degrees(float(x)), 6) for x in final_platform["theta"]]
    for st in steps_plan:
        if st["action"] == "P11":
            st["horn_delta_deg"] = horn_deg

    # -------- Trajectoire d'animation --------
    step_carriage = {
        "action": "CARRIAGE_X",
        "duration_s": 1.6,
        "transforms": step_carriage_transforms,
    }
    step_platform = {
        "action": "P11",
        "duration_s": 1.8,
        "transforms": step_platform_transforms,
    }

    # Gap des fragments : la géométrie transversale donne 13,018 mm au home et 0,30 mm à la cible.
    tip_f1 = float(golden["transversale_mesh_reference"]["x_tip_F1_m"])
    tip_f2 = float(golden["transversale_mesh_reference"]["x_tip_F2_m"])

    def gap_mm(Amat, Dmat):
        return round((((Dmat @ inv(Amat))[0, 3] + tip_f2 - tip_f1) * 1e3), 6)

    initial_gap = gap_mm(A_init, D_init)
    final_gap = gap_mm(A, D)
    initial_err_mm = round(float(np.linalg.norm(E_initial[:3, 3]) * 1e3), 6)
    initial_err_deg = round(math.degrees(float(np.linalg.norm(tg.log_so3(E_initial[:3, :3])))), 6)
    final_err_mm = round(float(np.linalg.norm(E_final[:3, 3]) * 1e3), 6)
    final_err_deg = round(math.degrees(float(np.linalg.norm(tg.log_so3(E_final[:3, :3])))), 6)

    scenario = ("transversale_random_fracture_seed_%d" % seed) if random_fracture \
        else "transversale_home_to_gap_0p30mm"
    platform_target_offset = {
        "x_mm": round(float((P_final[0, 3] - P_home[0, 3]) * 1e3), 6),
        "y_mm": round(float((P_final[1, 3] - P_home[1, 3]) * 1e3), 6),
        "z_mm": round(float((P_final[2, 3] - P_home[2, 3]) * 1e3), 6),
    }
    proposed = relative_movement(P_init, P_final)

    plan = {
        "kind": "orthoalign_simulation_plan",
        "version": 2,
        "scenario": scenario,
        "source": "SIM_FIXTURE",
        "random_fracture": bool(random_fracture),
        "fracture_seed": int(seed) if random_fracture and seed is not None else None,
        "class_id": 0,
        "class_name": "transversale",
        "mount_roll_deg": 0,
        "target_gap_mm": 0.3,
        "initial_gap_mm": initial_gap,
        "final_gap_mm": final_gap,
        "admissible": True,
        "physical_emission_allowed": False,
        "carriage_x_mm": round(float(s7_final), 6),
        "carriage_initial_x_mm": round(float(s7_init_mm), 6),
        "carriage_delta_x_mm": round(float(s7_final - s7_init_mm), 6),
        "platform_target_offset_mm": platform_target_offset,
        "platform_target_pose_mm_deg": pose_mm_deg(P_final),
        "platform_home_pose_mm_deg": pose_mm_deg(P_home),
        "platform_initial_pose_mm_deg": pose_mm_deg(P_init),
        "current_position": pose_mm_deg(P_init),
        "target_position": pose_mm_deg(P_final),
        "proposed_movement": proposed,
        "steps_plan": steps_plan,
        "servo_horn_delta_deg": horn_deg,
        "servo_horn_initial_deg": [round(math.degrees(float(x)), 6) for x in initial_platform["theta"]],
        "s7_horn_angle_deg": round(final_s7["alpha_deg"], 6),
        "s7_horn_initial_angle_deg": round(initial_s7["alpha_deg"], 6),
        "s7_link_home_carriage_x_mm": round(float(-0.0786295) * 1e3, 6),
        "s7_link_home_mm": round(final_s7["link_home_mm"], 6),
        "s7_link_current_mm": round(final_s7["link_cur_mm"], 6),
        "platform_horn_angles_valid": bool(initial_platform["ik"]["reachable"]
                                           and final_platform["ik"]["reachable"]),
        "initial": {
            "B_T_F1": m4(A_init), "B_T_F2": m4(D_init), "B_T_P": m4(P_init),
            "W_T_F1": m4(W_T_B @ A_init), "W_T_F2": m4(W_T_B @ D_init),
            "W_T_P": m4(W_T_B @ P_init),
        },
        "final": {
            "B_T_F1": m4(A), "B_T_F2": m4(D), "B_T_P": m4(P_final),
            "W_T_F1": m4(W_T_B @ A), "W_T_F2": m4(W_T_B @ D),
            "W_T_P": m4(W_T_B @ P_final),
        },
        "transforms": {
            "carriage": m4(T_carriage),
            "platform": m4(platform_xform),
            "s7_horn": m4(final_s7["R7"]),
            "s7_link": m4(final_s7["link_T"]),
            "servo_horns": [m4(final_platform["horn_xforms"][i]) for i in range(6)],
            "rods": [m4(final_platform["rod_xforms"][i]) for i in range(6)],
        },
        "initial_transforms": initial_transforms,
        "steps": [step_carriage, step_platform],
        "verification": {
            "target_platform_x_mm": round(float(P_final[0, 3] * 1e3), 6),
            "initial_platform_x_mm": round(float(P_init[0, 3] * 1e3), 6),
            "platform_delta_x_mm": round(float((P_final[0, 3] - P_init[0, 3]) * 1e3), 6),
            "total_bone_approach_mm": round(initial_gap - final_gap, 6),
            "initial_error_mm": initial_err_mm,
            "initial_error_deg": initial_err_deg,
            "rel_final_error_mm": final_err_mm,
            "rel_final_error_deg": final_err_deg,
            "rod_len_error_max_mm": round(float(np.max(np.abs(final_platform["ik"]["rod_err"])) * 1e3), 6),
            "s7_angle_deg": round(final_s7["alpha_deg"], 6),
            "s7_link_length_home_mm": round(final_s7["link_home_mm"], 6),
            "s7_link_length_cur_mm": round(final_s7["link_cur_mm"], 6),
        },
    }
    return plan


def build_plan(random_fracture: bool = False, seed: int | None = None):
    """Construit le plan ; en mode aléatoire, réessaie jusqu'à une fracture réalisable."""
    ctx = _load_context()
    if not random_fracture:
        return _build_from_state(ctx, {
            "s7_init_mm": 0.0,
            "P_init": ctx["P_home"],
            "A_init": ctx["A_home"],
            "D_init": ctx["D_home"],
        }, random_fracture=False, seed=None)

    base_seed = int(seed) if seed is not None else int(secrets.randbits(31))
    rng = np.random.default_rng(base_seed)
    last_error = None
    for _ in range(64):
        state = _sample_fracture(ctx, rng)
        try:
            return _build_from_state(ctx, state, random_fracture=True, seed=base_seed)
        except _Infeasible as exc:
            last_error = exc
            continue
        except ValueError as exc:
            # ex. cible S7 hors course pour un tirage trop extrême
            last_error = exc
            continue
    raise RuntimeError(f"aucune fracture aléatoire réalisable après 64 essais : {last_error}")


def main():
    ap = argparse.ArgumentParser(description="Plan de simulation ORTHOALIGN (M4 + maquette).")
    ap.add_argument("--out", type=Path)
    ap.add_argument("--compact", action="store_true")
    ap.add_argument("--random", action="store_true", help="créer une fracture aléatoire et la corriger")
    ap.add_argument("--seed", type=int, help="graine reproductible pour --random")
    a = ap.parse_args()
    random_fracture = bool(a.random or a.seed is not None)
    plan = build_plan(random_fracture=random_fracture, seed=a.seed)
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
