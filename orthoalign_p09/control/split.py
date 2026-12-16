#!/usr/bin/env python3
"""M4 - Répartition de la correction entre chariot X (S7), Z fixe et plateforme P11.

A' = Tx(d) A  =>  P_star(d) = Tx(d) P_star. On cherche d admissible qui MÉNAGE la course P11
(marge d'admissibilité maximale sur la trajectoire entière). Z reste fixe sur le banc.
S7 non commissionné => l'action CARRIAGE_X reste un HOLD (conseil dans advisory).
"""
from __future__ import annotations

import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from control.targets import Tx, Tz  # noqa: E402


def plan_split(P_now: np.ndarray, P_star: np.ndarray, margin_fn, carriage_range, *,
               d_step: float = 0.004, z_grid=(),
               margin_target: float = 0.3) -> dict:
    """margin_fn(P_target) -> (feasible: bool, margin: float) sur la trajectoire P_now -> P_target.
    carriage_range = (d_min, d_max) en B, ou None (=> chariot interdit, d=0 seulement)."""
    ok0, m0 = margin_fn(P_star)
    if ok0 and m0 >= margin_target:          # la plateforme garde assez de course : le chariot reste immobile
        return {"found": True, "d_m": 0.0, "margin": float(m0), "manual_dz_m": 0.0, "needs_recapture": False,
                "n_candidates": 1, "margin_at_d0": float(m0)}
    ds = {0.0}
    if carriage_range is not None:
        lo, hi = carriage_range
        ds |= set(np.round(np.arange(lo, hi + 1e-12, d_step), 6).tolist())
        dx = P_star[0, 3] - P_now[0, 3]
        ds.add(float(np.clip(-dx, lo, hi)))
    rows = []
    for d in sorted(ds):
        ok, m = margin_fn(Tx(d) @ P_star)
        rows.append((d, ok, m))
    feas = [r for r in rows if r[1]]
    if feas:
        best_m = max(r[2] for r in feas)
        pool = [r for r in feas if r[2] >= min(best_m, margin_target)]   # ménager P11, puis chariot minimal
        d, _, m = min(pool, key=lambda r: abs(r[0]))
        return {"found": True, "d_m": float(d), "margin": float(m), "manual_dz_m": 0.0,
                "needs_recapture": False, "n_candidates": len(rows), "margin_at_d0": next(r[2] for r in rows if r[0] == 0.0)}
    # aucun d admissible : réglage Z fixe proposé
    for dz in z_grid:
        for d, _, _ in sorted(rows, key=lambda r: abs(r[0])):
            ok, m = margin_fn(Tz(dz) @ Tx(d) @ P_star)
            if ok:
                return {"found": True, "d_m": float(d), "margin": float(m), "manual_dz_m": float(dz),
                        "needs_recapture": True, "n_candidates": len(rows),
                        "margin_at_d0": next(r[2] for r in rows if r[0] == 0.0)}
    return {"found": False, "d_m": None, "margin": None, "manual_dz_m": None, "needs_recapture": False,
            "n_candidates": len(rows), "margin_at_d0": next(r[2] for r in rows if r[0] == 0.0)}


# ------------------------------------------------------------------ décision
from calibration.rig_to_base import MissingMeasurement, M2Error, SCHEMA_VERSION  # noqa: E402
from control import admissibility as adm  # noqa: E402
from control import targets as tg  # noqa: E402


def _tol_metric(E: np.ndarray, tol_mm: float, tol_deg: float) -> float:
    import math
    return max(float(np.linalg.norm(E[:3, 3]) * 1e3) / tol_mm,
               math.degrees(float(np.linalg.norm(tg.log_so3(E[:3, :3])))) / tol_deg)


def decide_step(hyp: dict, est: dict, *, pair_id: str, cal_id: str, source: str, now_ns: int, obs_ts_ns: int,
                guard: adm.ClosedLoopGuard, stew: adm.Stewart | None = None, lim: adm.Limits | None = None,
                gates: adm.Gates | None = None, allow_sim: bool = False, tol_mm: float = 1.0, tol_deg: float = 1.0,
                refined_by: str = "NONE_PASSTHROUGH", physical_channel_order=None,
                independent_roll_constraint: bool = False, sim_assume_s7: bool = False,
                real_M2=None, previous_class_id: int | None = None) -> tuple[dict, dict]:
    """Retourne (result.json, command.json) pour UNE hypothèse. Toute donnée manquante => HOLD."""
    stew = stew or adm.Stewart()
    gates = gates or adm.Gates()
    seq = guard.next_sequence()
    rstatus = "SYN" if source == "SYN" else "OK"
    cid = hyp.get("class_id")
    A, D = np.asarray(hyp["B_T_F1"], float), np.asarray(hyp["B_T_F2"], float)
    base = {"schema_version": SCHEMA_VERSION, "pair_id": pair_id, "calibration_id": cal_id, "source": source,
            "class_id": cid, "refined_by": refined_by,
            "initial": {"B_T_F1": hyp.get("initial_B_T_F1", A), "B_T_F2": hyp.get("initial_B_T_F2", D)},
            "residual_px": est.get("residual_px")}

    def reject(reason, adv=None):
        res = {**base, "status": "REJECTED", "refined": None, "observability": None, "reason": reason,
               "B_T_P": None, "B_T_P_star": None, "delta_t_B_m": None, "delta_R_B": None, "fracture": None,
               "log_so3_F2_rad": None}
        return res, adm.hold_command(pair_id, cal_id, source, seq, now_ns, reason, guard.ttl_ns, adv)

    if lim is None:
        try:
            lim = adm.load_limits(allow_sim=allow_sim)
        except MissingMeasurement as e:
            return reject(f"donnée réelle manquante : {e}")
    reasons = adm.gate_estimate(est, gates, independent_roll_constraint=independent_roll_constraint)
    if previous_class_id is not None and previous_class_id != cid:
        reasons.append(f"bascule de classe {previous_class_id}->{cid} sans réinitialisation : histogrammes et Gc invalides")
    if reasons:
        return reject(" ; ".join(reasons))
    try:
        gold = tg.load_golden(cid, allow_sim=allow_sim)
        M2, m2src = tg.mount_M2(float(np.radians(hyp["mount_deg"][1])), real_M2=real_M2, allow_sim=allow_sim)
        home = adm.require_home(allow_sim, stew)
    except (MissingMeasurement, M2Error) as e:
        return reject(f"donnée réelle manquante : {e}")
    t = tg.compute_targets(A, D, gold.Gc, M2, tg.fracture_points_sim(cid) if allow_sim else None)
    ob = adm.observability(est["H"], gates)
    res = {**base, "status": rstatus, "refined": {"B_T_F1": A, "B_T_F2": D}, "reason": "ok",
           "observability": {"rank": ob["rank"], "condition": ob["condition"], "roll_discernible": ob["roll_discernible"]},
           "B_T_P": t["B_T_P"], "B_T_P_star": t["B_T_P_star"], "delta_t_B_m": t["delta_t_B_m"],
           "delta_R_B": t["delta_R_B"], "fracture": t.get("fracture_mm"), "log_so3_F2_rad": t["log_so3_E_rad"]}
    cmd_kw = dict(pair_id=pair_id, cal_id=cal_id, source=source, seq=seq, now_ns=now_ns, ttl_ns=guard.ttl_ns, lim=lim)
    adv = {"gold_source": gold.source, "m2_source": m2src, "limits_source": lim.source,
           "E_translation_mm": (t["E_translation_m"] * 1e3).tolist(),
           "log_so3_E_deg": np.degrees(t["log_so3_E_rad"]).tolist()}

    def hold(reason, extra=None):
        return res, adm.hold_command(pair_id, cal_id, source, seq, now_ns, reason, guard.ttl_ns, {**adv, **(extra or {})})

    chan = adm.channel_order_check(physical_channel_order)
    if chan and not (allow_sim and physical_channel_order is None):
        return hold("ordre de canaux : " + " ; ".join(chan))
    metric = _tol_metric(t["E"], tol_mm, tol_deg)
    g = guard.begin(obs_ts_ns, metric, 1.0)
    if g == "DONE":
        return res, adm.build_command(action="DONE", target=None, reason="erreur dans la tolérance", advisory=adv, **cmd_kw)
    if g is not None:
        return hold(g)
    P_now, P_star = t["B_T_P"], t["B_T_P_star"]
    if not adm.check_pose(stew, lim, P_now)["feasible"]:
        return hold("P_now hors du domaine du mécanisme : estimation ou montage M2 douteux")

    def margin_fn(P_target):
        r = adm.check_trajectory(stew, lim, P_now, P_target, 12)
        return r["feasible"], r["worst_margin"]

    plan = plan_split(P_now, P_star, margin_fn, lim.carriage_range_m, z_grid=())
    adv["split"] = plan
    if not plan["found"]:
        return hold("cible hors course P11 avec chariot X et Z fixe : trajectoire inadmissible")
    if plan["manual_dz_m"]:
        return hold("réglage Z fixe requis puis NOUVELLE CAPTURE", {"manual_Z_m": plan["manual_dz_m"]})
    if abs(plan["d_m"]) > 5e-4:
        if not (lim.s7_commissioned or (allow_sim and sim_assume_s7)):
            return hold("S7 non commissionné : action chariot interdite", {"proposed_delta_X_B_m": plan["d_m"]})
        if allow_sim and sim_assume_s7:
            adv["s7"] = "SIM : S7 supposé commissionné"
        guard.last_action = "CARRIAGE_X"
        return res, adm.build_command(action="CARRIAGE_X", target={"delta_X_B_m": float(plan["d_m"])},
                                      reason=f"déplacement chariot d={plan['d_m'] * 1e3:.1f} mm avant P11", advisory=adv, **cmd_kw)
    chk = adm.check_pose(stew, lim, P_star, gate_condition=True)
    traj = adm.check_trajectory(stew, lim, P_now, P_star, 40)
    if not chk["feasible"] or not traj["feasible"]:
        return hold("cible ou trajectoire P11 inadmissible", {"pose": chk, "trajectory": traj})
    target = {"B_T_P_target": P_star, "horn_delta_deg_by_servo": chk["horn_deg"],
              "firmware_pose": adm.pose_to_firmware(P_star, home), "trajectory_steps": traj["n_steps"],
              "trajectory_worst_margin": traj["worst_margin"], "condition": chk["condition"]}
    guard.last_action = "P11"
    return res, adm.build_command(action="P11", target=target, reason="trajectoire admissible selon le modèle",
                                  advisory=adv, **cmd_kw)
