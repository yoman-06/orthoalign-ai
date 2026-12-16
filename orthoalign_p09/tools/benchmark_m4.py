#!/usr/bin/env python3
"""M4 - Benchmark SYN de la chaîne de consignes (aucun M3T, aucune image).

Mesure, par classe et par cas (rejets compris) : action, motif, marge, répartition chariot/Z/P11 ;
boucle fermée simulée ; propagation de l'erreur d'estimation ; temps cold/hot.
TOUT est SYN : bruits et plantes sont des fixtures déclarées, pas des mesures du banc.
Le raffinement M3T et les gains/pertes RGB sont NON EXÉCUTÉS (kit, GL et données absents).
"""
from __future__ import annotations

import argparse
import json
import math
import statistics
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from calibration.rig_to_base import REPO_ROOT, dump_doc, inv_se3, make_T, rpy_to_R, load_doc  # noqa: E402
from control import admissibility as adm  # noqa: E402
from control import split as sp  # noqa: E402
from control import targets as tg  # noqa: E402

GATES = adm.Gates()
H_GOOD = np.diag(1 / np.array(GATES.scales) ** 2)          # FIXTURE : bien conditionné (variables normalisées)
H_ROLL0 = H_GOOD.copy(); H_ROLL0[3, 3] = 1e-12 * H_ROLL0[3, 3]   # FIXTURE : roll indiscernable


def est_ok(**over):
    e = {"residual_px": {k: 0.8 for k in ("F1_Top", "F1_Side", "F2_Top", "F2_Side")},
         "iou_by_view": {"Top": 0.9, "Side": 0.9}, "visibility": {"Top": 0.9, "Side": 0.9}, "H": H_GOOD,
         "stability": {"mm": 0.1, "deg": 0.1}, "score_gap": 0.3, "class_ok": True, "stale": False}
    e.update(over)
    return e


def make_scenario(stew, class_id, Et_mm, Er_deg, mount_deg=(0.0, 0.0), plat_off_mm=(0, 0, 0)):
    """Plateforme au home (+ décalage), erreur relative désirée E_des dans F2 : A = D E inv(Gc)."""
    Gc = tg.load_golden(class_id, allow_sim=True).Gc
    M2, _ = tg.mount_M2(math.radians(mount_deg[1]), allow_sim=True)
    P = stew.B_T_P_home.copy(); P[:3, 3] += np.array(plat_off_mm) * 1e-3
    D = P @ M2
    E = make_T(rpy_to_R(*np.radians(Er_deg)), np.array(Et_mm) * 1e-3)
    A = D @ E @ inv_se3(Gc)
    return {"class_id": class_id, "mount_deg": list(mount_deg), "B_T_F1": A, "B_T_F2": D}


CASES = {
    "identite": dict(Et=(0, 0, 0), Er=(0, 0, 0)),
    "petite_erreur_2mm_1deg": dict(Et=(2, -1, 1.5), Er=(1, .5, .8)),
    "X_plus_14mm_chariot": dict(Et=(14, 0, 0), Er=(0, 0, 0)),
    "X_moins_14mm_chariot": dict(Et=(-14, 0, 0), Er=(0, 0, 0)),
    "Z_30mm_manuel": dict(Et=(0, 0, 30), Er=(0, 0, 0)),
    "rotation_25deg_hors_course": dict(Et=(0, 0, 0), Er=(25, 0, 0)),
    "X_80mm_hors_course": dict(Et=(80, 0, 0), Er=(0, 0, 0)),
    "montage_180deg": dict(Et=(2, -1, 1.5), Er=(1, .5, .8), mount=(0, 180)),
    "roll_indiscernible": dict(Et=(2, -1, 1.5), Er=(1, .5, .8), est=dict(H=H_ROLL0)),
    "iou_faible_occlusion": dict(Et=(2, -1, 1.5), Er=(1, .5, .8), est=dict(iou_by_view={"Top": 0.9, "Side": 0.3}, visibility={"Top": 0.9, "Side": 0.2})),
    "residu_eleve": dict(Et=(2, -1, 1.5), Er=(1, .5, .8), est=dict(residual_px={"F1_Top": 0.8, "F1_Side": 9.0, "F2_Top": 0.8, "F2_Side": 0.8})),
    "donnee_perimee": dict(Et=(2, -1, 1.5), Er=(1, .5, .8), est=dict(stale=True)),
    "classes_incompatibles": dict(Et=(2, -1, 1.5), Er=(1, .5, .8), est=dict(class_ok=False)),
    "ecart_score_faible": dict(Et=(2, -1, 1.5), Er=(1, .5, .8), est=dict(score_gap=0.001)),
    "estimation_instable": dict(Et=(2, -1, 1.5), Er=(1, .5, .8), est=dict(stability={"mm": 4.0, "deg": 3.0})),
    "donnees_reelles_manquantes": dict(Et=(2, -1, 1.5), Er=(1, .5, .8), real=True),
}


def run_cases(stew, lim) -> dict:
    out = {}
    for cid in (0, 1, 2):
        for name, c in CASES.items():
            hyp = make_scenario(stew, cid, c["Et"], c["Er"], c.get("mount", (0, 0)))
            real = c.get("real", False)
            res, cmd = sp.decide_step(hyp, est_ok(**c.get("est", {})), pair_id=f"SYN_{name}", cal_id="SYN", source="SYN",
                                      now_ns=10**9, obs_ts_ns=10**9, guard=adm.ClosedLoopGuard(), stew=stew,
                                      lim=None if real else lim, allow_sim=not real, sim_assume_s7=True)
            spl = (cmd.get("advisory") or {}).get("split") or {}
            out[f"{cid}:{name}"] = {"class_id": cid, "case": name, "action": cmd["action"], "result_status": res["status"],
                                    "reason": cmd["reason"][:160], "d_mm": None if spl.get("d_m") is None else spl["d_m"] * 1e3,
                                    "manual_dz_mm": None if spl.get("manual_dz_m") is None else spl["manual_dz_m"] * 1e3,
                                    "trajectory_margin": (cmd.get("target") or {}).get("trajectory_worst_margin")}
    return out


def closed_loop(stew, lim, class_id, seed, n_iter=6, noise_t_mm=0.3, noise_r_deg=0.2, exec_t_mm=0.2, exec_r_deg=0.1) -> dict:
    """Plante SYN idéale (mouvements exécutés + bruits déclarés) : arrêt, observation neuve, ré-estimation."""
    rng = np.random.default_rng(seed)
    Gc = tg.load_golden(class_id, allow_sim=True).Gc
    M2, _ = tg.mount_M2(0.0, allow_sim=True)
    Et = rng.uniform(-6, 6, 3); Er = rng.uniform(-2.5, 2.5, 3)
    hyp = make_scenario(stew, class_id, Et, Er)
    A, D = hyp["B_T_F1"], hyp["B_T_F2"]
    noisy = lambda T, st, sr: T @ make_T(rpy_to_R(*np.radians(rng.normal(0, sr, 3))), rng.normal(0, st, 3) * 1e-3)
    g = adm.ClosedLoopGuard(max_iter=n_iter); t_ns = 10**9; ends = "?"
    trace = []
    for it in range(n_iter + 2):
        hyp_o = {"class_id": class_id, "mount_deg": [0.0, 0.0], "B_T_F1": noisy(A, noise_t_mm, noise_r_deg),
                 "B_T_F2": noisy(D, noise_t_mm, noise_r_deg)}
        res, cmd = sp.decide_step(hyp_o, est_ok(), pair_id=f"SYN_loop{seed}", cal_id="SYN", source="SYN", now_ns=t_ns,
                                  obs_ts_ns=t_ns, guard=g, stew=stew, lim=lim, allow_sim=True, sim_assume_s7=True,
                                  tol_mm=2.0, tol_deg=2.0)
        trace.append(cmd["action"])
        if cmd["action"] in ("DONE", "HOLD"):
            ends = cmd["action"] + ": " + cmd["reason"][:70]; break
        if cmd["action"] == "CARRIAGE_X":
            A = noisy(tg.Tx(cmd["target"]["delta_X_B_m"]) @ A, exec_t_mm, exec_r_deg)
        else:
            D = noisy(cmd["target"]["B_T_P_target"] @ M2, exec_t_mm, exec_r_deg)
        t_ns += 3_000_000_000; g.motion_done(t_ns - 1_000_000_000)
    E_true = tg.relative_error(A, D, Gc)
    e_mm = float(np.linalg.norm(E_true[:3, 3]) * 1e3); e_deg = math.degrees(float(np.linalg.norm(tg.log_so3(E_true[:3, :3]))))
    return {"class_id": class_id, "seed": seed, "actions": trace, "end": ends, "final_err_mm": e_mm, "final_err_deg": e_deg,
            "init_err_mm": float(np.linalg.norm(Et)), "init_err_deg": float(np.linalg.norm(Er))}


def propagation(stew) -> dict:
    """Sensibilité analytique : erreur d'estimation de 1 deg / 1 mm -> erreur sur P_star (mm)."""
    out = {}
    for cid in (0, 1, 2):
        Gc = tg.load_golden(cid, allow_sim=True).Gc
        M2, _ = tg.mount_M2(0.0, allow_sim=True)
        hyp = make_scenario(stew, cid, (0, 0, 0), (0, 0, 0)); A, D = hyp["B_T_F1"], hyp["B_T_F2"]
        base = tg.compute_targets(A, D, Gc, M2)["B_T_P_star"]
        row = {}
        for ax, n in enumerate("xyz"):
            w = np.zeros(3); w[ax] = math.radians(1)
            Ar = A @ make_T(rpy_to_R(*w), [0, 0, 0])
            row[f"F1_rot_1deg_about_{n}_to_Pstar_mm"] = float(np.linalg.norm(tg.compute_targets(Ar, D, Gc, M2)["B_T_P_star"][:3, 3] - base[:3, 3]) * 1e3)
        for ax, n in enumerate("xyz"):
            t = np.zeros(3); t[ax] = 1e-3
            row[f"F1_trans_1mm_{n}_to_Pstar_mm"] = float(np.linalg.norm(tg.compute_targets(A @ make_T(np.eye(3), t), D, Gc, M2)["B_T_P_star"][:3, 3] - base[:3, 3]) * 1e3)
        M2e = M2 @ make_T(np.eye(3), [1e-3, 0, 0])
        row["M2_trans_error_1mm_to_Pstar_mm"] = float(np.linalg.norm(tg.compute_targets(A, D, Gc, M2e)["B_T_P_star"][:3, 3] - base[:3, 3]) * 1e3)
        row["lever_arm_Gc_mm"] = float(np.linalg.norm(Gc[:3, 3]) * 1e3)
        out[str(cid)] = row
    return out


def timing(stew, lim) -> dict:
    t0 = time.perf_counter(); s2 = adm.Stewart(); l2 = adm.load_limits(allow_sim=True)
    hyp = make_scenario(s2, 0, (2, -1, 1.5), (1, .5, .8))
    sp.decide_step(hyp, est_ok(), pair_id="t", cal_id="t", source="SYN", now_ns=10**9, obs_ts_ns=10**9,
                   guard=adm.ClosedLoopGuard(), stew=s2, lim=l2, allow_sim=True, sim_assume_s7=True)
    cold = (time.perf_counter() - t0) * 1e3
    ts = []
    for _ in range(15):
        t0 = time.perf_counter()
        sp.decide_step(hyp, est_ok(), pair_id="t", cal_id="t", source="SYN", now_ns=10**9, obs_ts_ns=10**9,
                       guard=adm.ClosedLoopGuard(), stew=stew, lim=lim, allow_sim=True, sim_assume_s7=True)
        ts.append((time.perf_counter() - t0) * 1e3)
    return {"cold_ms_incl_init": cold, "hot_median_ms": statistics.median(ts), "hot_p95_ms": float(np.percentile(ts, 95))}


def ik_vs_firmware(stew, lim) -> dict:
    """Cohérence de CONCEPTION : enveloppes mono-axe de mon IK (limite palonnier 43 deg) vs firmware_single_axis_test."""
    ws = load_doc(REPO_ROOT / "config" / "workspace.yaml")["firmware_single_axis_test"]
    keys = ["X_m", "Y_m", "Z_m", "roll_rad", "pitch_rad", "yaw_rad"]

    def maxd(axis, sign):
        lo, hi = 0.0, 0.1 if axis < 3 else 1.0
        for _ in range(40):
            mid = (lo + hi) / 2
            cmd = dict.fromkeys(keys, 0.0); cmd[keys[axis]] = sign * mid
            ok = adm.check_pose(stew, lim, adm.firmware_to_pose(cmd, stew.B_T_P_home))["feasible"]
            lo, hi = (mid, hi) if ok else (lo, mid)
        return round(lo * (1e3 if axis < 3 else 180 / math.pi), 1)
    return {"axes": ws["axes"], "firmware_plus": ws["plus"], "model_plus": [maxd(i, 1) for i in range(6)],
            "firmware_minus": ws["minus_magnitudes"], "model_minus": [maxd(i, -1) for i in range(6)],
            "note": "écarts 10-20 % non expliqués ; home/polarités réels requis avant tout usage physique"}


def summarize(cases: dict) -> dict:
    per = {}
    for k, v in cases.items():
        d = per.setdefault(str(v["class_id"]), {})
        d[v["action"]] = d.get(v["action"], 0) + 1
    return per


def write_md(rep: dict, path: Path):
    L = ["# M4 - benchmark SYN (aucune mesure réelle)\n", "| Cas | " + " | ".join(f"classe {c}" for c in (0, 1, 2)) + " |", "|---|---|---|---|"]
    for name in CASES:
        row = [rep["cases"][f"{c}:{name}"] for c in (0, 1, 2)]
        L.append(f"| {name} | " + " | ".join(r["action"] + (f" (d={r['d_mm']:.0f} mm)" if r["d_mm"] else "") for r in row) + " |")
    path.write_text("\n".join(L) + "\n", encoding="utf-8")


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--out", default=str(REPO_ROOT / "reports/M4")); ap.add_argument("--seeds", type=int, default=10)
    a = ap.parse_args(argv)
    stew = adm.Stewart(); lim = adm.load_limits(allow_sim=True)
    cases = run_cases(stew, lim)
    loops = [closed_loop(stew, lim, c, s) for c in (0, 1, 2) for s in range(a.seeds)]
    per_class_loop = {}
    for c in (0, 1, 2):
        L = [x for x in loops if x["class_id"] == c]
        per_class_loop[str(c)] = {"n": len(L), "done": sum(x["end"].startswith("DONE") for x in L),
                                  "hold": sum(x["end"].startswith("HOLD") for x in L),
                                  "final_err_mm_p95": float(np.percentile([x["final_err_mm"] for x in L], 95)),
                                  "final_err_mm_max": max(x["final_err_mm"] for x in L),
                                  "final_err_deg_p95": float(np.percentile([x["final_err_deg"] for x in L], 95)),
                                  "final_err_deg_max": max(x["final_err_deg"] for x in L),
                                  "within_3mm_5deg": sum(x["final_err_mm"] < 3 and x["final_err_deg"] < 5 for x in L),
                                  "hold_reasons": sorted({x["end"] for x in L if x["end"].startswith("HOLD")})}
    rep = {"status": "SYN", "disclaimer": "Fixtures SYN : ni M3T, ni images, ni mesures. Valide la logique de consigne, pas le banc.",
           "m3t_refinement": "NOT_RUN : vendor/m3t-kit, maillages OBJ, data/SYN/wide/rgb et contexte Jetson absents",
           "rgb_gain_loss_before_after_m3t": "NOT_RUN", "cases": cases, "cases_summary": summarize(cases),
           "closed_loop": {"tolerance": "DONE si erreur <2 mm et <2 deg (au-dessus du plancher de bruit ~1-2 mm, PROPOSÉ)", "noise_fixture": "obs 0.3 mm/0.2 deg, exécution 0.2 mm/0.1 deg (SYN, déclaré)", "per_class": per_class_loop,
                           "runs": loops},
           "propagation": propagation(stew), "timing_control_chain": timing(stew, lim), "ik_vs_firmware_single_axis": ik_vs_firmware(stew, lim)}
    out = Path(a.out); out.mkdir(parents=True, exist_ok=True)
    dump_doc(out / "benchmark_m4.json", rep, overwrite=True); write_md(rep, out / "benchmark_m4_cases.md")
    print(json.dumps({"cases_summary": rep["cases_summary"], "closed_loop": per_class_loop, "timing": rep["timing_control_chain"]}, indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main())
