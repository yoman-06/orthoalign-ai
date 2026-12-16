"""coarse/search.py — initialisation 6D à grande distance : graines, recherche, raffinement, décision HOLD.

Entrée : runs/<id>/pair.json + runs/<id>/observations.json (masques GT, perturbés ou YOLO). Sortie :
runs/<id>/candidates.json (plusieurs hypothèses concurrentes ordonnées, motifs dans `reason`).

Modèle de pose
  F1 = G1(x, z) @ Rx(r1)   : pince gauche fixe ; seuls X et Z libres (rotations et Y nominaux SIM_BASELINE) ;
                             r1 dans {0, pi} (branche de montage composée localement).
  F2 = pose libre SE(3) ; branche de montage r2 dans {0, pi} : P = F2 @ inv(Tx(0.002) @ Rx(r2)). Le montage n'agit
       sur l'image que par le mors mobile (occultation) : c'est ce qui permet de l'observer.
Aucune étiquette vraie ni fichier gt/ n'est lu. Les seuils de décision sont des constantes fixées a priori
(DECISION), jamais ajustées sur le GT.
Fonction dépendant d'un champ « réel » null : refusée (voir real_inputs_check).
"""
from __future__ import annotations

import argparse
import json
import math
import os
import sys
import time
import zlib
from contextlib import contextmanager
from dataclasses import dataclass, field
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np
import yaml
from PIL import Image
from scipy import ndimage as ndi

ROOT_DEFAULT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT_DEFAULT))
from geometry import project as gp  # noqa: E402
from coarse import score as sco  # noqa: E402
from coarse import triangulate as tri  # noqa: E402

VIEWS = ("Top", "Side")
PI = math.pi

DECISION = {   # constantes de production, fixées a priori
    "min_score": 0.85, "min_iou": 0.85, "min_margin": 0.02, "min_jac_ratio": 0.03,
    "min_visibility": 0.5, "min_stability": 0.66, "max_platform_tilt_deg": 45.0,
    "class_conf": 0.5, "distinct_mm": 3.0, "distinct_deg": 5.0,
}


@dataclass
class Params:
    f_low: int = 4
    f_mid: int = 2
    n_rand_rot: int = 24
    roll_samples: int = 12
    top_n: int = 4
    k_out: int = 8
    refine_full_n: int = 1
    seed: int = 7
    max_evals_refine: int = 90
    stability_draws: int = 3


# ------------------------------------------------------------------------------------ chrono
class Timers:
    """Temps CPU (process_time) et mur par étape ; GPU : null (aucun GPU utilisé dans cette étape)."""

    def __init__(self):
        self.t: Dict[str, Dict[str, float]] = {}

    @contextmanager
    def stage(self, name):
        c0, w0 = time.process_time(), time.perf_counter()
        try:
            yield
        finally:
            d = self.t.setdefault(name, {"cpu_s": 0.0, "wall_s": 0.0, "gpu_s": None, "calls": 0})
            d["cpu_s"] += time.process_time() - c0
            d["wall_s"] += time.perf_counter() - w0
            d["calls"] += 1

    def export(self):
        return {k: {"cpu_s": round(v["cpu_s"], 4), "wall_s": round(v["wall_s"], 4), "gpu_s": v["gpu_s"],
                    "calls": v["calls"]} for k, v in self.t.items()}


# ------------------------------------------------------------------------------------ outils
def rodrigues(w) -> np.ndarray:
    th = float(np.linalg.norm(w))
    if th < 1e-12:
        return np.eye(3)
    k = np.asarray(w) / th
    Kx = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + math.sin(th) * Kx + (1 - math.cos(th)) * Kx @ Kx


def geodesic_deg(R1, R2) -> float:
    c = (np.trace(R1.T @ R2) - 1) / 2
    return math.degrees(math.acos(max(-1.0, min(1.0, c))))


def pose_distance(A, B) -> Tuple[float, float]:
    return float(np.linalg.norm(A[:3, 3] - B[:3, 3]) * 1000), geodesic_deg(A[:3, :3], B[:3, :3])


def apply_local(X: np.ndarray, d6) -> np.ndarray:
    """Translation dans B (d6[:3], m) et rotation locale (d6[3:], vecteur rotation rad, à droite)."""
    Y = X.copy()
    Y[:3, 3] += d6[:3]
    Y[:3, :3] = X[:3, :3] @ rodrigues(d6[3:])
    return Y


def rot_about(axis, ang) -> np.ndarray:
    return rodrigues(np.asarray(axis, float) / np.linalg.norm(axis) * ang)


def align_vectors(u, v) -> np.ndarray:
    u, v = u / np.linalg.norm(u), v / np.linalg.norm(v)
    c = float(u @ v)
    if c < -1 + 1e-9:
        p = np.cross(u, [1, 0, 0])
        if np.linalg.norm(p) < 1e-6:
            p = np.cross(u, [0, 1, 0])
        return rot_about(p, PI)
    w = np.cross(u, v)
    return rodrigues(w / max(np.linalg.norm(w), 1e-12) * math.atan2(np.linalg.norm(w), c)) if np.linalg.norm(w) > 1e-12 else np.eye(3)


def random_rotations(n, rng) -> List[np.ndarray]:
    out = []
    for _ in range(n):
        q = rng.normal(size=4)
        q /= np.linalg.norm(q)
        a, b, c, d = q
        out.append(np.array([[1 - 2 * (c * c + d * d), 2 * (b * c - a * d), 2 * (b * d + a * c)],
                             [2 * (b * c + a * d), 1 - 2 * (b * b + d * d), 2 * (c * d - a * b)],
                             [2 * (b * d - a * c), 2 * (c * d + a * b), 1 - 2 * (b * b + c * c)]]))
    return out


def mesh_axis_centroid(V: np.ndarray):
    c = V.mean(0)
    w, E = np.linalg.eigh(np.cov((V - c).T))
    return E[:, 2], c


def pattern_search(fn, x0, steps, levels, max_evals, shrink=0.5):
    x, fx, evals = np.array(x0, float), fn(np.array(x0, float)), 1
    steps = np.array(steps, float)
    for _ in range(levels):
        improved = True
        while improved and evals < max_evals:
            improved = False
            for i in range(len(x)):
                for sgn in (1.0, -1.0):
                    y = x.copy()
                    y[i] += sgn * steps[i]
                    fy = fn(y)
                    evals += 1
                    if fy > fx + 1e-9:
                        x, fx, improved = y, fy, True
                        break
        steps = steps * shrink
    return x, fx, evals


def centroid_of(m):
    c = tri.mask_centroid(m)
    return c


def centroid_shift(sc: sco.Scorer, R, rid, role, dims=(0, 1, 2)) -> Optional[np.ndarray]:
    """Correction du biais de centroïde : déplacement B minimisant l'écart des centroïdes visibles (2 vues, 4 équations)."""
    A, b = [], []
    for v in VIEWS:
        sil = R[v]["id_map"] == rid
        if not sil.any() or not sc.obs[v][role].any():
            return None
        cr, co = centroid_of(sil), centroid_of(sc.obs[v][role])
        z = float(np.median(R[v]["depth_m"][sil]))
        K, T = sc.views[v]["K"], sc.views[v]["B_T_C"]
        Rcb = T[:3, :3].T
        A += [Rcb[0, list(dims)], Rcb[1, list(dims)]]
        b += [(co[0] - cr[0]) * z / K[0, 0], (co[1] - cr[1]) * z / K[1, 1]]
    d, *_ = np.linalg.lstsq(np.array(A), np.array(b), rcond=None)
    out = np.zeros(3)
    out[list(dims)] = d
    return out


# ------------------------------------------------------------------------------------ entrées
def real_inputs_check(source: str, cfg: Dict) -> Optional[str]:
    """Un champ réel null interdit la fonction qui en dépend : hors SYN, les contraintes F1 (X,Z + rotations nominales)
    exigent F1_mount_datum mesuré ; null => refus."""
    if str(source).upper() == "SYN":
        return None
    if cfg["mounts"]["real"].get("F1_mount_datum") is None:
        return "REAL_F1_MOUNT_DATUM_NULL"
    return None


def load_masks(root: Path, obs: Dict, pair: Dict):
    """Retourne (instances par vue [liste de dict avec masque], erreurs). Aucun masque inventé."""
    out, errs = {}, []
    for v in VIEWS:
        W, H = pair["views"][v]["size_px"]
        lst = []
        for inst in obs["views"][v]["instances"]:
            p = root / inst["mask_png"]
            if not p.is_file():
                errs.append(f"MASK_MISSING:{v}:{inst['mask_png']}")
                continue
            m = np.asarray(Image.open(p).convert("L")) > 0
            if m.shape != (H, W):
                errs.append(f"MASK_SIZE:{v}:{inst['mask_png']}")
                continue
            if not m.any():
                errs.append(f"MASK_EMPTY:{v}:{inst['mask_png']}")
                continue
            lst.append({**inst, "mask": m})
        out[v] = lst
    return out, errs


def decide_classes(by_role: Dict[str, Dict[str, Dict]], conf: float):
    """Classes par fragment puis par paire. Retourne (class_id|None, status|None, reasons)."""
    reasons, frag = [], {}
    for role in ("F1", "F2"):
        t, s = by_role[role]["Top"], by_role[role]["Side"]
        if t["class_id"] != s["class_id"]:
            if min(t["score"], s["score"]) >= conf:
                reasons.append(f"CLASS_VIEW_DISAGREEMENT:{role}")
            else:
                reasons.append(f"CLASS_UNCERTAIN:{role}")
            frag[role] = (t if t["score"] >= s["score"] else s)["class_id"], False
        else:
            frag[role] = t["class_id"], min(t["score"], s["score"]) >= conf
            if not frag[role][1]:
                reasons.append(f"CLASS_UNCERTAIN:{role}")
    (c1, ok1), (c2, ok2) = frag["F1"], frag["F2"]
    if c1 != c2:
        if ok1 and ok2:
            return None, "TYPE_INVALID", ["TYPE_INVALID:CLASS_DISPARITY"] + reasons
        reasons.append("CLASS_DISPARITY_UNRELIABLE")
        sc1 = max(by_role["F1"][v]["score"] for v in VIEWS)
        sc2 = max(by_role["F2"][v]["score"] for v in VIEWS)
        return (c1 if sc1 >= sc2 else c2), "HOLD", reasons
    return c1, ("HOLD" if reasons else None), reasons


# ----------------------------------------------------------------------------------- recherche
class Problem:
    """Contexte de recherche pour une paire : scorers multi-résolution + géométrie des graines."""

    def __init__(self, root, pair, inst, roles, cls, store, params: Params, timers: Timers):
        self.views = {v: {"K": np.array(pair["views"][v]["K"], float), "size_px": pair["views"][v]["size_px"],
                          "B_T_C": gp.as_T(pair["views"][v]["B_T_C"], f"{v}.B_T_C")} for v in VIEWS}
        self.masks = {v: {r: inst[v][roles[r][v]]["mask"] for r in ("F1", "F2")} for v in VIEWS}
        self.cls, self.p, self.tm = cls, params, timers
        self.bones = store.bones(cls)
        self.occ = store.occluders()
        self.sc = {f: sco.Scorer(self.views, self.masks, self.bones, self.occ, f) for f in (params.f_low, params.f_mid, 1)}
        self.V1, self.V2 = self.bones["T01"][0], self.bones["T02"][0]
        self.u1, self.m1 = mesh_axis_centroid(self.V1)
        self.u2, self.m2 = mesh_axis_centroid(self.V2)
        self.n_scores = 0

    def geo(self, role):
        m = {v: self.masks[v][role] for v in VIEWS}
        return tri.fragment_geometry(self.views, m)

    def G1_nominal_x_z(self, cfg_nominal):
        return cfg_nominal


def F1_pose(x, z, r1):
    G = np.eye(4)
    G[0, 3], G[2, 3] = x, z
    return G @ gp.rx(r1)


def search_F1(P: Problem, g1: Dict, bounds_x=(-0.55, -0.15), bounds_z=(-0.08, 0.08)) -> List[Dict]:
    """Branches r1 in {0,pi} : X,Z libres (Y=0, rotations nominales). Retourne une liste triée de {r1,F1,score}."""
    out = []
    c = g1["centroid_tri"]["point"]
    lo = P.sc[P.p.f_low]
    for r1 in (0.0, PI):
        Rm = gp.rx(r1)[:3, :3]
        t0 = c - Rm @ P.m1
        x, z = float(t0[0]), float(t0[2])
        for _ in range(3):                                    # correction du biais de centroïde (rendu bas-res)
            R = lo.render(F1_pose(x, z, r1), np.eye(4), r1, 0.0, parts=("T01",))
            d = centroid_shift(lo, R, 1, "F1", dims=(0, 2))
            if d is None:
                break
            x, z = x + d[0], z + d[2]
        x, z = float(np.clip(x, *bounds_x)), float(np.clip(z, *bounds_z))
        parts = ("T01", "Banc")
        for f, steps, lev in ((P.p.f_low, (0.006, 0.006), 3), (P.p.f_mid, (0.002, 0.002), 2), (1, (0.001, 0.001), 2)):
            sc = P.sc[f]
            fn = lambda q: sc.score(F1_pose(q[0], q[1], r1), np.eye(4), r1, 0.0, roles=("F1",), parts=parts)
            q, s, _ = pattern_search(fn, [x, z], steps, lev, 60)
            x, z = float(q[0]), float(q[1])
        s = P.sc[1].score(F1_pose(x, z, r1), np.eye(4), r1, 0.0, roles=("F1",), parts=parts)
        out.append({"r1": r1, "F1": F1_pose(x, z, r1), "score_f1": float(s)})
    out.sort(key=lambda d: -d["score_f1"])
    return out


def seed_rotations(P: Problem, g2: Dict, rng) -> List[np.ndarray]:
    """Rotations candidates de F2 : alignement de l'axe principal du maillage sur l'axe 3D observé (deux signes) x
    rolls régulièrement répartis, plus échantillons uniformes de SO(3) (poses hors voisinage du home)."""
    rots = []
    ax = g2.get("axis")
    if ax and ax.get("dir") is not None:
        a = ax["dir"]
        for sign in (1.0, -1.0):
            R0 = align_vectors(P.u2, sign * a)
            for k in range(P.p.roll_samples):
                rots.append(rot_about(a, 2 * PI * k / P.p.roll_samples) @ R0)
    rots += random_rotations(P.p.n_rand_rot, rng)
    return rots


def sample_F2(P: Problem, F1, r1, g2, rng) -> List[Dict]:
    """Échantillonne les poses de F2 (rotations x translation bias-corrigée) à basse résolution, deux montages r2."""
    lo = P.sc[P.p.f_low]
    c = g2["centroid_tri"]["point"]
    pool = []
    for R in seed_rotations(P, g2, rng):
        t = c - R @ P.m2
        X = np.eye(4)
        X[:3, :3], X[:3, 3] = R, t
        ok = True
        for _ in range(2):
            Rr = lo.render(F1, X, r1, 0.0, parts=("T02",))
            d = centroid_shift(lo, Rr, 2, "F2")
            if d is None:
                ok = False
                break
            X[:3, 3] += d
        if not ok:
            continue
        for r2 in (0.0, PI):
            s = lo.score(F1, X, r1, r2, roles=("F2",))
            P.n_scores += 1
            pool.append({"X": X.copy(), "r2": r2, "score": float(s)})
    return pool


def distinct_poses(A, B) -> bool:
    mm, dg = pose_distance(A, B)
    return mm > DECISION["distinct_mm"] * 2 or dg > DECISION["distinct_deg"] * 2


def nms(pool: List[Dict], n: int) -> List[Dict]:
    keep = []
    for e in sorted(pool, key=lambda e: -e["score"]):
        if all(distinct_poses(e["X"], k["X"]) for k in keep):
            keep.append(e)
        if len(keep) >= n:
            break
    return keep


def refine_F2(P: Problem, F1, r1, X, r2) -> Tuple[np.ndarray, float]:
    """Raffinement SE(3) par recherche par motifs (basse -> mi -> pleine résolution)."""
    cur = X.copy()
    for f, st_t, st_r, lev in ((P.p.f_mid, 0.006, math.radians(6), 3), (P.p.f_mid, 0.002, math.radians(2), 2)):
        sc = P.sc[f]
        base = cur
        fn = lambda d: sc.score(F1, apply_local(base, d), r1, r2, roles=("F2",))
        d, s, _ = pattern_search(fn, np.zeros(6), [st_t] * 3 + [st_r] * 3, lev, P.p.max_evals_refine)
        cur = apply_local(base, d)
    return cur, P.sc[1].score(F1, cur, r1, r2, roles=("F2",))


def polish_full(P: Problem, F1, r1, X, r2):
    sc = P.sc[1]
    base = X
    fn = lambda d: sc.score(F1, apply_local(base, d), r1, r2, roles=("F2",))
    d, s, _ = pattern_search(fn, np.zeros(6), [0.001] * 3 + [math.radians(0.8)] * 3, 2, 40)
    return apply_local(base, d), s


# ------------------------------------------------------------------------------ observabilité
def jacobian_ratio(P: Problem, F1, r1, X, r2, f=None) -> Dict:
    """Rang du Jacobien normalisé : silhouettes floutées de F2 (2 vues) dérivées par différences centrées selon
    6 pas (3 mm / 3 deg) ; rapport sigma_min/sigma_max et rang numérique (seuil DECISION.min_jac_ratio)."""
    sc = P.sc[f or P.p.f_mid]
    steps = [0.003] * 3 + [math.radians(3)] * 3

    def feat(Xp):
        R = sc.render(F1, Xp, r1, r2)
        return np.concatenate([ndi.gaussian_filter((R[v]["id_map"] == 2).astype(float), 1.5).ravel() for v in VIEWS])
    cols = []
    for i in range(6):
        d = np.zeros(6)
        d[i] = steps[i]
        cols.append((feat(apply_local(X, d)) - feat(apply_local(X, -d))) / 2.0)
    J = np.array(cols).T
    s = np.linalg.svd(J, compute_uv=False)
    ratio = float(s[-1] / s[0]) if s[0] > 0 else 0.0
    return {"sigma_ratio": ratio, "rank": int((s / max(s[0], 1e-12) > DECISION["min_jac_ratio"]).sum()),
            "singular_values": [float(x) for x in s]}


def symmetry_alternatives(X, V, centroid) -> List[Tuple[str, np.ndarray]]:
    """Poses alternatives par rotation de pi autour des axes locaux (à travers le centroïde du maillage)."""
    out = []
    for name, ax in (("roll_pi", [1, 0, 0]), ("flip_y_pi", [0, 1, 0]), ("flip_z_pi", [0, 0, 1])):
        Rl = rot_about(ax, PI)
        Y = X.copy()
        Y[:3, :3] = X[:3, :3] @ Rl
        Y[:3, 3] = X[:3, :3] @ (centroid - Rl @ centroid) + X[:3, 3]
        out.append((name, Y))
    return out


def platform_tilt_deg(F2, r2) -> float:
    Pm = F2 @ gp.inv_T(gp.M2_matrix(r2))
    return geodesic_deg(np.eye(3), Pm[:3, :3])


# -------------------------------------------------------------------------------- pipeline
def solve_candidates(root: Path, pair: Dict, obs: Dict, store: sco.MeshStore, cfg: Dict,
                     params: Params = Params(), pair_dir_seed: Optional[str] = None) -> Dict:
    """Construit candidates.json (dict). N'ouvre jamais gt/ ; les graines viennent des masques et des caméras."""
    tm = Timers()
    seed = params.seed ^ zlib.crc32(str(pair["pair_id"]).encode())
    rng = np.random.default_rng(seed)
    doc = {"schema_version": "1.0", "pair_id": pair["pair_id"], "calibration_id": pair["calibration_id"],
           "status": "HOLD", "class_id": None, "reason": [], "hypotheses": [],
           "inputs": {"observations_source": obs.get("source"), "model_id": obs.get("model_id")},
           "executable": False, "params": {k: getattr(params, k) for k in params.__dataclass_fields__}}

    def finish(status, reasons, extra=None):
        doc["status"], doc["reason"] = status, list(dict.fromkeys(reasons))
        doc["timing"] = tm.export()
        if extra:
            doc.update(extra)
        return doc

    with tm.stage("load"):
        bad = real_inputs_check(pair.get("source", ""), cfg)
        if bad:
            return finish("HOLD", [bad])
        inst, errs = load_masks(root, obs, pair)
    if errs:
        return finish("REJECTED", [":".join(e.split(":")[:2]) for e in errs])
    if any(len(inst[v]) < 2 for v in VIEWS):
        return finish("REJECTED", [f"INSTANCE_COUNT:{v}:{len(inst[v])}" for v in VIEWS if len(inst[v]) < 2])
    extra = []
    for v in VIEWS:                                    # détections en trop (ex. YOLO) : on garde les 2 meilleures, HOLD
        if len(inst[v]) > 2:
            inst[v] = sorted(inst[v], key=lambda i: -i["score"])[:2]
            extra.append(f"EXTRA_INSTANCES:{v}")
    views = {v: {"K": np.array(pair["views"][v]["K"], float), "B_T_C": gp.as_T(pair["views"][v]["B_T_C"])} for v in VIEWS}
    with tm.stage("associate"):
        asg = tri.associate(views, {v: [i["mask"] for i in inst[v]] for v in VIEWS})
    if not asg["ok"]:
        return finish("REJECTED", [asg["reason"]])
    roles = asg["roles"]
    doc["roles"] = {v: {r: inst[v][roles[r][v]]["instance_id"] for r in ("F1", "F2")} for v in VIEWS}
    doc["association"] = {k: asg[k] for k in ("ambiguous", "pairing_cost_m", "ratio", "x_separation_m")}
    by_role = {r: {v: inst[v][roles[r][v]] for v in VIEWS} for r in ("F1", "F2")}
    cls, st, reasons = decide_classes(by_role, DECISION["class_conf"])
    doc["class_id"] = cls
    if st == "TYPE_INVALID":
        return finish("TYPE_INVALID", reasons)
    hold_reasons = list(reasons) + extra
    if asg["ambiguous"]:
        hold_reasons.append("ROLE_UNCERTAIN")
    if store.bones(cls) is None:
        return finish("REJECTED", [f"MESH_MISSING:class{cls}"] + [f"missing:{m}" for m in store.missing])

    with tm.stage("seeds"):
        P = Problem(root, pair, inst, roles, cls, store, params, tm)
        g1, g2 = P.geo("F1"), P.geo("F2")
        if not (g1["valid"] and g2["valid"]):
            return finish("REJECTED", ["TRIANGULATION_FAILED"])
        doc["triangulation"] = {"F1_ray_distance_m": g1["centroid_tri"]["ray_distance"],
                                "F2_ray_distance_m": g2["centroid_tri"]["ray_distance"],
                                "F2_ray_cond": g2["centroid_tri"]["cond"],
                                "F2_axis_sin_planes": (g2["axis"] or {}).get("sin_angle_between_planes")}
    with tm.stage("F1_search"):
        f1 = search_F1(P, g1)
    keep_f1 = [f1[0]] + [b for b in f1[1:] if b["score_f1"] >= f1[0]["score_f1"] - 0.03]

    pools = []
    with tm.stage("F2_sample"):
        pool = []
        for b in keep_f1[:1]:                              # l'échantillonnage utilise la meilleure branche F1
            pool += sample_F2(P, b["F1"], b["r1"], g2, rng)
        top = nms(pool, params.top_n)
    with tm.stage("F2_refine"):
        refined = []
        for e in top:
            X, s = refine_F2(P, keep_f1[0]["F1"], keep_f1[0]["r1"], e["X"], e["r2"])
            refined.append({"X": X, "r2": e["r2"], "score": float(s)})
        refined = nms(refined, params.top_n)
        for e in refined[:params.refine_full_n]:
            e["X"], e["score"] = polish_full(P, keep_f1[0]["F1"], keep_f1[0]["r1"], e["X"], e["r2"])

    with tm.stage("joint_score"):
        cands = []
        sym_pool = []
        for e in refined:
            sym_pool.append(e)
        for e in refined[:3]:                                                  # solutions de symétrie plausibles
            for name, Y in symmetry_alternatives(e["X"], P.V2, P.m2):
                s = P.sc[1].score(keep_f1[0]["F1"], Y, keep_f1[0]["r1"], e["r2"], roles=("F2",))
                if s >= e["score"] - 0.05:
                    sym_pool.append({"X": Y, "r2": e["r2"], "score": float(s), "alt_of": name})
        for e in sym_pool:
            for b in keep_f1:
                for r2 in (0.0, PI):
                    s, comps, R = P.sc[1].score(b["F1"], e["X"], b["r1"], r2, detail=True)
                    cands.append({"F1": b["F1"], "F2": e["X"], "r1": b["r1"], "r2": r2, "score": float(s),
                                  "comps": comps, "alt_of": e.get("alt_of")})
        cands.sort(key=lambda c: -c["score"])
        uniq = []
        for c in cands:                                                         # distinct : pose OU montage
            if all((c["r1"], c["r2"]) != (u["r1"], u["r2"]) or distinct_poses(c["F2"], u["F2"]) or distinct_poses(c["F1"], u["F1"])
                   for u in uniq):
                uniq.append(c)
            if len(uniq) >= params.k_out:
                break
    with tm.stage("observability"):
        best = uniq[0]
        jac = jacobian_ratio(P, best["F1"], best["r1"], best["F2"], best["r2"])
        stab = stability(P, uniq[:params.k_out], params, rng)
        vis_all = [P.sc[params.f_mid].visibility(c["F1"], c["F2"], c["r1"], c["r2"]) for c in uniq[:3]]
        ic = sco.independent_check(P.views, P.bones, best["F1"], best["F2"],
                                   P.sc[1].render(best["F1"], best["F2"], best["r1"], best["r2"]))
    hyps = []
    for k, c in enumerate(uniq):
        others = [u for u in uniq if u is not c]
        margin = (c["score"] - max([u["score"] for u in others], default=0.0)) if k == 0 else (uniq[0]["score"] - c["score"])
        hy_reasons, flags = [], []
        tilt = platform_tilt_deg(c["F2"], c["r2"])
        if tilt > DECISION["max_platform_tilt_deg"]:
            flags.append("P_TILT_IMPLAUSIBLE")
        if c.get("alt_of"):
            flags.append(f"SYMMETRY_ALT:{c['alt_of']}")
        iou = {v: {r: round(c["comps"][f"{v}/{r}"]["iou"], 4) for r in ("F1", "F2")} for v in VIEWS}
        h = {"rank": k + 1, "mount_deg": [round(math.degrees(c["r1"])), round(math.degrees(c["r2"]))],
             "B_T_F1": c["F1"].tolist(), "B_T_F2": c["F2"].tolist(), "score": round(c["score"], 6),
             "iou_by_view": iou,
             "chamfer_px": {v: {r: round(c["comps"][f"{v}/{r}"]["chamfer_px"], 3) for r in ("F1", "F2")} for v in VIEWS},
             "visibility": vis_all[k] if k < len(vis_all) else None,
             "B_T_P": (c["F2"] @ gp.inv_T(gp.M2_matrix(c["r2"]))).tolist(),
             "ambiguity": {"margin_to_best_distinct": round(float(margin), 6), "flags": flags,
                           "platform_tilt_deg": round(tilt, 3)}, "reason": hy_reasons}
        if k == 0:
            h["ambiguity"].update({"jacobian_sigma_ratio": jac["sigma_ratio"], "jacobian_rank": jac["rank"],
                                   "stability_rank1_fraction": stab["rank1_fraction"],
                                   "independent_projection_check": ic})
        hyps.append(h)
    doc["hypotheses"] = hyps
    # décision (constantes a priori)
    h0 = hyps[0]
    r = list(hold_reasons)
    ious = [h0["iou_by_view"][v][ro] for v in VIEWS for ro in ("F1", "F2")]
    if h0["score"] < DECISION["min_score"]:
        r.append("LOW_SCORE")
    if min(ious) < DECISION["min_iou"]:
        r.append("LOW_IOU")
    if len(hyps) > 1 and h0["ambiguity"]["margin_to_best_distinct"] < DECISION["min_margin"]:
        r.append("AMBIGUOUS_MARGIN")
        if len(keep_f1) > 1 or hyps[1]["mount_deg"] != h0["mount_deg"]:
            r.append("MOUNT_UNDETERMINED")
    if jac["sigma_ratio"] < DECISION["min_jac_ratio"]:
        r.append("WEAK_OBSERVABILITY")
    if h0["visibility"] and min(h0["visibility"][v][ro] for v in VIEWS for ro in ("F1", "F2")) < DECISION["min_visibility"]:
        r.append("LOW_VISIBILITY")
    if stab["rank1_fraction"] < DECISION["min_stability"]:
        r.append("UNSTABLE_UNDER_PERTURBATION")
    if "P_TILT_IMPLAUSIBLE" in h0["ambiguity"]["flags"]:
        r.append("P_TILT_IMPLAUSIBLE")
    if any(f.startswith("SYMMETRY_ALT") for h in hyps[1:] for f in h["ambiguity"]["flags"]) and \
            hyps[1]["score"] >= h0["score"] - DECISION["min_margin"]:
        r.append("VISIBLE_SYMMETRY")
    doc["n_renders"] = {str(f): P.sc[f].n_renders for f in P.sc}
    return finish("HOLD" if r else "OK", r)


def stability(P: Problem, cands: List[Dict], params: Params, rng) -> Dict:
    """Stabilité sous perturbation des masques observés (décalage/dilatation 1 px, graine interne) : fraction des
    tirages où l'hypothèse de rang 1 reste de rang 1 (re-scorage à poses fixes, sans re-raffinement)."""
    from tools.make_wide import perturb_mask
    same = 0
    for k in range(params.stability_draws):
        r = np.random.default_rng(int(rng.integers(1 << 30)))
        pm = {v: {ro: perturb_mask(P.masks[v][ro], r, 1) for ro in ("F1", "F2")} for v in VIEWS}
        sc = sco.Scorer(P.views, pm, P.bones, P.occ, P.p.f_mid)
        scores = [sc.score(c["F1"], c["F2"], c["r1"], c["r2"]) for c in cands]
        same += int(np.argmax(scores) == 0)
    return {"rank1_fraction": same / max(params.stability_draws, 1)}


# ------------------------------------------------------------------------------------ CLI
def write_atomic(path: Path, text: str, overwrite=False):
    path.parent.mkdir(parents=True, exist_ok=True)
    if path.exists():
        if path.read_text(encoding="utf-8") == text:
            return "unchanged"
        if not overwrite:
            raise FileExistsError(f"{path} existe avec un contenu différent ; --overwrite pour remplacer")
    tmp = path.with_name(f".{path.name}.tmp-{os.getpid()}")
    tmp.write_text(text, encoding="utf-8")
    os.replace(tmp, path)
    return "written"


def load_cfg(root: Path) -> Dict:
    return {k: yaml.safe_load((root / f"config/{k}.yaml").read_text()) for k in ("frames", "mounts", "classes", "workspace")}


def run_dir(root: Path, rel: str, params: Params = Params(), overwrite=False, store=None) -> Dict:
    root = Path(root).resolve()
    d = root / rel
    pair = json.loads((d / "pair.json").read_text())
    obs = json.loads((d / "observations.json").read_text())
    doc = solve_candidates(root, pair, obs, store or sco.MeshStore(root), load_cfg(root), params)
    write_atomic(d / "candidates.json", json.dumps(doc, indent=2, sort_keys=True, allow_nan=False) + "\n", overwrite)
    return doc


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="M3 : runs/<id>/pair.json + observations.json -> candidates.json")
    ap.add_argument("--root", default=str(ROOT_DEFAULT))
    ap.add_argument("--run", required=True, help="dossier relatif à la racine, ex. runs/w0000_exact")
    ap.add_argument("--overwrite", action="store_true")
    a = ap.parse_args(argv)
    try:
        doc = run_dir(Path(a.root), a.run, overwrite=a.overwrite)
    except FileNotFoundError as e:
        print(f"[search] ENTRÉE ABSENTE: {e}", file=sys.stderr)
        return 3
    except FileExistsError as e:
        print(f"[search] REFUS: {e}", file=sys.stderr)
        return 6
    print(json.dumps({k: doc[k] for k in ("status", "class_id", "reason")}, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    sys.exit(main())
