"""coarse/score.py — comparaison conjointe des deux vues (IoU visible + distance symétrique aux contours).

Rendu : geometry.project.render_scene (M1) => G-buffer d'identifiants et de profondeurs, occultation mutuelle
et mors. Pour chaque (vue, rôle) :
  coût = (1 - IoU_visible) + 0.5 * chamfer_robuste / tau       (0 = parfait ; max ~1.5)
  score = 1 - moyenne(coûts) / 1.5                              (dans [0,1])
Distance aux contours : moyenne symétrique tronquée (tau px) ; poids accru (x3) près de la coupe visible
(pointe de coupe projetée) ; EXCLUSION des pixels de contour adjacents à un autre identifiant du G-buffer
(frontière de mors, pointe masquée par l'autre fragment) et des bords d'image (hors champ).
Aucune étiquette vraie n'intervient ; les poids/seuils ci-dessous sont des constantes fixées a priori.
"""
from __future__ import annotations

import math
from pathlib import Path
from typing import Dict, List, Mapping, Optional, Sequence, Tuple

import numpy as np
import yaml
from scipy import ndimage as ndi

from geometry import project as gp

TAU_PX_FULL = 8.0          # troncature de la distance aux contours (px à pleine résolution)
CUT_WEIGHT = 3.0           # poids près de la coupe visible
CUT_RADIUS_PX_FULL = 45.0  # rayon de la zone « coupe » autour de la pointe projetée (px pleine résolution)
EXCLUDE_DILATE_PX = 2      # largeur d'exclusion autour des frontières d'occultation
ROLE_ID = {"T01": 1, "T02": 2}
VIEWS = ("Top", "Side")


# ----------------------------------------------------------------------------------- maillages
class MeshStore:
    """Charge les OBJ d'assets/mesh_frames.yaml ; signale les absents (pas de repli fabriqué)."""

    def __init__(self, root: Path):
        self.root = Path(root)
        self.cfg = yaml.safe_load((self.root / "assets/mesh_frames.yaml").read_text())
        self.missing: List[str] = []
        self._c: Dict[str, Optional[tuple]] = {}

    def _load(self, rel):
        if rel not in self._c:
            p = self.root / rel
            if p.is_file():
                self._c[rel] = gp.load_obj(p, self.cfg.get("obj_scale_to_m", 1))
            else:
                self._c[rel] = None
                self.missing.append(rel)
        return self._c[rel]

    def bones(self, cls: int):
        d = self.cfg["bone_meshes"][str(cls)]
        a, b = self._load(d["T01"]), self._load(d["T02"])
        return None if a is None or b is None else {"T01": a, "T02": b}

    def occluders(self) -> Dict[str, tuple]:
        out = {}
        for n, rel in self.cfg.get("occluder_meshes", {}).items():
            m = self._load(rel)
            if m is not None:
                out[n] = m
        return out


def tip_local(V: np.ndarray, role: str) -> np.ndarray:
    """Pointe de coupe locale (côté de la coupe) : F1 -> extrémité +X, F2 -> extrémité -X (mesh frames F1/F2)."""
    i = np.argmax(V[:, 0]) if role == "T01" else np.argmin(V[:, 0])
    return np.array([V[i, 0], 0.0, 0.0])


# ------------------------------------------------------------------------------- observations
def downscale_mask(m: np.ndarray, f: int) -> np.ndarray:
    if f == 1:
        return m
    h, w = (m.shape[0] // f) * f, (m.shape[1] // f) * f
    return m[:h, :w].reshape(h // f, f, w // f, f).mean(axis=(1, 3)) >= 0.5


def scale_view(view: Mapping, f: int) -> Dict:
    K = np.array(view["K"], float)
    K[:2] /= f           # convention « corner » : u' = u / f exactement
    W, H = view["size_px"]
    return {"K": K, "size_px": [W // f, H // f], "B_T_C": np.array(view["B_T_C"], float)}


def edge(m: np.ndarray) -> np.ndarray:
    return m & ~ndi.binary_erosion(m, border_value=0)


def sil_iou(a, b) -> float:
    u = np.logical_or(a, b).sum()
    return 0.0 if u == 0 else float(np.logical_and(a, b).sum() / u)


class Scorer:
    """Score conjoint pour un niveau de résolution f (1 = pleine résolution)."""

    def __init__(self, views: Mapping[str, Mapping], masks: Mapping[str, Mapping[str, np.ndarray]],
                 bones: Mapping[str, tuple], occluders: Mapping[str, tuple], f: int = 1):
        self.f, self.bones, self.occ = f, bones, occluders
        self.views = {v: scale_view(views[v], f) for v in VIEWS}
        self.tau = TAU_PX_FULL / f
        self.cut_r = CUT_RADIUS_PX_FULL / f
        self.obs = {v: {r: downscale_mask(masks[v][r], f) for r in ("F1", "F2")} for v in VIEWS}
        self.obs_edge = {v: {r: edge(m) for r, m in self.obs[v].items()} for v in VIEWS}
        self.obs_dt = {v: {r: ndi.distance_transform_edt(~e) if e.any() else None
                           for r, e in self.obs_edge[v].items()} for v in VIEWS}
        self.n_renders = 0

    # -- rendu
    def instances(self, F1, F2, r1, r2, parts=("T01", "T02", "Banc", "Pince")):
        inst = gp.scene_instances(F1, F2, math.degrees(r1), math.degrees(r2), self.bones, self.occ, dict(ROLE_ID))  # r1,r2 en rad
        keep = []
        for i in inst:
            role = i["role"]
            if role in ("T01", "T02") and role in parts:
                keep.append(i)
            elif role.startswith("Banc") and "Banc" in parts:
                keep.append(i)
            elif role.startswith("Pince") and "Pince" in parts:
                keep.append(i)
        return keep

    def render(self, F1, F2, r1, r2, parts=("T01", "T02", "Banc", "Pince")):
        self.n_renders += 1
        return gp.render_scene(self.views, self.instances(F1, F2, r1, r2, parts))

    # -- score
    def score(self, F1, F2, r1, r2, roles=("F1", "F2"), parts=("T01", "T02", "Banc", "Pince"),
              detail: bool = False):
        R = self.render(F1, F2, r1, r2, parts)
        tot, comps = [], {}
        for v in VIEWS:
            idm = R[v]["id_map"]
            for role in roles:
                rid = ROLE_ID["T01" if role == "F1" else "T02"]
                T = F1 if role == "F1" else F2
                cost, c = self._cost(v, role, idm, rid, T, r1 if role == "F1" else r2)
                tot.append(cost)
                comps[f"{v}/{role}"] = c
        score = 1.0 - float(np.mean(tot)) / 1.5
        return (score, comps, R) if detail else score

    def _cost(self, v, role, idm, rid, T, r_mount):
        sil = idm == rid
        obs = self.obs[v][role]
        iou = sil_iou(sil, obs)
        c = {"iou": iou, "chamfer_px": None, "n_sil": int(sil.sum())}
        if not sil.any() or not obs.any():
            c["chamfer_px"] = self.tau * self.f
            return 1.0 + 0.5, c
        es = edge(sil)
        other = (idm > 0) & (idm != rid)
        frontier = ndi.binary_dilation(other, iterations=1) & sil
        excl = ndi.binary_dilation(frontier, iterations=EXCLUDE_DILATE_PX) if frontier.any() else np.zeros_like(sil)
        border = np.zeros_like(sil)
        border[:2, :] = border[-2:, :] = border[:, :2] = border[:, -2:] = True
        excl = excl | border
        # poids près de la coupe : pointe projetée de la pose testée
        w_s = np.ones(es.shape)
        w_o = np.ones(es.shape)
        tip = self._tip_px(v, role, T)
        if tip is not None:
            jj, ii = np.mgrid[0:es.shape[0], 0:es.shape[1]]
            near = ((ii + 0.5 - tip[0]) ** 2 + (jj + 0.5 - tip[1]) ** 2) <= self.cut_r ** 2
            w_s[near] = CUT_WEIGHT
            w_o[near] = CUT_WEIGHT
        dt_obs = self.obs_dt[v][role]
        dt_sil = ndi.distance_transform_edt(~es)
        a = es & ~excl
        b = self.obs_edge[v][role] & ~excl
        d1 = (np.minimum(dt_obs[a], self.tau) * w_s[a]).sum() / max(w_s[a].sum(), 1e-9) if a.any() else 0.0
        d2 = (np.minimum(dt_sil[b], self.tau) * w_o[b]).sum() / max(w_o[b].sum(), 1e-9) if b.any() else 0.0
        ch = 0.5 * (d1 + d2)
        c["chamfer_px"] = float(ch * self.f)
        return (1.0 - iou) + 0.5 * ch / self.tau, c

    def _tip_px(self, v, role, T):
        V = self.bones["T01" if role == "F1" else "T02"][0]
        tl = tip_local(V, "T01" if role == "F1" else "T02")
        p = (np.asarray(T) @ np.r_[tl, 1.0])[:3]
        uv, z = gp.project_points(self.views[v]["K"], self.views[v]["B_T_C"], p[None])
        return None if np.isnan(uv).any() else uv[0]

    # -- visibilité : part visible de la silhouette projetée (sans occulteurs)
    def visibility(self, F1, F2, r1, r2) -> Dict[str, Dict[str, float]]:
        R = self.render(F1, F2, r1, r2)
        out = {v: {} for v in VIEWS}
        for role, rid, part in (("F1", 1, ("T01",)), ("F2", 2, ("T02",))):
            full = self.render(F1, F2, r1, r2, parts=part)
            for v in VIEWS:
                a = (full[v]["id_map"] == rid).sum()
                b = (R[v]["id_map"] == rid).sum()
                out[v][role] = float(b / a) if a else 0.0
        return out


# -------------------------------------------------------------------- vérification indépendante
def _hull(pts: np.ndarray) -> np.ndarray:
    pts = np.array(sorted(set(map(tuple, np.round(pts, 6)))))
    if len(pts) < 3:
        return pts

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    lo, up = [], []
    for p in pts:
        while len(lo) >= 2 and cross(lo[-2], lo[-1], p) <= 0:
            lo.pop()
        lo.append(p)
    for p in pts[::-1]:
        while len(up) >= 2 and cross(up[-2], up[-1], p) <= 0:
            up.pop()
        up.append(p)
    return np.array(lo[:-1] + up[:-1])


def independent_check(views: Mapping, bones: Mapping, F1, F2, rendered: Mapping) -> Dict[str, Dict[str, float]]:
    """Autre projection indépendante du z-buffer : projette les SOMMETS (geometry.project.project_points) et en
    prend l'enveloppe convexe 2D. Pour chaque (vue, rôle) : `inside` = part de la silhouette rendue (visible) qui
    tombe dans l'enveloppe (doit valoir ~1 : le visible est inclus dans le projeté) ; `bbox_overshoot_px` = débord
    de la boîte rendue hors de la boîte des sommets projetés (doit être <= ~1 px)."""
    out: Dict[str, Dict[str, float]] = {}
    for v in VIEWS:
        K, T = views[v]["K"], views[v]["B_T_C"]
        for role, F, rid in (("F1", F1, 1), ("F2", F2, 2)):
            V = bones["T01" if role == "F1" else "T02"][0]
            Pb = (np.asarray(F) @ np.c_[V, np.ones(len(V))].T).T[:, :3]
            uv, z = gp.project_points(K, T, Pb)
            sil = rendered[v]["id_map"] == rid
            if np.isnan(uv).any() or not sil.any():
                out[f"{v}/{role}"] = {"inside": float("nan"), "bbox_overshoot_px": float("nan")}
                continue
            H = _hull(uv)
            jj, ii = np.nonzero(sil)
            px, py = ii + 0.5, jj + 0.5
            inside = np.ones(len(px), bool)
            for k in range(len(H)):
                a, b = H[k], H[(k + 1) % len(H)]
                inside &= ((b[0] - a[0]) * (py - a[1]) - (b[1] - a[1]) * (px - a[0])) >= -1e-6
            lo, hi = uv.min(0), uv.max(0)
            over = max(lo[0] - ii.min(), lo[1] - jj.min(), ii.max() + 1 - hi[0], jj.max() + 1 - hi[1], 0.0)
            out[f"{v}/{role}"] = {"inside": float(inside.mean()), "bbox_overshoot_px": float(over)}
    return out
