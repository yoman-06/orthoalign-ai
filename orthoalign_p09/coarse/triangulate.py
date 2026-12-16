"""coarse/triangulate.py — géométrie multivue : rayons, triangulation moindres carrés, axes, association.

d_B = normalize(R_BC K^-1 [u,v,1]^T), origine t_BC (K, B_T_C de pair.json ; coordonnées « corner » :
centre du pixel (i,j) = (i+0.5, j+0.5)). Les centroïdes visibles diffèrent entre vues : la triangulation de
centroïdes n'est qu'une GRAINE ; le biais est corrigé ensuite par rendu (search.centroid_shift).
Aucune étiquette vraie n'est lue ici.
"""
from __future__ import annotations

import itertools
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

EPS = 1e-12


def pixel_ray(K, B_T_C, uv) -> Tuple[np.ndarray, np.ndarray]:
    """Rayon (origine t_BC, direction unitaire d_B) d'un pixel (u, v) continu."""
    K, T = np.asarray(K, float), np.asarray(B_T_C, float)
    d_c = np.linalg.solve(K, np.array([uv[0], uv[1], 1.0]))
    d = T[:3, :3] @ d_c
    return T[:3, 3].copy(), d / np.linalg.norm(d)


def mask_centroid(mask: np.ndarray) -> Optional[np.ndarray]:
    ys, xs = np.nonzero(mask)
    if len(xs) == 0:
        return None
    return np.array([xs.mean() + 0.5, ys.mean() + 0.5])


def triangulate_rays(o1, d1, o2, d2) -> Dict:
    """Point au sens des moindres carrés entre deux rayons.

    Retourne point (milieu du segment minimal), ray_distance (m), depths (t1,t2), positive (profondeurs > 0),
    cond (conditionnement de la matrice normale 2x2 ; grand = rayons presque parallèles), angle_deg.
    """
    d1, d2 = d1 / np.linalg.norm(d1), d2 / np.linalg.norm(d2)
    A = np.array([[d1 @ d1, -d1 @ d2], [-d1 @ d2, d2 @ d2]])
    b = np.array([d1 @ (o2 - o1), -d2 @ (o2 - o1)])
    cond = float(np.linalg.cond(A))
    if not np.isfinite(cond) or cond > 1e12:
        return {"point": None, "ray_distance": float("inf"), "depths": (float("nan"),) * 2, "positive": False,
                "cond": float("inf"), "angle_deg": 0.0}
    t1, t2 = np.linalg.solve(A, b)
    p1, p2 = o1 + t1 * d1, o2 + t2 * d2
    ang = float(np.degrees(np.arccos(np.clip(d1 @ d2, -1, 1))))
    return {"point": 0.5 * (p1 + p2), "ray_distance": float(np.linalg.norm(p1 - p2)),
            "depths": (float(t1), float(t2)), "positive": bool(t1 > 0 and t2 > 0), "cond": cond, "angle_deg": ang}


def principal_axis_2d(mask: np.ndarray) -> Optional[Dict]:
    """Axe principal 2D d'un masque : centre, direction unitaire (u>=0 conventionnel), élongation, extrémités."""
    ys, xs = np.nonzero(mask)
    if len(xs) < 5:
        return None
    P = np.c_[xs + 0.5, ys + 0.5]
    c = P.mean(0)
    w, V = np.linalg.eigh(np.cov((P - c).T))
    d = V[:, 1]
    if d[0] < 0:
        d = -d
    s = (P - c) @ d
    return {"center": c, "dir": d, "elongation": float(np.sqrt(max(w[1], EPS) / max(w[0], EPS))),
            "end_lo": P[np.argmin(s)], "end_hi": P[np.argmax(s)]}


def axis_3d(views: Dict[str, Dict], masks: Dict[str, np.ndarray]) -> Optional[Dict]:
    """Direction 3D (unitaire, signe arbitraire) de l'axe principal vue de Top et de Side.

    Chaque axe 2D définit un plan (centre caméra + deux rayons) ; l'axe 3D est l'intersection des deux plans.
    """
    normals = []
    for vn in ("Top", "Side"):
        pa = principal_axis_2d(masks[vn])
        if pa is None:
            return None
        v = views[vn]
        o, d1 = pixel_ray(v["K"], v["B_T_C"], pa["center"])
        _, d2 = pixel_ray(v["K"], v["B_T_C"], pa["center"] + 20.0 * pa["dir"])
        n = np.cross(d1, d2)
        normals.append(n / max(np.linalg.norm(n), EPS))
    a = np.cross(normals[0], normals[1])
    na = np.linalg.norm(a)
    if na < 1e-3:                       # plans quasi parallèles : axe mal conditionné
        return {"dir": None, "sin_angle_between_planes": float(na)}
    return {"dir": a / na, "sin_angle_between_planes": float(na)}


def fragment_geometry(views: Dict[str, Dict], inst: Dict[str, np.ndarray]) -> Dict:
    """Géométrie d'un fragment à partir de ses deux masques (Top, Side) : centroïde triangulé, extrémités, axe."""
    rays = {}
    for vn in ("Top", "Side"):
        c = mask_centroid(inst[vn])
        if c is None:
            return {"valid": False, "reason": "EMPTY_MASK"}
        rays[vn] = pixel_ray(views[vn]["K"], views[vn]["B_T_C"], c)
    tri = triangulate_rays(*rays["Top"], *rays["Side"])
    out = {"valid": tri["point"] is not None and tri["positive"], "centroid_tri": tri, "reason": None}
    # extrémités : bas/haut le long de l'axe image (u croît avec X dans les deux vues du banc)
    ends = {}
    for which in ("end_lo", "end_hi"):
        r = []
        for vn in ("Top", "Side"):
            pa = principal_axis_2d(inst[vn])
            r.append(pixel_ray(views[vn]["K"], views[vn]["B_T_C"], pa[which]))
        ends[which] = triangulate_rays(*r[0], *r[1])
    out["ends"] = ends
    out["axis"] = axis_3d(views, inst)
    return out


def associate(views: Dict[str, Dict], inst_masks: Dict[str, List[np.ndarray]], max_ray_dist_m: float = 0.02,
              margin_ratio: float = 0.5) -> Dict:
    """Associe les deux instances de chaque vue (cohérence multivue) puis assigne les rôles.

    inst_masks[vn] = [masque_a, masque_b]. Deux appariements possibles (identité / croisé) ; celui dont la somme des
    distances entre rayons de centroïdes est la plus petite est retenu. Rôle : F1 = X le plus petit (côté chariot
    / pince gauche), F2 = X le plus grand — convention du banc (config/frames.yaml, axes_B).
    Retour : {ok, pairing: [j_side pour a_top, ...], roles: {F1:(i_top,i_side), F2:(...)}, ambiguity, reason}
    """
    best = []
    for perm in ((0, 1), (1, 0)):
        tot, pts, okp = 0.0, [], True
        for i_top in (0, 1):
            j_side = perm[i_top]
            ct, cs = mask_centroid(inst_masks["Top"][i_top]), mask_centroid(inst_masks["Side"][j_side])
            if ct is None or cs is None:
                return {"ok": False, "reason": "MASK_EMPTY"}
            r1 = pixel_ray(views["Top"]["K"], views["Top"]["B_T_C"], ct)
            r2 = pixel_ray(views["Side"]["K"], views["Side"]["B_T_C"], cs)
            t = triangulate_rays(*r1, *r2)
            if t["point"] is None or not t["positive"]:
                okp = False
                tot += 1.0
                pts.append(None)
            else:
                tot += t["ray_distance"]
                pts.append(t["point"])
        best.append({"perm": perm, "cost": tot, "pts": pts, "ok": okp})
    best.sort(key=lambda b: b["cost"])
    b0, b1 = best[0], best[1]
    if not b0["ok"]:
        return {"ok": False, "reason": "TRIANGULATION_NON_POSITIVE_DEPTH"}
    ratio = b0["cost"] / max(b1["cost"], EPS)
    ambiguous = (b0["cost"] / 2 > max_ray_dist_m) or (ratio > margin_ratio)
    xs = [p[0] for p in b0["pts"]]
    i_f1 = int(np.argmin(xs))            # indice d'instance Top de F1
    i_f2 = 1 - i_f1
    perm = b0["perm"]
    return {"ok": True, "reason": None if not ambiguous else "ROLE_UNCERTAIN", "ambiguous": bool(ambiguous),
            "pairing_cost_m": [float(b0["cost"]), float(b1["cost"])], "ratio": float(ratio),
            "roles": {"F1": {"Top": i_f1, "Side": perm[i_f1]}, "F2": {"Top": i_f2, "Side": perm[i_f2]}},
            "x_separation_m": float(abs(xs[0] - xs[1]))}
