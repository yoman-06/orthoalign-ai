#!/usr/bin/env python3
"""M2 - Étalonnage des intrinsics d'une C920 à mise au point fixe (mire mobile).

Une caméra à la fois. Entrées : images PNG d'une mire damier mobile (géométrie mesurée,
passée explicitement), série d'étalonnage + série INDÉPENDANTE jamais utilisée dans l'ajustement.
Sortie : calibration/{top,side}.yaml (JSON = YAML 1.2) avec K, D, résolution, modèle de
distorsion, identifiants, résidus globaux, par zone et sur vues réservées.
Un SYN ne s'écrit jamais sur le chemin canonique calibration/{top,side}.yaml.
"""
from __future__ import annotations

import argparse
import glob
import json
import math
import sys
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from calibration.rig_to_base import (REPO_ROOT, SCHEMA_VERSION, M2Error, MissingMeasurement,  # noqa: E402
                                     dump_doc, fingerprint)

MODELS = {
    "plumb_bob5": 0,                                            # k1 k2 p1 p2 k3
    "plumb_bob4": cv2.CALIB_FIX_K3,                             # k1 k2 p1 p2
    "radial2": cv2.CALIB_FIX_K3 | cv2.CALIB_ZERO_TANGENT_DIST,  # k1 k2
}
MIN_VIEWS = 25
ZONES = (("centre", 0.0, 0.4), ("milieu", 0.4, 0.75), ("bord", 0.75, 9.0))


def board_points(cols: int, rows: int, square_m: float) -> np.ndarray:
    return np.array([(i * square_m, j * square_m, 0.0) for j in range(rows) for i in range(cols)])


def detect_view(gray: np.ndarray, cols: int, rows: int):
    ok, c = cv2.findChessboardCornersSB(gray, (cols, rows),
                                        cv2.CALIB_CB_EXHAUSTIVE | cv2.CALIB_CB_ACCURACY)
    return c.reshape(-1, 2).astype(np.float64) if ok else None


def _zone_of(pt, size):
    w, h = size
    r = math.hypot(pt[0] - w / 2, pt[1] - h / 2) / math.hypot(w / 2, h / 2)
    for name, a, b in ZONES:
        if a <= r < b:
            return name
    return "bord"


def zone_residuals(img_pts, proj_pts, size):
    acc = {z[0]: [] for z in ZONES}
    for ip, pp in zip(img_pts, proj_pts):
        for a, b in zip(ip.reshape(-1, 2), pp.reshape(-1, 2)):
            acc[_zone_of(a, size)].append(float(np.sum((a - b) ** 2)))
    return {k: {"n": len(v), "rms_px": float(math.sqrt(np.mean(v))) if v else None}
            for k, v in acc.items()}


def view_diversity(rvecs, tvecs, img_pts, size):
    """Distances, inclinaisons, couverture des bords : preuve de diversité des vues."""
    dist = [float(np.linalg.norm(t)) for t in tvecs]
    tilt = []
    for r in rvecs:
        R, _ = cv2.Rodrigues(r)
        tilt.append(math.degrees(math.acos(min(1.0, abs(R[2, 2])))))
    w, h = size
    cells = set()
    for ip in img_pts:
        for p in ip.reshape(-1, 2):
            cells.add((min(3, int(4 * p[0] / w)), min(3, int(4 * p[1] / h))))
    return {"distance_m": [min(dist), max(dist)], "tilt_deg": [min(tilt), max(tilt)],
            "coverage_cells_4x4": len(cells), "edge_cells_hit": len([c for c in cells
                                    if c[0] in (0, 3) or c[1] in (0, 3)])}


def calibrate_intrinsics(fit_corners: list[np.ndarray], holdout_corners: list[np.ndarray],
                         size: tuple[int, int], cols: int, rows: int, square_m: float,
                         model: str = "plumb_bob5") -> dict:
    if model not in MODELS:
        raise M2Error(f"modèle inconnu {model}")
    obj = board_points(cols, rows, square_m).astype(np.float32)
    objs = [obj] * len(fit_corners)
    imgs = [c.reshape(-1, 1, 2).astype(np.float32) for c in fit_corners]
    K0 = np.array([[1.2 * size[0], 0, size[0] / 2], [0, 1.2 * size[0], size[1] / 2], [0, 0, 1.0]])
    rms, K, D, rv, tv, std_i, _, per_view = cv2.calibrateCameraExtended(
        objs, imgs, size, K0, None, flags=MODELS[model] | cv2.CALIB_USE_INTRINSIC_GUESS)
    D = D.reshape(-1)
    proj = [cv2.projectPoints(obj, r, t, K, D)[0] for r, t in zip(rv, tv)]
    out = {"rms_px": float(rms), "K": K, "D": D, "std_intrinsics": std_i.reshape(-1),
           "per_view_rms_px": [float(x) for x in per_view.reshape(-1)],
           "zones_fit": zone_residuals(imgs, proj, size),
           "diversity": view_diversity(rv, tv, imgs, size), "n_fit_views": len(fit_corners)}
    # vues réservées : pose par PnP avec K,D figés, aucun réglage des intrinsics
    ho_rms, ho_imgs, ho_proj = [], [], []
    for c in holdout_corners:
        ok, r, t = cv2.solvePnP(obj, c.reshape(-1, 1, 2), K, D, flags=cv2.SOLVEPNP_ITERATIVE)
        if not ok:
            raise M2Error("PnP vue réservée en échec")
        p = cv2.projectPoints(obj, r, t, K, D)[0].reshape(-1, 2)
        ho_rms.append(float(np.sqrt(np.mean(np.sum((p - c) ** 2, axis=1)))))
        ho_imgs.append(c.reshape(-1, 1, 2)); ho_proj.append(p)
    out["holdout"] = {"n_views": len(ho_rms), "per_view_rms_px": ho_rms,
                      "rms_px": float(math.sqrt(np.mean(np.square(ho_rms)))) if ho_rms else None,
                      "zones": zone_residuals(ho_imgs, ho_proj, size) if ho_rms else None}
    out["checks"] = {
        "enough_fit_views": len(fit_corners) >= MIN_VIEWS,
        "has_holdout": len(ho_rms) > 0,
        "edges_covered": out["diversity"]["edge_cells_hit"] >= 8,
        "fit_rms_le_0p5": bool(rms <= 0.5),
        "holdout_rms_le_0p5": bool(ho_rms and out["holdout"]["rms_px"] <= 0.5),
        "zone_edge_le_1": bool((out["zones_fit"]["bord"]["rms_px"] or 0) <= 1.0)}
    return out


def build_doc(res: dict, *, role: str, camera_id: str, serial: str | None, size, model: str,
              target: dict, source: str, lock_readback: dict | None) -> dict:
    core = {"K": res["K"], "D": res["D"], "size_px": list(size), "model": model}
    return {"schema_version": SCHEMA_VERSION, "role": role, "camera_id": camera_id,
            "serial": serial, "source": source,
            "status": "SYN" if source == "SYN" else "MEASURED",
            "size_px": list(size), "distortion_model": model, "K": res["K"], "D": res["D"],
            "target": target, "rms_px": res["rms_px"], "std_intrinsics": res["std_intrinsics"],
            "zones_fit": res["zones_fit"], "holdout": res["holdout"], "diversity": res["diversity"],
            "n_fit_views": res["n_fit_views"], "checks": res["checks"],
            "capture_lock_readback": lock_readback, "fingerprint": fingerprint(core)}


def load_corners(paths: list[str], cols: int, rows: int):
    out, size, rejected = [], None, []
    for p in paths:
        g = cv2.imread(p, cv2.IMREAD_GRAYSCALE)
        if g is None:
            rejected.append((p, "illisible")); continue
        s = (g.shape[1], g.shape[0])
        if size is not None and s != size:
            raise M2Error(f"{p}: taille {s} != {size}")
        size = s
        c = detect_view(g, cols, rows)
        if c is None:
            rejected.append((p, "damier non détecté")); continue
        out.append(c)
    return out, size, rejected


CANON = {"Top": REPO_ROOT / "calibration" / "top.yaml", "Side": REPO_ROOT / "calibration" / "side.yaml"}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--role", choices=("Top", "Side"), required=True)
    ap.add_argument("--fit", required=True, help="glob des images d'étalonnage")
    ap.add_argument("--holdout", required=True, help="glob de la série indépendante")
    ap.add_argument("--cols", type=int, required=True, help="coins internes en u")
    ap.add_argument("--rows", type=int, required=True, help="coins internes en v")
    ap.add_argument("--square-m", type=float, required=True, help="pas imprimé MESURÉ (m)")
    ap.add_argument("--camera-id", required=True, help="chemin USB stable")
    ap.add_argument("--serial", default=None)
    ap.add_argument("--model", default="plumb_bob5", choices=sorted(MODELS))
    ap.add_argument("--lock-readback", default=None, help="JSON issu de capture_lock lock")
    ap.add_argument("--source", choices=("REAL", "SYN"), default="REAL")
    ap.add_argument("--out", default=None)
    ap.add_argument("--overwrite", action="store_true")
    a = ap.parse_args(argv)
    try:
        out = Path(a.out) if a.out else CANON[a.role]
        if a.source == "SYN" and out.resolve() == CANON[a.role].resolve():
            raise M2Error("un SYN ne s'écrit jamais sur le chemin canonique")
        fit, size, rej1 = load_corners(sorted(glob.glob(a.fit)), a.cols, a.rows)
        ho, size2, rej2 = load_corners(sorted(glob.glob(a.holdout)), a.cols, a.rows)
        if not fit or not ho:
            raise M2Error("séries fit et holdout non vides requises")
        if size2 != size:
            raise M2Error("tailles fit/holdout différentes")
        res = calibrate_intrinsics(fit, ho, size, a.cols, a.rows, a.square_m, a.model)
        lock = json.loads(Path(a.lock_readback).read_text()) if a.lock_readback else None
        doc = build_doc(res, role=a.role, camera_id=a.camera_id, serial=a.serial, size=size,
                        model=a.model, source=a.source, lock_readback=lock,
                        target={"cols": a.cols, "rows": a.rows, "square_m": a.square_m})
        doc["rejected_images"] = rej1 + rej2
        dump_doc(out, doc, overwrite=a.overwrite)
        print(json.dumps({"out": str(out), "rms_px": res["rms_px"], "holdout_rms_px": res["holdout"]["rms_px"],
                          "checks": res["checks"]}, indent=2))
    except M2Error as e:
        print(f"REFUS: {type(e).__name__}: {e}", file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    sys.exit(main())
