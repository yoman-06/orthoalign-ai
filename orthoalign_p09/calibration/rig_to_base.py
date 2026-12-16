#!/usr/bin/env python3
"""M2 - Extrinsèques caméras -> base B (P09), rayons, rectification, pair.json.

Conventions (config/frames.yaml) : A_T_D transforme une colonne de D vers A,
matrices 4x4 en lignes, mètres et radians en interne, R=Rz(yaw)Ry(pitch)Rx(roll).
Repère caméra OpenCV : +x droite, +y bas, +z vers la scène. Aucune correction de
signe codée en dur : tout passe par les B_T_C calibrées.

Règle "champ réel null => fonction interdite" : la calibration réelle refuse de
tourner si les cotes as-built du gabarit sont null (voir jig_as_built).
Les constantes nominales ne servent qu'à la simulation et aux contrôles de cohérence.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
import os
import sys
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import cv2
import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[1]
SCHEMA_VERSION = "1.0"
VIEWS = ("Top", "Side")


class M2Error(Exception):
    """Erreur de base du module M2."""


class MissingMeasurement(M2Error):
    """Un champ 'real' null interdit la fonction qui en dépend."""


class BoardNotFound(M2Error):
    pass


class OrientationUncertain(M2Error):
    pass


class PoseRejected(M2Error):
    pass


# --------------------------------------------------------------------------- E/S
def load_doc(path: str | Path) -> Any:
    """Document YAML 1.2 compatible JSON. JSON d'abord (évite le piège PyYAML 1e-06)."""
    text = Path(path).read_text(encoding="utf-8")
    try:
        return json.loads(text)
    except json.JSONDecodeError:
        import yaml
        return yaml.safe_load(text)


def _jsonable(o: Any) -> Any:
    if isinstance(o, np.ndarray):
        return _jsonable(o.tolist())
    if isinstance(o, (np.floating, float)):
        f = float(o)
        if not math.isfinite(f):
            raise M2Error("valeur non finie interdite dans un document")
        return f
    if isinstance(o, (np.integer,)):
        return int(o)
    if isinstance(o, dict):
        return {str(k): _jsonable(v) for k, v in o.items()}
    if isinstance(o, (list, tuple)):
        return [_jsonable(v) for v in o]
    return o


def dump_doc(path: str | Path, doc: Any, *, overwrite: bool = False) -> None:
    """Écriture atomique (tmp + replace). Refuse d'écraser sans demande explicite."""
    path = Path(path)
    if path.exists() and not overwrite:
        raise M2Error(f"{path} existe déjà : ne jamais réutiliser/écraser silencieusement")
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(path.suffix + ".tmp")
    tmp.write_text(json.dumps(_jsonable(doc), indent=2, sort_keys=False, allow_nan=False) + "\n",
                   encoding="utf-8")
    os.replace(tmp, path)


def fingerprint(obj: Any) -> str:
    blob = json.dumps(_jsonable(obj), sort_keys=True, separators=(",", ":"), allow_nan=False)
    return hashlib.sha256(blob.encode()).hexdigest()


def to_si(obj: Any) -> Any:
    """Convertit UNE fois à l'entrée les clés suffixées _mm / _deg (-> _m / _rad).
    Les clés mixtes (ex. fw_ik_mm_deg) ne sont pas touchées."""
    if isinstance(obj, dict):
        out = {}
        for k, v in obj.items():
            v = to_si(v)
            if k.endswith("_mm") and "_deg" not in k:
                nk, f = k[:-3] + "_m", 1e-3
            elif k.endswith("_deg") and "_mm" not in k:
                nk, f = k[:-4] + "_rad", math.pi / 180.0
            else:
                out[k] = v
                continue
            if nk in obj or nk in out:
                raise M2Error(f"collision de clé à la conversion d'unités : {k} -> {nk}")
            out[nk] = _scale(v, f)
        return out
    if isinstance(obj, list):
        return [to_si(v) for v in obj]
    return obj


def _scale(v: Any, f: float) -> Any:
    if isinstance(v, bool) or v is None:
        return v
    if isinstance(v, (int, float)):
        return v * f
    if isinstance(v, list):
        return [_scale(x, f) for x in v]
    if isinstance(v, dict):
        return {k: _scale(x, f) for k, x in v.items()}
    return v


# ------------------------------------------------------------------ SE(3) utils
def validate_se3(T: Any, name: str = "T", atol: float = 1e-6) -> np.ndarray:
    A = np.asarray(T, dtype=float)
    if A.shape != (4, 4) or not np.all(np.isfinite(A)):
        raise M2Error(f"{name}: 4x4 fini requis")
    if not np.allclose(A[3], [0, 0, 0, 1], atol=1e-12):
        raise M2Error(f"{name}: dernière ligne != [0,0,0,1]")
    R = A[:3, :3]
    if not np.allclose(R.T @ R, np.eye(3), atol=atol):
        raise M2Error(f"{name}: rotation non orthonormale")
    if abs(np.linalg.det(R) - 1.0) > atol:
        raise M2Error(f"{name}: det(R) != +1")
    return A


def inv_se3(T: np.ndarray) -> np.ndarray:
    R, t = T[:3, :3], T[:3, 3]
    out = np.eye(4)
    out[:3, :3] = R.T
    out[:3, 3] = -R.T @ t
    return out


def make_T(R: np.ndarray, t: np.ndarray) -> np.ndarray:
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = np.asarray(t).reshape(3)
    return T


def rvec_tvec_to_T(rvec, tvec) -> np.ndarray:
    R, _ = cv2.Rodrigues(np.asarray(rvec, float).reshape(3, 1))
    return make_T(R, np.asarray(tvec, float).reshape(3))


def T_to_rvec_tvec(T: np.ndarray):
    rvec, _ = cv2.Rodrigues(T[:3, :3])
    return rvec.reshape(3, 1), T[:3, 3].reshape(3, 1).copy()


def rpy_to_R(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """R = Rz(yaw) Ry(pitch) Rx(roll), radians."""
    cr, sr, cp, sp, cy, sy = (math.cos(roll), math.sin(roll), math.cos(pitch),
                              math.sin(pitch), math.cos(yaw), math.sin(yaw))
    Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return Rz @ Ry @ Rx


def rotation_angle(R: np.ndarray) -> float:
    c = (np.trace(R) - 1.0) / 2.0
    return float(math.acos(max(-1.0, min(1.0, c))))


def pose_delta(Ta: np.ndarray, Tb: np.ndarray) -> tuple[float, float]:
    """(distance m, angle rad) entre deux poses."""
    D = inv_se3(Ta) @ Tb
    return float(np.linalg.norm(D[:3, 3])), rotation_angle(D[:3, :3])


# ------------------------------------------------------------------------- Jig
@dataclass
class FaceSpec:
    name: str
    cols: int            # coins internes en u
    rows: int            # coins internes en v
    pitch_m: float
    J_T_face: np.ndarray
    dot_local_m: tuple[float, float]   # point de détrompage, repère local de la face
    paper_wh_m: tuple[float, float]
    outer_squares: tuple[int, int]


@dataclass
class JigSpec:
    status: str
    B_T_J: np.ndarray
    faces: dict[str, FaceSpec]
    as_built: bool
    raw: dict = field(default_factory=dict)

    def B_T_face(self, role: str) -> np.ndarray:
        return self.B_T_J @ self.faces[role].J_T_face


FACE_OF_VIEW = {"Top": "top", "Side": "side"}


def board_object_points(cols: int, rows: int, pitch_m: float) -> np.ndarray:
    """Points locaux depuis le premier coin INTERNE : (pas*(i+1), pas*(j+1), 0).
    Ordre : j extérieur, i intérieur (= ordre de findChessboardCorners)."""
    pts = [(pitch_m * (i + 1), pitch_m * (j + 1), 0.0) for j in range(rows) for i in range(cols)]
    return np.array(pts, dtype=np.float64)


def _dot_local(paper_wh, outer, pitch, edge_m=0.002):
    """Position nominale du point de détrompage dans le repère local de la face.
    HYPOTHÈSE (à confirmer sur mires_1_1.pdf imprimé) : damier centré sur le papier,
    centre du point à 2 mm des bords supérieur et gauche du papier."""
    mu = (paper_wh[0] - outer[0] * pitch) / 2.0
    mv = (paper_wh[1] - outer[1] * pitch) / 2.0
    return (edge_m - mu, edge_m - mv)


def load_jig(path: str | Path = REPO_ROOT / "calibration" / "jig.yaml",
             *, allow_nominal: bool = False) -> JigSpec:
    """Charge jig.yaml. Sans cotes as-built réelles, refuse sauf allow_nominal (simulation)."""
    raw = to_si(load_doc(path))
    real = raw.get("real", {})
    needed = ("B_T_J_as_built", "J_T_faces_as_built", "printed_pitch")
    missing = [k for k in needed if real.get(k) is None]
    if missing and not allow_nominal:
        raise MissingMeasurement(
            "jig.yaml real." + ", real.".join(missing) + " = null : calibration réelle interdite "
            "(confirmer cotes P09, hauteur des encres, pas imprimé, équerrage, flexion).")
    as_built = not missing
    B_T_J = validate_se3(real["B_T_J_as_built"] if as_built else raw["B_T_J"], "B_T_J")
    faces = {}
    for name, f in raw["faces"].items():
        pitch = f["pitch_m"]
        if as_built:
            pp = real["printed_pitch"]
            pitch = float(pp[name] if isinstance(pp, dict) else pp)
            J_T_face = validate_se3(real["J_T_faces_as_built"][name], f"J_T_face[{name}]")
        else:
            J_T_face = validate_se3(f["J_T_face"], f"J_T_face[{name}]")
        faces[name] = FaceSpec(
            name=name, cols=int(f["inner_corners"][0]), rows=int(f["inner_corners"][1]),
            pitch_m=float(pitch), J_T_face=J_T_face,
            dot_local_m=_dot_local(f["paper_wh_m"], f["outer_squares"], f["pitch_m"]),
            paper_wh_m=tuple(f["paper_wh_m"]), outer_squares=tuple(f["outer_squares"]))
    return JigSpec(status="AS_BUILT" if as_built else "DESIGN_NOMINAL", B_T_J=B_T_J,
                   faces=faces, as_built=as_built, raw=raw)


# ------------------------------------------------------ Détection de la mire
def detect_face_corners(gray: np.ndarray, face: FaceSpec, *, dot_radius_m: float = 0.0008,
                        min_dot_score: float = 0.45, min_margin: float = 0.25):
    """Coins internes sub-pixel, ordonnés comme board_object_points, orientation levée
    par le point noir asymétrique hors grille. Rejette si orientation incertaine.
    Retourne (corners Nx2 float64, info dict)."""
    if gray.ndim == 3:
        gray = cv2.cvtColor(gray, cv2.COLOR_BGR2GRAY)
    pat = (face.cols, face.rows)
    flags = cv2.CALIB_CB_EXHAUSTIVE | cv2.CALIB_CB_ACCURACY
    ok, c = cv2.findChessboardCornersSB(gray, pat, flags)
    if not ok:
        raise BoardNotFound(f"damier {pat} introuvable (face {face.name}) : dimensions ou visibilité")
    c = c.reshape(-1, 2).astype(np.float64)
    # critère de dimensions : grille régulière (pas u ~ pas v) avant même le PnP
    g = c.reshape(face.rows, face.cols, 2)
    du = np.linalg.norm(np.diff(g, axis=1), axis=2).mean()
    dv = np.linalg.norm(np.diff(g, axis=0), axis=2).mean()
    if not (0.4 < du / dv < 2.5):
        raise BoardNotFound(f"rapport de pas u/v aberrant ({du / dv:.2f}) : grille {pat} invalide")
    obj = board_object_points(face.cols, face.rows, face.pitch_m)[:, :2]
    img_f = gray.astype(np.float32)

    def score(order):
        cc = c if order == 0 else c[::-1]
        H, _ = cv2.findHomography(obj, cc, 0)
        if H is None:
            return -1.0
        p = H @ np.array([face.dot_local_m[0], face.dot_local_m[1], 1.0])
        p = p[:2] / p[2]
        scale = math.sqrt(abs(np.linalg.det(H[:2, :2]))) / 1.0   # px par m (local)
        r = max(1.5, dot_radius_m * scale * 0.6)
        h, w = gray.shape
        if not (r + 2 < p[0] < w - r - 2 and r + 2 < p[1] < h - r - 2):
            return -1.0
        x0, x1 = int(p[0] - r), int(p[0] + r) + 1
        y0, y1 = int(p[1] - r), int(p[1] + r) + 1
        patch = img_f[y0:y1, x0:x1]
        gy, gx = np.mgrid[y0:y1, x0:x1]
        m = (gx - p[0]) ** 2 + (gy - p[1]) ** 2 <= r * r
        dot = float(patch[m].mean())
        # références noir/blanc : centres des carrés voisins du premier coin interne
        mid = (cc.reshape(face.rows, face.cols, 2))
        a, b = mid[0, 0], mid[0, 1]
        d = mid[1, 0]
        q_black = (a + b + d + mid[1, 1]) / 4.0
        def samp(q):
            x, y = int(round(q[0])), int(round(q[1]))
            return float(img_f[max(0, y - 2):y + 3, max(0, x - 2):x + 3].mean())
        # carré (0,0)-(1,1) est celui entre coins 0,1,cols,cols+1 ; son voisin est blanc
        white = samp(q_black + (b - a))        # carré voisin du premier carré interne
        black = samp(q_black)
        if abs(white - black) < 20:
            return -1.0
        return (max(white, black) - dot) / abs(white - black)

    s = [score(0), score(1)]
    best = int(np.argmax(s))
    other = 1 - best
    if s[best] < min_dot_score or (s[best] - s[other]) < min_margin:
        raise OrientationUncertain(
            f"orientation incertaine (scores détrompage {s[0]:.2f}/{s[1]:.2f}) : face {face.name}")
    corners = c if best == 0 else c[::-1].copy()
    return corners, {"dot_scores": s, "rotated_180": bool(best == 1)}


# --------------------------------------------------------------- Pose par face
def _project(obj, rvec, tvec, K, D):
    p, _ = cv2.projectPoints(np.asarray(obj, np.float64).reshape(-1, 1, 3), rvec, tvec, K, D)
    return p.reshape(-1, 2)


def _rms(a, b):
    return float(np.sqrt(np.mean(np.sum((a - b) ** 2, axis=1))))


def solve_face_pose(corners, face: FaceSpec, K, D, *, stage_B=None, stage_uv=None,
                    B_T_face: np.ndarray | None = None, ambiguity_ratio_min: float = 1.5):
    """C_T_face par solvePnPGeneric IPPE, test des deux solutions (chiralité, normale
    visible, reprojection, points indépendants étagés dans B), affinage LM.
    Retourne dict(C_T_face, rms_px, candidates, ambiguous, chosen_by)."""
    K = np.asarray(K, np.float64)
    D = np.asarray(D, np.float64).reshape(-1)
    obj = board_object_points(face.cols, face.rows, face.pitch_m)
    img = np.asarray(corners, np.float64).reshape(-1, 1, 2)
    n, rvecs, tvecs, _ = cv2.solvePnPGeneric(obj, img, K, D, flags=cv2.SOLVEPNP_IPPE)
    if n == 0:
        raise PoseRejected("IPPE sans solution")
    cands = []
    for rv, tv in zip(rvecs, tvecs):
        rv, tv = cv2.solvePnPRefineLM(obj, img, K, D, rv.copy(), tv.copy())
        T = rvec_tvec_to_T(rv, tv)
        Pc = (T[:3, :3] @ obj.T).T + T[:3, 3]
        chir = bool(np.all(Pc[:, 2] > 0))
        cam_in_face = inv_se3(T)[:3, 3]
        normal = bool(cam_in_face[2] < 0)          # face visible = côté -w
        rms = _rms(_project(obj, rv, tv, K, D), img.reshape(-1, 2))
        c = {"C_T_face": T, "rms_px": rms, "chirality": chir, "normal_ok": normal,
             "stage_rms_px": None}
        if stage_B is not None and B_T_face is not None:
            C_T_B = T @ inv_se3(B_T_face)
            r2, t2 = T_to_rvec_tvec(C_T_B)
            c["stage_rms_px"] = _rms(_project(stage_B, r2, t2, K, D), np.asarray(stage_uv, float))
        cands.append(c)
    valid = [c for c in cands if c["chirality"] and c["normal_ok"]]
    if not valid:
        raise PoseRejected("aucune solution IPPE ne passe chiralité+normale")
    chosen_by = "reprojection"
    if len(valid) > 1 and stage_B is not None and valid[0]["stage_rms_px"] is not None:
        valid.sort(key=lambda c: c["stage_rms_px"])
        chosen_by = "stage_points"
    else:
        valid.sort(key=lambda c: c["rms_px"])
    best = valid[0]
    ratio = (valid[1]["rms_px"] / max(best["rms_px"], 1e-9)) if len(valid) > 1 else float("inf")
    ambiguous = bool(chosen_by == "reprojection" and ratio < ambiguity_ratio_min)
    return {"C_T_face": best["C_T_face"], "rms_px": best["rms_px"], "candidates": cands,
            "ambiguity_ratio": None if math.isinf(ratio) else ratio, "ambiguous": ambiguous,
            "chosen_by": chosen_by}


# ------------------------------------------------------------ Calibration rig
@dataclass
class Intrinsics:
    role: str
    camera_id: str
    size_px: tuple[int, int]
    K: np.ndarray
    D: np.ndarray
    fingerprint: str
    source: str            # REAL | SYN
    doc: dict = field(default_factory=dict)


def load_intrinsics(path: str | Path) -> Intrinsics:
    d = load_doc(path)
    for k in ("K", "D", "size_px", "camera_id", "role", "source"):
        if d.get(k) is None:
            raise MissingMeasurement(f"{path}: champ {k} null/absent")
    return Intrinsics(role=d["role"], camera_id=d["camera_id"], size_px=tuple(d["size_px"]),
                      K=np.asarray(d["K"], float), D=np.asarray(d["D"], float).reshape(-1),
                      fingerprint=d.get("fingerprint") or fingerprint({"K": d["K"], "D": d["D"]}),
                      source=d["source"], doc=d)


def design_B_T_C() -> dict[str, np.ndarray]:
    f = load_doc(REPO_ROOT / "config" / "frames.yaml")
    return {"Top": validate_se3(f["design_B_T_Ct_cv"], "design Top"),
            "Side": validate_se3(f["design_B_T_Cs_cv"], "design Side")}


def calibrate_extrinsics(images: dict[str, np.ndarray], intr: dict[str, Intrinsics], jig: JigSpec,
                         *, stage: dict[str, dict] | None = None, source: str = "REAL",
                         dot_radius_m: float = 0.0008, enforce_design_gate: bool = True) -> dict:
    """B_T_C = B_T_J @ J_T_face @ inv(C_T_face) pour chaque vue, puis cohérence croisée.
    stage[view] = {"B": Nx3 points indépendants dans B, "uv": Nx2 pixels bruts}."""
    if source == "REAL" and not jig.as_built:
        raise MissingMeasurement("calibration réelle : cotes as-built du gabarit requises")
    out_views = {}
    for view in VIEWS:
        face = jig.faces[FACE_OF_VIEW[view]]
        gray = images[view]
        if gray.shape[1] != intr[view].size_px[0] or gray.shape[0] != intr[view].size_px[1]:
            raise M2Error(f"{view}: taille image {gray.shape[::-1]} != intrinsics {intr[view].size_px}")
        corners, info = detect_face_corners(gray, face, dot_radius_m=dot_radius_m)
        st = (stage or {}).get(view)
        B_T_face = jig.B_T_face(FACE_OF_VIEW[view])
        sol = solve_face_pose(corners, face, intr[view].K, intr[view].D,
                              stage_B=None if st is None else np.asarray(st["B"], float),
                              stage_uv=None if st is None else np.asarray(st["uv"], float),
                              B_T_face=B_T_face)
        B_T_C = B_T_face @ inv_se3(sol["C_T_face"])
        # affinage non planaire avec points étagés (si fournis)
        if st is not None:
            obj_b = np.vstack([(B_T_face[:3, :3] @ board_object_points(face.cols, face.rows,
                               face.pitch_m).T).T + B_T_face[:3, 3], np.asarray(st["B"], float)])
            img_p = np.vstack([corners, np.asarray(st["uv"], float)]).reshape(-1, 1, 2)
            rv, tv = T_to_rvec_tvec(inv_se3(B_T_C))
            rv, tv = cv2.solvePnPRefineLM(obj_b, img_p, intr[view].K, intr[view].D, rv, tv)
            B_T_C = inv_se3(rvec_tvec_to_T(rv, tv))
        validate_se3(B_T_C, f"B_T_C[{view}]")
        out_views[view] = {"B_T_C": B_T_C, "reproj_rms_px": sol["rms_px"],
                           "ambiguity_ratio": sol["ambiguity_ratio"], "ambiguous": sol["ambiguous"],
                           "chosen_by": sol["chosen_by"], "orientation": info,
                           "n_corners": int(len(corners)), "chirality_ok": True}
    B_T_Ct, B_T_Cs = out_views["Top"]["B_T_C"], out_views["Side"]["B_T_C"]
    Cs_T_Ct = inv_se3(B_T_Cs) @ B_T_Ct
    # contrôle de cohérence avec la conception (constantes nominales = cohérence seulement)
    des = design_B_T_C()
    dT, dR = pose_delta(des["Top"], B_T_Ct)
    sT, sR = pose_delta(des["Side"], B_T_Cs)
    consistency = {"top_vs_design": {"dt_mm": dT * 1e3, "dang_deg": math.degrees(dR)},
                   "side_vs_design": {"dt_mm": sT * 1e3, "dang_deg": math.degrees(sR)},
                   "tolerance": {"dt_mm": 20.0, "dang_deg": 5.0}}
    consistency["ok"] = bool(max(dT, sT) * 1e3 <= 20.0 and math.degrees(max(dR, sR)) <= 5.0)
    if enforce_design_gate and not consistency["ok"]:
        # garde grossière (face posée à 180 deg, gabarit mal monté, caméras interverties...) ;
        # les constantes nominales servent ici de contrôle de cohérence, jamais d'a priori.
        raise PoseRejected(
            f"pose hors cohérence avec la conception : Top {consistency['top_vs_design']['dt_mm']:.1f} mm/"
            f"{consistency['top_vs_design']['dang_deg']:.1f} deg, Side {consistency['side_vs_design']['dt_mm']:.1f} mm/"
            f"{consistency['side_vs_design']['dang_deg']:.1f} deg (tolérance 20 mm / 5 deg) : montage du gabarit à vérifier")
    return {"views": out_views, "Cs_T_Ct": Cs_T_Ct, "design_consistency": consistency}


def build_rig_doc(cal: dict, intr: dict[str, Intrinsics], jig: JigSpec, source: str) -> dict:
    cams = {}
    for v in VIEWS:
        cv = cal["views"][v]
        cams[v] = {"camera_id": intr[v].camera_id, "size_px": list(intr[v].size_px),
                   "K": intr[v].K, "D": intr[v].D, "intrinsics_fingerprint": intr[v].fingerprint,
                   "B_T_C": cv["B_T_C"], "reproj_rms_px": cv["reproj_rms_px"],
                   "ambiguity_ratio": cv["ambiguity_ratio"], "ambiguous": cv["ambiguous"],
                   "chosen_by": cv["chosen_by"], "orientation": cv["orientation"]}
    core = {"cameras": {v: {k: cams[v][k] for k in ("camera_id", "size_px", "K", "D", "B_T_C")}
                        for v in VIEWS}}
    fp = fingerprint(core)
    any_ambiguous = any(cams[v]["ambiguous"] for v in VIEWS)
    if source == "SYN":
        status = "SYN"
    else:
        status = "MEASURED_UNVALIDATED"
    return {"schema_version": SCHEMA_VERSION, "status": status, "source": source,
            "calibration_id": "rigcal-" + fp[:12], "fingerprint": fp,
            "units": {"length": "m", "angle": "rad"},
            "convention": "B_T_C transforme une colonne caméra OpenCV (+x droite,+y bas,+z scène) vers B",
            "cameras": cams, "Cs_T_Ct": cal["Cs_T_Ct"],
            "design_consistency": cal["design_consistency"],
            "jig": {"status": jig.status, "as_built": jig.as_built,
                    "fingerprint": fingerprint({"B_T_J": jig.B_T_J,
                                                "faces": {k: [f.J_T_face, f.pitch_m] for k, f in jig.faces.items()}})},
            "ambiguous_unconfirmed": any_ambiguous, "validation": None,
            "physical_use_allowed": False,
            "note": ("SYN : fixture de test, aucune émission physique." if source == "SYN" else
                     "Calibré sur données réelles ; validation indépendante (validate_rig) requise.")}


def write_design_stub(path: str | Path, *, overwrite: bool = False) -> dict:
    f = load_doc(REPO_ROOT / "config" / "frames.yaml")
    doc = {"schema_version": SCHEMA_VERSION, "status": "DESIGN", "source": None,
           "calibration_id": None, "fingerprint": None, "physical_use_allowed": False,
           "cameras": {v: {"camera_id": None, "size_px": None, "K": None, "D": None,
                           "B_T_C": None} for v in VIEWS},
           "design_reference": {"B_T_Ct_cv": f["design_B_T_Ct_cv"], "B_T_Cs_cv": f["design_B_T_Cs_cv"],
                                "usage": "cohérence et simulation uniquement"},
           "validation": None,
           "note": "Aucune mesure réelle : K, D, B_T_C = null interdisent rayons et pair.json réels."}
    dump_doc(path, doc, overwrite=overwrite)
    return doc


@dataclass
class Rig:
    doc: dict
    K: dict[str, np.ndarray]
    D: dict[str, np.ndarray]
    B_T_C: dict[str, np.ndarray]
    size_px: dict[str, tuple[int, int]]

    @property
    def status(self) -> str:
        return self.doc["status"]

    @property
    def source(self) -> str:
        return self.doc["source"]

    @property
    def fingerprint(self) -> str:
        return self.doc["fingerprint"]

    @property
    def calibration_id(self) -> str:
        return self.doc["calibration_id"]


def load_rig(path: str | Path = REPO_ROOT / "calibration" / "rig.yaml") -> Rig:
    d = load_doc(path)
    if d.get("status") == "DESIGN" or d.get("fingerprint") is None:
        raise MissingMeasurement(f"{path}: rig au statut DESIGN, K/D/B_T_C null -> fonction interdite")
    K, D, T, S = {}, {}, {}, {}
    for v in VIEWS:
        c = d["cameras"][v]
        if c.get("K") is None or c.get("B_T_C") is None:
            raise MissingMeasurement(f"{path}: cameras.{v} incomplet")
        K[v] = np.asarray(c["K"], float)
        D[v] = np.asarray(c["D"], float).reshape(-1)
        T[v] = validate_se3(c["B_T_C"], f"B_T_C[{v}]")
        S[v] = tuple(c["size_px"])
    core = {"cameras": {v: {"camera_id": d["cameras"][v]["camera_id"], "size_px": d["cameras"][v]["size_px"],
                            "K": d["cameras"][v]["K"], "D": d["cameras"][v]["D"],
                            "B_T_C": d["cameras"][v]["B_T_C"]} for v in VIEWS}}
    if fingerprint(core) != d["fingerprint"]:
        raise M2Error(f"{path}: empreinte de calibration incohérente (fichier modifié ?)")
    return Rig(d, K, D, T, S)


# ------------------------------------------------------ Rayons et triangulation
def pixel_ray_B(rig_or_K, view: str | None = None, uv=None, *, B_T_C=None, K=None):
    """Rayon dans B pour un pixel d'une image RECTIFIÉE (D nul, K effectif).
    Utilise strictement B_T_C calibrée. Retourne (origine B, direction unitaire B)."""
    if isinstance(rig_or_K, Rig):
        K = rig_or_K.K[view] if "K_eff" not in rig_or_K.doc else np.asarray(rig_or_K.doc["K_eff"][view])
        B_T_C = rig_or_K.B_T_C[view]
    else:
        K = rig_or_K
    uv = np.asarray(uv, float).reshape(-1, 2)
    d_c = (np.linalg.inv(K) @ np.hstack([uv, np.ones((len(uv), 1))]).T).T
    d_b = (B_T_C[:3, :3] @ d_c.T).T
    d_b /= np.linalg.norm(d_b, axis=1, keepdims=True)
    o = np.tile(B_T_C[:3, 3], (len(uv), 1))
    return o, d_b


def undistort_points_px(uv, K, D, K_new=None):
    """Pixels bruts -> pixels de l'image rectifiée (K_new, D nul)."""
    K_new = K if K_new is None else K_new
    p = cv2.undistortPoints(np.asarray(uv, np.float64).reshape(-1, 1, 2), K, D, P=K_new)
    return p.reshape(-1, 2)


def triangulate_midpoint(o1, d1, o2, d2):
    """Point milieu du segment minimal entre deux rayons ; retourne (X, distance de saut)."""
    o1, d1, o2, d2 = (np.asarray(a, float).reshape(-1, 3) for a in (o1, d1, o2, d2))
    X, gap = [], []
    for a, u, b, v in zip(o1, d1, o2, d2):
        w = a - b
        A = np.array([[u @ u, -u @ v], [u @ v, -v @ v]])
        rhs = -np.array([w @ u, w @ v])
        if abs(np.linalg.det(A)) < 1e-12:
            raise M2Error("rayons parallèles")
        s, t = np.linalg.solve(A, rhs)
        p1, p2 = a + s * u, b + t * v
        X.append((p1 + p2) / 2)
        gap.append(np.linalg.norm(p1 - p2))
    return np.array(X), np.array(gap)


# ------------------------------------------------------- Rectification + pair
def rectify(img: np.ndarray, K, D, *, alpha: float = 0.0, crop: bool = False):
    """Undistort UNE fois. Retourne (image, K_eff, D_nul, origine_crop, ROI valide)."""
    h, w = img.shape[:2]
    K_new, roi = cv2.getOptimalNewCameraMatrix(K, D, (w, h), alpha, (w, h))
    m1, m2 = cv2.initUndistortRectifyMap(K, D, None, K_new, (w, h), cv2.CV_32FC1)
    out = cv2.remap(img, m1, m2, cv2.INTER_LINEAR)
    origin = (0, 0)
    if crop:
        x, y, rw, rh = roi
        if rw <= 0 or rh <= 0:
            raise M2Error("ROI valide vide")
        out = out[y:y + rh, x:x + rw]
        K_new = K_new.copy()
        K_new[0, 2] -= x
        K_new[1, 2] -= y
        origin = (int(x), int(y))
    return out, K_new, np.zeros(5), origin, tuple(int(v) for v in roi)


def write_pair(rig: Rig, run_id: str, frames: dict[str, np.ndarray], timestamps_ns: dict[str, int],
               *, runs_dir: str | Path = REPO_ROOT / "runs", stable: bool, source: str,
               clock: dict | None = None, pixel_domain: str = "undistorted", sync: dict | None = None,
               crop: bool = False, repo_root: str | Path = REPO_ROOT) -> Path:
    """Écrit runs/<id>/pair.json (+ images). Refuse un run existant et un rig non adapté."""
    if rig.source == "SYN" and source != "SYN":
        raise M2Error("rig SYN utilisé pour une paire non SYN")
    if source == "SYN" and rig.source != "SYN":
        raise M2Error("paire SYN avec un rig réel : mélange interdit")
    if source == "SYN" and (clock is None or clock.get("kind") != "simulated"):
        raise M2Error("paire SYN : horloge simulée explicite requise")
    if source == "REAL" and rig.status not in ("VALIDATED", "MEASURED_UNVALIDATED"):
        raise MissingMeasurement(f"rig {rig.status} : pair.json réel interdit")
    run_dir = Path(runs_dir) / run_id
    run_dir.mkdir(parents=True, exist_ok=False)      # jamais de réutilisation silencieuse
    views = {}
    for v in VIEWS:
        img = frames[v]
        if pixel_domain == "undistorted":
            img, K_eff, D_eff, origin, roi = rectify(img, rig.K[v], rig.D[v], crop=crop)
        else:
            K_eff, D_eff, origin, roi = rig.K[v], rig.D[v], (0, 0), (0, 0, img.shape[1], img.shape[0])
        rel = Path(os.path.relpath(run_dir / f"{v.lower()}.png", repo_root))   # relatif à la racine
        cv2.imwrite(str(run_dir / f"{v.lower()}.png"), img)
        views[v] = {"image": rel.as_posix(), "size_px": [int(img.shape[1]), int(img.shape[0])],
                    "timestamp_ns": int(timestamps_ns[v]), "K": K_eff, "D": D_eff,
                    "B_T_C": rig.B_T_C[v], "camera_id": rig.doc["cameras"][v]["camera_id"],
                    "crop_origin_px": list(origin), "valid_roi_px": list(roi)}
    doc = {"schema_version": SCHEMA_VERSION, "pair_id": run_id, "calibration_id": rig.calibration_id,
           "calibration_fingerprint": rig.fingerprint, "status": "SYN" if source == "SYN" else "OK",
           "source": source, "stable": bool(stable), "pixel_domain": pixel_domain,
           "clock": clock or {"kind": "CLOCK_MONOTONIC"}, "views": views}
    if sync:
        doc["sync"] = sync
    dump_doc(run_dir / "pair.json", doc)
    return run_dir / "pair.json"


def validate_pair_doc(doc: dict, schema_path: str | Path = REPO_ROOT / "schemas" / "pair.schema.json"):
    """Schéma JSON + contrôles sémantiques (SO(3), D nul si rectifié, horloge monotone)."""
    import jsonschema
    schema = load_doc(schema_path)
    jsonschema.Draft202012Validator(schema).validate(doc)
    for v in VIEWS:
        validate_se3(doc["views"][v]["B_T_C"], f"pair.B_T_C[{v}]")
        K = np.asarray(doc["views"][v]["K"], float)
        if K[2].tolist() != [0, 0, 1] or K[0, 0] <= 0 or K[1, 1] <= 0:
            raise M2Error(f"K invalide en {v}")
    return True


# ------------------------------------------------------------------------ CLI
def _cmd_init_design(a):
    write_design_stub(a.out, overwrite=a.overwrite)
    print(f"stub DESIGN écrit : {a.out}")


def _cmd_calibrate(a):
    source = "SYN" if a.simulation else "REAL"
    if source == "SYN" and Path(a.out).resolve() == (REPO_ROOT / "calibration" / "rig.yaml").resolve():
        raise M2Error("un rig SYN ne s'écrit jamais sur calibration/rig.yaml")
    jig = load_jig(a.jig, allow_nominal=a.simulation)
    intr = {"Top": load_intrinsics(a.top_intrinsics), "Side": load_intrinsics(a.side_intrinsics)}
    for v in VIEWS:
        if intr[v].source != source:
            raise M2Error(f"intrinsics {v} source={intr[v].source} != {source}")
    imgs = {"Top": cv2.imread(a.top_image, cv2.IMREAD_GRAYSCALE),
            "Side": cv2.imread(a.side_image, cv2.IMREAD_GRAYSCALE)}
    if any(i is None for i in imgs.values()):
        raise M2Error("image illisible")
    cal = calibrate_extrinsics(imgs, intr, jig, source=source)
    doc = build_rig_doc(cal, intr, jig, source)
    dump_doc(a.out, doc, overwrite=a.overwrite)
    print(json.dumps({"status": doc["status"], "calibration_id": doc["calibration_id"],
                      "rms_px": {v: doc["cameras"][v]["reproj_rms_px"] for v in VIEWS}}, indent=2))


def _cmd_ray(a):
    rig = load_rig(a.rig)
    o, d = pixel_ray_B(rig, a.view, [a.uv])
    print(json.dumps({"origin_B_m": o[0].tolist(), "direction_B": d[0].tolist()}))


def _cmd_pair(a):
    rig = load_rig(a.rig)
    frames = {"Top": cv2.imread(a.top_image), "Side": cv2.imread(a.side_image)}
    p = write_pair(rig, a.run_id, frames, {"Top": a.t_top_ns, "Side": a.t_side_ns},
                   runs_dir=a.runs_dir, stable=a.stable, source=a.source,
                   clock={"kind": "simulated", "origin_ns": 0} if a.source == "SYN" else None)
    print(p)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    s = sub.add_parser("init-design"); s.add_argument("--out", default=str(REPO_ROOT / "calibration/rig.yaml"))
    s.add_argument("--overwrite", action="store_true"); s.set_defaults(f=_cmd_init_design)
    s = sub.add_parser("calibrate")
    s.add_argument("--top-image", required=True); s.add_argument("--side-image", required=True)
    s.add_argument("--top-intrinsics", default=str(REPO_ROOT / "calibration/top.yaml"))
    s.add_argument("--side-intrinsics", default=str(REPO_ROOT / "calibration/side.yaml"))
    s.add_argument("--jig", default=str(REPO_ROOT / "calibration/jig.yaml"))
    s.add_argument("--out", default=str(REPO_ROOT / "calibration/rig.yaml"))
    s.add_argument("--simulation", action="store_true", help="données SYN, cotes nominales autorisées")
    s.add_argument("--overwrite", action="store_true"); s.set_defaults(f=_cmd_calibrate)
    s = sub.add_parser("ray"); s.add_argument("--rig", default=str(REPO_ROOT / "calibration/rig.yaml"))
    s.add_argument("--view", choices=VIEWS, required=True)
    s.add_argument("--uv", type=float, nargs=2, required=True); s.set_defaults(f=_cmd_ray)
    s = sub.add_parser("pair"); s.add_argument("--rig", default=str(REPO_ROOT / "calibration/rig.yaml"))
    s.add_argument("--top-image", required=True); s.add_argument("--side-image", required=True)
    s.add_argument("--t-top-ns", type=int, required=True); s.add_argument("--t-side-ns", type=int, required=True)
    s.add_argument("--run-id", required=True); s.add_argument("--runs-dir", default=str(REPO_ROOT / "runs"))
    s.add_argument("--source", choices=("REAL", "SYN"), default="REAL")
    s.add_argument("--stable", action="store_true"); s.set_defaults(f=_cmd_pair)
    a = ap.parse_args(argv)
    try:
        a.f(a)
    except (M2Error, OSError) as e:
        print(f"REFUS: {type(e).__name__}: {e}", file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    sys.exit(main())
