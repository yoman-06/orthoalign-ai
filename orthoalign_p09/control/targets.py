#!/usr/bin/env python3
"""M4 - Erreur relative F1/F2, pose plateforme courante et cible, déplacement chariot.

Conventions : A_T_D transforme une colonne de D vers A ; matrices 4x4 en lignes ; m et rad ;
R = Rz(yaw) Ry(pitch) Rx(roll). B=P09, P=P11, F1=T01, F2=T02, A=B_T_F1, D=B_T_F2.

    E        = inv(inv(A) D) Gc            (dans F2 courant)
    P_now    = D inv(M2)
    P_star   = A Gc inv(M2)
    delta_t  = t_star - t_now ;  delta_R = R_star R_nowT
Gc réel par classe et M2 par montage physique sont EXIGÉS : null => MissingMeasurement.
Les fixtures SIM (allow_sim=True) servent aux tests et sont toujours étiquetées.
Le Tx historique 0,177218259 n'est PAS utilisé : il ne donne pas le jeu de 0,30 mm.
"""
from __future__ import annotations

import math
import sys
from dataclasses import dataclass
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from calibration.rig_to_base import (REPO_ROOT, M2Error, MissingMeasurement, inv_se3,  # noqa: E402
                                     load_doc, make_T, rpy_to_R, validate_se3)

CLASS_NAMES = {0: "transversale", 1: "oblique_30", 2: "chevron"}
SIM_GC_X_M = 0.164500001           # config/golden.yaml : transversale_mesh_reference (calcul géométrique)
SIM_FRACTURE_X_F2_M = -0.08185      # config/golden.yaml : x_tip_F2_m (transversale)


def Tx(x: float) -> np.ndarray:
    return make_T(np.eye(3), [x, 0, 0])


def Tz(z: float) -> np.ndarray:
    return make_T(np.eye(3), [0, 0, z])


def Rx(a: float) -> np.ndarray:
    return make_T(rpy_to_R(a, 0, 0), [0, 0, 0])


def log_so3(R: np.ndarray) -> np.ndarray:
    """Vecteur rotation (rad) de R in SO(3), stable près de 0 et de pi."""
    c = (np.trace(R) - 1) / 2
    ang = math.acos(max(-1.0, min(1.0, c)))
    if ang < 1e-9:
        return np.zeros(3)
    if math.pi - ang < 1e-6:
        w, v = np.linalg.eigh((R + R.T) / 2)
        ax = v[:, np.argmax(w)]
        s = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
        ax = ax if ax @ s >= 0 else -ax
        return ax * ang
    return ang / (2 * math.sin(ang)) * np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])


def pose_error(Ta: np.ndarray, Tb: np.ndarray) -> tuple[float, float]:
    """(mm, deg) entre deux poses, affichage seulement."""
    D = inv_se3(Ta) @ Tb
    return float(np.linalg.norm(D[:3, 3]) * 1e3), math.degrees(float(np.linalg.norm(log_so3(D[:3, :3]))))


@dataclass
class Golden:
    class_id: int
    Gc: np.ndarray
    gap_m: float | None
    source: str                       # "REAL" | "SIM_FIXTURE"


def load_golden(class_id: int, *, allow_sim: bool = False, path=REPO_ROOT / "config" / "golden.yaml") -> Golden:
    if class_id not in CLASS_NAMES:
        raise M2Error(f"class_id inconnu : {class_id}")
    g = load_doc(path)["real_Gc"][CLASS_NAMES[class_id]]
    if g.get("F1_T_F2_at_approved_reduction") is not None:
        return Golden(class_id, validate_se3(g["F1_T_F2_at_approved_reduction"], "Gc"), g.get("measured_gap_m"), "REAL")
    if not allow_sim:
        raise MissingMeasurement(f"golden.real_Gc.{CLASS_NAMES[class_id]} = null : Gc réel exigé par classe "
                                 "(le Tx historique 0,177218259 ne donne pas le jeu de 0,30 mm)")
    # FIXTURE SIM : distincte par classe pour tester la bascule de classe ; PAS une géométrie d'os.
    return Golden(class_id, Tx(SIM_GC_X_M + 0.001 * class_id), 0.0003, "SIM_FIXTURE")


def mount_M2(r2_rad: float, *, real_M2=None, allow_sim: bool = False) -> tuple[np.ndarray, str]:
    """M2 par montage physique reproductible. Formule SIM : Tx(0.002) Rx(r2) (config/mounts.yaml)."""
    if real_M2 is not None:
        return validate_se3(real_M2, "M2"), "REAL"
    real = load_doc(REPO_ROOT / "config" / "mounts.yaml")["real"]["M2_per_reproducible_mount_and_class"]
    if real is not None:
        raise M2Error("M2 réel présent dans mounts.yaml : l'appelant doit le sélectionner par montage et classe")
    if not allow_sim:
        raise MissingMeasurement("mounts.real.M2_per_reproducible_mount_and_class = null : M2 réel exigé")
    return Tx(0.002) @ Rx(r2_rad), "SIM_FORMULA"


def jaw_poses(A: np.ndarray, D: np.ndarray, r1: float, M2: np.ndarray) -> dict:
    """B_T_pince1 = A Rx(-r1) ; B_T_pince2 = D inv(M2)."""
    return {"B_T_pince1": A @ Rx(-r1), "B_T_pince2": D @ inv_se3(M2)}


def relative_error(A: np.ndarray, D: np.ndarray, Gc: np.ndarray) -> np.ndarray:
    return inv_se3(inv_se3(A) @ D) @ Gc


def fracture_points_sim(class_id: int, n: int = 7, radius: float = 0.012) -> np.ndarray:
    """FIXTURE SIM : grille plane sur la face de fracture de F2 (x = x_tip_F2). Les vraies surfaces
    viennent des maillages OBJ de assets/bones (absents ici)."""
    g = np.linspace(-radius, radius, n)
    yy, zz = np.meshgrid(g, g)
    return np.column_stack([np.full(yy.size, SIM_FRACTURE_X_F2_M), yy.ravel(), zz.ravel()])


def compute_targets(A: np.ndarray, D: np.ndarray, Gc: np.ndarray, M2: np.ndarray,
                    frac_pts_F2: np.ndarray | None = None) -> dict:
    A, D, Gc, M2 = (validate_se3(x, n) for x, n in ((A, "A"), (D, "D"), (Gc, "Gc"), (M2, "M2")))
    E = relative_error(A, D, Gc)
    P_now = D @ inv_se3(M2)
    P_star = A @ Gc @ inv_se3(M2)
    out = {"E": E, "B_T_P": P_now, "B_T_P_star": P_star,
           "delta_t_B_m": P_star[:3, 3] - P_now[:3, 3],
           "delta_R_B": P_star[:3, :3] @ P_now[:3, :3].T,
           "log_so3_E_rad": log_so3(E[:3, :3]), "E_translation_m": E[:3, 3].copy()}
    if frac_pts_F2 is not None:
        d = np.linalg.norm(frac_pts_F2 - ((E[:3, :3] @ frac_pts_F2.T).T + E[:3, 3]), axis=1)
        out["fracture_mm"] = {"mean": float(d.mean() * 1e3), "max": float(d.max() * 1e3), "n": int(len(d))}
    return out


def carriage_shifted(P_star: np.ndarray, d: float) -> np.ndarray:
    """A' = Tx(d) A  =>  P_star(d) = Tx(d) P_star (d en B)."""
    return Tx(d) @ P_star


F1_FREE = (0, 0, 0, 1, 0, 1)      # [rot x,y,z, trans x,y,z] (config/carriage.yaml)


def apply_f1_direction(A: np.ndarray, i: int, eps: float) -> np.ndarray:
    """Perturbe F1 le long de la direction i (rotation puis translation, repère B) en ne gardant que les
    directions libres : tout le reste est projeté à zéro, comme le fait un Link M3T à directions libres."""
    if not F1_FREE[i]:
        return A.copy()
    T = A.copy()
    if i >= 3:
        T[i - 3, 3] += eps
    return T
