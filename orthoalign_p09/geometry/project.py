"""geometry/project.py — M1 : transformations, projection et rendu z-buffer.

Conventions (config/frames.yaml, config/mounts.yaml)
----------------------------------------------------
* A_T_D transforme un vecteur colonne du repère D vers A. Matrices 4x4 en lignes.
* B=P09, P=P11, F1=T01, F2=T02, W=monde du générateur. Unités internes : mètres, radians.
* R = Rz(yaw) Ry(pitch) Rx(roll).
* Caméras synthétiques : B_T_Ccv = B_T_W @ metres(camera_vers_monde) @ diag(1,-1,-1,1)
  (la conversion caméra Blender -> OpenCV se fait à droite, uniquement pour les caméras).
* Objets : B_T_Fi = B_T_W @ metres(objets_vers_monde[Ti]). Les montages sont déjà inclus.
* Pinces (jamais de rotation de montage) :
    mors gauche (repère de pince gauche) = B_T_F1 @ Rx(-r1)          (F1_T_jaw_left)
    mors mobile (repère P)               = B_T_F2 @ inv(M2),  M2 = Tx(0.002) @ Rx(r2)

Convention centre-pixel
-----------------------
``convention="corner"`` (défaut, Blender/graphique) : le pixel (i, j) couvre [i, i+1) x [j, j+1),
son centre est en (i+0.5, j+0.5) dans les coordonnées continues de K (cx = w/2 au centre image).
``convention="opencv"`` : le centre du pixel (i, j) est en (i, j) (cx = (w-1)/2 au centre image).
La rastérisation échantillonne au centre du pixel selon la convention. project_points renvoie
les coordonnées continues brutes u = fx*X/Z + cx (aucun décalage ajouté) ; l'indice de pixel
est floor(u) en "corner" et round(u) en "opencv". Basculer de convention décale la grille
d'échantillonnage d'un demi-pixel : c'est le test de décalage de demi-pixel de verify_syn.

Profondeur
----------
depth_m = coordonnée Z de la caméra OpenCV (m) ; np.inf là où aucun triangle n'est visible.
id_map = instance_id (entier >= 1) du triangle visible ; 0 = fond. L'identifiant d'instance
est distinct du rôle mécanique (T01, T02, jaw_*) qui est porté par ``role`` séparément.
"""
from __future__ import annotations

import copy
import math
from pathlib import Path
from typing import Dict, Iterable, List, Mapping, Optional, Sequence, Tuple

import numpy as np
import ctypes
from pathlib import Path

_native = None
_binary = Path(__file__).resolve().parents[1] / "build" / "raster.so"
if _binary.is_file():
    _native = ctypes.CDLL(str(_binary)).draw
    _double = np.ctypeslib.ndpointer(dtype=np.float64, flags="C_CONTIGUOUS")
    _native.argtypes = [_double, np.ctypeslib.ndpointer(dtype=np.int64, flags="C_CONTIGUOUS"),
                        ctypes.c_int, _double, ctypes.c_int, ctypes.c_int, ctypes.c_double,
                        _double, np.ctypeslib.ndpointer(dtype=np.int32, flags="C_CONTIGUOUS"), ctypes.c_int]
    _native.restype = None

CAM_BLENDER_TO_CV = np.diag([1.0, -1.0, -1.0, 1.0])
MM_TO_M = 0.001
NEAR_DEFAULT_M = 0.01
SCENE_MAX_ABS_M = 5.0  # |t| > 5 m dans le banc => très probablement des mm non convertis

# Rattachement des maillages d'obstacles à un repère de pince.
# HYPOTHÈSE (le prompt ne nomme pas les maillages gauches/droits) : Banc.* = mors gauches
# (repère de pince gauche), Pince_mobile_* = mors mobiles (repère P). À confirmer sur le kit.
OCCLUDER_FRAME = {
    "Banc.040": "jaw_left",
    "Banc.041": "jaw_left",
    "Pince_mobile_A": "P",
    "Pince_mobile_B": "P",
}


# ----------------------------------------------------------------------------- rotations
def rx(a: float) -> np.ndarray:
    c, s = math.cos(a), math.sin(a)
    T = np.eye(4)
    T[:3, :3] = [[1, 0, 0], [0, c, -s], [0, s, c]]
    return T


def ry(a: float) -> np.ndarray:
    c, s = math.cos(a), math.sin(a)
    T = np.eye(4)
    T[:3, :3] = [[c, 0, s], [0, 1, 0], [-s, 0, c]]
    return T


def rz(a: float) -> np.ndarray:
    c, s = math.cos(a), math.sin(a)
    T = np.eye(4)
    T[:3, :3] = [[c, -s, 0], [s, c, 0], [0, 0, 1]]
    return T


def tx(x: float) -> np.ndarray:
    T = np.eye(4)
    T[0, 3] = x
    return T


def rpy_to_T(roll: float, pitch: float, yaw: float, t: Sequence[float] = (0, 0, 0)) -> np.ndarray:
    """R = Rz(yaw) Ry(pitch) Rx(roll), radians, translation en mètres."""
    T = rz(yaw) @ ry(pitch) @ rx(roll)
    T[:3, 3] = t
    return T


def T_to_rpy(T: np.ndarray) -> Tuple[float, float, float]:
    """Inverse de rpy_to_T (radians)."""
    R = T[:3, :3]
    pitch = -math.asin(max(-1.0, min(1.0, R[2, 0])))
    if abs(R[2, 0]) < 1 - 1e-12:
        roll = math.atan2(R[2, 1], R[2, 2])
        yaw = math.atan2(R[1, 0], R[0, 0])
    else:  # gimbal lock
        roll = math.atan2(-R[1, 2], R[1, 1])
        yaw = 0.0
    return roll, pitch, yaw


def inv_T(T: np.ndarray) -> np.ndarray:
    R, t = T[:3, :3], T[:3, 3]
    out = np.eye(4)
    out[:3, :3] = R.T
    out[:3, 3] = -R.T @ t
    return out


# ------------------------------------------------------------------------------ validation
class GeometryError(ValueError):
    pass


def as_T(M, name: str = "T", atol: float = 1e-6) -> np.ndarray:
    """Convertit en 4x4 float64 et valide : fini, dernière ligne [0,0,0,1], R dans SO(3), det=+1."""
    T = np.asarray(M, dtype=np.float64)
    if T.shape != (4, 4):
        raise GeometryError(f"{name}: forme {T.shape} != (4,4)")
    if not np.all(np.isfinite(T)):
        raise GeometryError(f"{name}: valeurs non finies")
    if not np.allclose(T[3], [0, 0, 0, 1], atol=atol):
        raise GeometryError(f"{name}: dernière ligne {T[3].tolist()} != [0,0,0,1]")
    R = T[:3, :3]
    if not np.allclose(R @ R.T, np.eye(3), atol=atol):
        raise GeometryError(f"{name}: R non orthonormale")
    d = float(np.linalg.det(R))
    if abs(d - 1.0) > atol:
        raise GeometryError(f"{name}: det(R)={d:.6f} != +1")
    return T


def as_K(K, name: str = "K") -> np.ndarray:
    K = np.asarray(K, dtype=np.float64)
    if K.shape != (3, 3) or not np.all(np.isfinite(K)):
        raise GeometryError(f"{name}: K invalide")
    if not (K[0, 0] > 0 and K[1, 1] > 0) or not np.allclose(K[2], [0, 0, 1]) or K[1, 0] != 0:
        raise GeometryError(f"{name}: K non pinhole (fx,fy>0, dernière ligne [0,0,1])")
    return K


# ---------------------------------------------------------------------------------- unités
def metres(T_mm) -> np.ndarray:
    """Matrice source (translation en mm) -> mètres. Les rotations ne changent pas.
    À appeler UNE SEULE fois sur chaque matrice brute."""
    T = as_T(T_mm, "metres(T_mm)").copy()
    T[:3, 3] *= MM_TO_M
    return T


def convert_suffixed_units(obj):
    """Convertit une seule fois les clés suffixées *_mm -> *_m et *_deg -> *_rad.

    Retourne une copie profonde ; un second passage lève GeometryError (marqueur _units_converted).
    Les dict imbriqués et listes de dict sont traités récursivement.
    """
    if isinstance(obj, Mapping):
        if obj.get("_units_converted"):
            raise GeometryError("conversion d'unités déjà appliquée (double conversion refusée)")
        out = {}
        for k, v in obj.items():
            if k == "_units_converted":
                continue
            if isinstance(k, str) and k.endswith("_mm"):
                out[k[:-3] + "_m"] = _scale(v, MM_TO_M)
            elif isinstance(k, str) and k.endswith("_deg"):
                out[k[:-4] + "_rad"] = _scale(v, math.pi / 180.0)
            else:
                out[k] = convert_suffixed_units(v) if isinstance(v, (Mapping, list)) else copy.deepcopy(v)
        out["_units_converted"] = True
        return out
    if isinstance(obj, list):
        return [convert_suffixed_units(v) if isinstance(v, (Mapping, list)) else copy.deepcopy(v) for v in obj]
    return copy.deepcopy(obj)


def _scale(v, f):
    if isinstance(v, (list, tuple)):
        return [_scale(x, f) for x in v]
    if isinstance(v, Mapping):
        return {k: _scale(x, f) for k, x in v.items()}
    return float(v) * f


def check_translation_scale(T_B: np.ndarray, name: str, max_abs_m: float = SCENE_MAX_ABS_M) -> List[str]:
    """Contrôle de cohérence d'échelle : détecte mm pris pour m (×1000) ou double conversion (×0.001)."""
    t = np.asarray(T_B)[:3, 3]
    issues = []
    if np.max(np.abs(t)) > max_abs_m:
        issues.append(f"{name}: |t|max={np.max(np.abs(t)):.3f} m > {max_abs_m} m (mm non convertis ? erreur x1000)")
    return issues


# ---------------------------------------------------------------------------- poses de scène
def cam_B_T_Ccv(B_T_W, camera_vers_monde_mm, flip: bool = True) -> np.ndarray:
    """B_T_Ccv = B_T_W @ metres(camera_vers_monde) @ diag(1,-1,-1,1).  flip=False sert aux tests négatifs."""
    T = as_T(B_T_W, "B_T_W") @ metres(camera_vers_monde_mm)
    return T @ CAM_BLENDER_TO_CV if flip else T


def frag_B_T_F(B_T_W, objet_vers_monde_mm) -> np.ndarray:
    """B_T_Fi = B_T_W @ metres(objets_vers_monde[Ti]) ; montages déjà inclus, pas de Rx ajouté."""
    return as_T(B_T_W, "B_T_W") @ metres(objet_vers_monde_mm)


def M2_matrix(r2_rad: float) -> np.ndarray:
    return tx(0.002) @ rx(r2_rad)


def jaw_poses(B_T_F1, B_T_F2, r1_deg: float, r2_deg: float) -> Dict[str, np.ndarray]:
    """Repères de pince dans B. Les rotations de montage sont retirées, jamais appliquées aux pinces.

    jaw_left = B_T_F1 @ Rx(-r1)        (F1_T_jaw_left = Rx(-r1))
    P        = B_T_F2 @ inv(M2)        (F2_T_jaw_mobile = inv(M2) = Rx(-r2) @ Tx(-0.002))
    """
    r1, r2 = math.radians(r1_deg), math.radians(r2_deg)
    return {
        "jaw_left": as_T(B_T_F1, "B_T_F1") @ rx(-r1),
        "P": as_T(B_T_F2, "B_T_F2") @ inv_T(M2_matrix(r2)),
    }


def world_vertices_to_P(vertices_W_mm: np.ndarray, W_T_P_home) -> np.ndarray:
    """Export d'un maillage monde (mm, générateur) vers P : inv(W_T_P_home) puis mm->m, une seule fois."""
    V = np.asarray(vertices_W_mm, dtype=np.float64)
    Vh = np.c_[V * MM_TO_M, np.ones(len(V))]
    W_T_P_m = as_T(W_T_P_home, "W_T_P_home")  # déjà en mètres (config/mounts.yaml)
    return (inv_T(W_T_P_m) @ Vh.T).T[:, :3]


# ------------------------------------------------------------------------------------ OBJ
def load_obj(path, scale_to_m: float = 1.0) -> Tuple[np.ndarray, np.ndarray]:
    """Lit un OBJ (v / f, indices >0 ou <0, polygones triangulés en éventail). Aucun recentrage."""
    verts: List[List[float]] = []
    faces: List[List[int]] = []
    for line in Path(path).read_text().splitlines():
        parts = line.split()
        if not parts:
            continue
        if parts[0] == "v" and len(parts) >= 4:
            verts.append([float(parts[1]), float(parts[2]), float(parts[3])])
        elif parts[0] == "f" and len(parts) >= 4:
            idx = []
            for tok in parts[1:]:
                i = int(tok.split("/")[0])
                idx.append(i - 1 if i > 0 else len(verts) + i)
            for k in range(1, len(idx) - 1):
                faces.append([idx[0], idx[k], idx[k + 1]])
    V = np.asarray(verts, dtype=np.float64) * float(scale_to_m)
    F = np.asarray(faces, dtype=np.int64).reshape(-1, 3)
    if len(V) == 0 or len(F) == 0:
        raise GeometryError(f"OBJ vide : {path}")
    if F.min() < 0 or F.max() >= len(V):
        raise GeometryError(f"OBJ indices hors bornes : {path}")
    return V, F


# ---------------------------------------------------------------------------- projection
def project_points(K, B_T_C, points_B, convention: str = "corner") -> Tuple[np.ndarray, np.ndarray]:
    """Projette des points du repère B. Retourne (uv (N,2) continus, z (N,) profondeur caméra).

    u = fx*X/Z + cx ; v = fy*Y/Z + cy, avec (X,Y,Z) = inv(B_T_C) @ p. Points à Z<=0 : uv=nan.
    ``convention`` ne modifie pas uv ; elle fixe seulement la correspondance indice <-> centre
    (voir docstring du module). Elle est validée ici pour éviter les fautes de frappe.
    """
    if convention not in ("corner", "opencv"):
        raise GeometryError(f"convention inconnue : {convention}")
    K = as_K(K)
    T = as_T(B_T_C, "B_T_C")
    P = np.atleast_2d(np.asarray(points_B, dtype=np.float64))
    Pc = (inv_T(T) @ np.c_[P, np.ones(len(P))].T).T[:, :3]
    z = Pc[:, 2]
    with np.errstate(divide="ignore", invalid="ignore"):
        u = K[0, 0] * Pc[:, 0] / z + K[0, 2]
        v = K[1, 1] * Pc[:, 1] / z + K[1, 2]
    uv = np.c_[u, v]
    uv[z <= 0] = np.nan
    return uv, z


def pixel_index(uv: np.ndarray, convention: str = "corner") -> np.ndarray:
    return np.floor(uv).astype(int) if convention == "corner" else np.rint(uv).astype(int)


# ------------------------------------------------------------------------------- rendu
def _clip_near(tri: np.ndarray, near: float) -> List[np.ndarray]:
    """Découpe un triangle caméra au plan Z=near (Sutherland-Hodgman) -> 0, 1 ou 2 triangles."""
    inside = tri[:, 2] >= near
    if inside.all():
        return [tri]
    if not inside.any():
        return []
    poly = []
    for i in range(3):
        a, b = tri[i], tri[(i + 1) % 3]
        ina, inb = a[2] >= near, b[2] >= near
        if ina:
            poly.append(a)
        if ina != inb:
            s = (near - a[2]) / (b[2] - a[2])
            poly.append(a + s * (b - a))
    if len(poly) < 3:
        return []
    return [np.array([poly[0], poly[k], poly[k + 1]]) for k in range(1, len(poly) - 1)]


def _raster_triangle(tri_cam, K, W, H, off, zbuf, idbuf, iid) -> None:
    z = tri_cam[:, 2]
    x = K[0, 0] * tri_cam[:, 0] / z + K[0, 2]
    y = K[1, 1] * tri_cam[:, 1] / z + K[1, 2]
    area = (x[1] - x[0]) * (y[2] - y[0]) - (x[2] - x[0]) * (y[1] - y[0])
    if abs(area) < 1e-14:
        return
    i0 = max(int(math.ceil(x.min() - off)), 0)
    i1 = min(int(math.floor(x.max() - off)), W - 1)
    j0 = max(int(math.ceil(y.min() - off)), 0)
    j1 = min(int(math.floor(y.max() - off)), H - 1)
    if i0 > i1 or j0 > j1:
        return
    px = np.arange(i0, i1 + 1, dtype=np.float64)[None, :] + off
    py = np.arange(j0, j1 + 1, dtype=np.float64)[:, None] + off
    w0 = ((x[1] - px) * (y[2] - py) - (x[2] - px) * (y[1] - py)) / area
    w1 = ((x[2] - px) * (y[0] - py) - (x[0] - px) * (y[2] - py)) / area
    w2 = 1.0 - w0 - w1
    eps = -1e-9
    cover = (w0 >= eps) & (w1 >= eps) & (w2 >= eps)
    if not cover.any():
        return
    inv_z = w0 / z[0] + w1 / z[1] + w2 / z[2]  # interpolation perspective correcte : 1/z linéaire
    with np.errstate(divide="ignore", invalid="ignore"):
        depth = 1.0 / inv_z
    sub_z = zbuf[j0 : j1 + 1, i0 : i1 + 1]
    sub_id = idbuf[j0 : j1 + 1, i0 : i1 + 1]
    upd = cover & (inv_z > 0) & (depth < sub_z)
    sub_z[upd] = depth[upd]
    sub_id[upd] = iid


def render_scene(views: Mapping[str, Mapping], instances: Sequence[Mapping],
                 near: float = NEAR_DEFAULT_M, convention: str = "corner") -> Dict[str, Dict]:
    """Rend depth_m et id_map par vue (z-buffer de triangles, occultation mutuelle).

    views[name] = {"K": 3x3, "size_px": [w, h], "B_T_C": 4x4 (OpenCV, mètres)}
    instances[k] = {"instance_id": int>=1 unique, "role": str, "vertices": (N,3) m dans le repère
                    local, "faces": (M,3) int, "B_T_obj": 4x4 m}
    Retour par vue : {"depth_m": float32 (H,W) (inf = fond), "id_map": int32 (H,W) (0 = fond),
                      "silhouettes": {instance_id: bool (H,W)} (parties VISIBLES), "roles": {instance_id: role}}.
    """
    if convention not in ("corner", "opencv"):
        raise GeometryError(f"convention inconnue : {convention}")
    off = 0.5 if convention == "corner" else 0.0
    ids = [int(i["instance_id"]) for i in instances]
    if len(set(ids)) != len(ids) or any(i < 1 for i in ids):
        raise GeometryError("instance_id doit être unique et >= 1 (0 = fond)")
    out: Dict[str, Dict] = {}
    for name, view in views.items():
        K = as_K(view["K"], f"{name}.K")
        W, H = int(view["size_px"][0]), int(view["size_px"][1])
        C_T_B = inv_T(as_T(view["B_T_C"], f"{name}.B_T_C"))
        zbuf = np.full((H, W), np.inf)
        idbuf = np.zeros((H, W), dtype=np.int32)
        for inst in instances:
            V = np.asarray(inst["vertices"], dtype=np.float64)
            F = np.asarray(inst["faces"], dtype=np.int64)
            M = C_T_B @ as_T(inst["B_T_obj"], f"instance {inst['instance_id']}.B_T_obj")
            Vc = V @ M[:3, :3].T + M[:3, 3]
            if (_native and Vc.ndim == 2 and Vc.shape[1] == 3 and F.ndim == 2
                    and F.shape[1] == 3 and F.size and F.min() >= 0 and F.max() < len(Vc)
                    and np.all(Vc[:, 2] >= near) and W * H < 2**31):
                _native(np.ascontiguousarray(Vc), np.ascontiguousarray(F), len(F),
                        np.ascontiguousarray(K, dtype=np.float64), W, H, off, zbuf, idbuf, int(inst["instance_id"]))
                continue
            tri = Vc[F]  # (M,3,3)
            zmax = tri[:, :, 2].max(axis=1)
            keep = zmax >= near  # entièrement derrière le plan proche : éliminé
            for t in tri[keep]:
                for piece in _clip_near(t, near):
                    _raster_triangle(piece, K, W, H, off, zbuf, idbuf, int(inst["instance_id"]))
        out[name] = {
            "depth_m": zbuf.astype(np.float32),
            "id_map": idbuf,
            "silhouettes": {i: idbuf == i for i in ids},
            "roles": {int(i["instance_id"]): i.get("role", "") for i in instances},
        }
    return out


def scene_instances(B_T_F1, B_T_F2, r1_deg, r2_deg, bone_meshes: Mapping[str, Tuple], 
                    occluders: Optional[Mapping[str, Tuple]] = None,
                    ids: Optional[Mapping[str, int]] = None) -> List[Dict]:
    """Construit la liste d'instances : os T01/T02 (repères F1/F2) + obstacles (mors).

    bone_meshes = {"T01": (V,F), "T02": (V,F)} dans F1/F2 ; occluders = {nom: (V,F)}, rattachés
    par OCCLUDER_FRAME à jaw_left ou P. Jamais de rotation de montage sur les pinces.
    """
    jaws = jaw_poses(B_T_F1, B_T_F2, r1_deg, r2_deg)
    ids = dict(ids or {})
    nxt = [10]

    def _id(role):
        if role in ids:
            return ids[role]
        while nxt[0] in ids.values():
            nxt[0] += 1
        ids[role] = nxt[0]
        return ids[role]

    inst = [
        {"instance_id": _id("T01"), "role": "T01", "vertices": bone_meshes["T01"][0],
         "faces": bone_meshes["T01"][1], "B_T_obj": as_T(B_T_F1, "B_T_F1")},
        {"instance_id": _id("T02"), "role": "T02", "vertices": bone_meshes["T02"][0],
         "faces": bone_meshes["T02"][1], "B_T_obj": as_T(B_T_F2, "B_T_F2")},
    ]
    for name, (V, F) in (occluders or {}).items():
        frame = OCCLUDER_FRAME.get(name)
        if frame is None:
            raise GeometryError(f"obstacle {name}: repère de rattachement inconnu (OCCLUDER_FRAME)")
        inst.append({"instance_id": _id(name), "role": name, "vertices": V, "faces": F,
                     "B_T_obj": jaws[frame]})
    return inst


def silhouette_iou(a: np.ndarray, b: np.ndarray) -> float:
    a, b = a.astype(bool), b.astype(bool)
    u = np.logical_or(a, b).sum()
    return float("nan") if u == 0 else float(np.logical_and(a, b).sum() / u)
