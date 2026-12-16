#!/usr/bin/env python3
"""tests/fixture_syn.py — FIXTURE déterministe (PAS des données réelles, PAS des mesures).

Fabrique, dans une racine de dépôt de test :
  * config/ assets/mesh_frames.yaml copiés depuis le dépôt (constantes de l'annexe) ;
  * assets/{bones,occluders}/*.obj : boîtes/prismes convexes, ASYMÉTRIQUES (un montage Rx(180°) se voit) ;
  * data/<name>/source : dataset BRUT à 4 classes (dataset.yaml avec fixture: true, manifest.jsonl,
    images/, labels/, masks/) avec scénarios mixtes, ancien ID 2, et anomalies injectables.

Indépendance du rendu : les masques de la fixture NE passent PAS par geometry/project.py.
Ils sont calculés ici avec une projection pinhole réécrite, l'enveloppe convexe des sommets projetés,
un test point-dans-polygone aux centres de pixel et une occultation « algorithme du peintre » (tri par
profondeur du centroïde). L'IoU mesurée sur cette fixture valide donc la mécanique, pas des données SYN.
"""
from __future__ import annotations

import argparse
import json
import math
import random
import shutil
import sys
from pathlib import Path

import numpy as np
import yaml
from PIL import Image

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO))

W_PX, H_PX = 640, 360  # 16:9, fov HV nominal 70.4 x 43.3 deg (config/frames.yaml)
MOUNTS = (0.0, 180.0)


# ------------------------------------------------------------------------------------ maillages
def _box(x0, x1, y0, y1, z0, z1):
    V = np.array([[x, y, z] for x in (x0, x1) for y in (y0, y1) for z in (z0, z1)], float)
    F = []
    quad = [(0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3)]
    for a, b, c, d in quad:
        F += [(a, b, c), (a, c, d)]
    return V, np.array(F)


def _wedge(x0, x1, y0, y1, z0, z1, cut):
    """Prisme convexe : boîte dont un coin (x1, y1) est coupé -> 'oblique'."""
    V, F = _box(x0, x1, y0, y1, z0, z1)
    V = V.copy()
    for i, (x, y, z) in enumerate(V):
        if x == x1 and y == y1:
            V[i, 0] = x1 - cut
    return V, F


FAR = {"T01": -0.09, "T02": 0.09}      # extrémité éloignée de la coupe ; raccourcie par use_short_bones() (M3)


def use_short_bones(on: bool = True):
    """Fragments FIXTURE plus courts (0.122 m au lieu de 0.172 m) pour que les scènes à 100-150 mm tiennent dans le champ."""
    FAR["T01"], FAR["T02"] = (-0.04, 0.04) if on else (-0.09, 0.09)


BONES = {  # classe courante -> (T01, T02) : formes asymétriques en y/z ; pointes de la golden transversale
    0: {"T01": lambda: _box(FAR["T01"], 0.08235, -0.012, 0.018, -0.008, 0.014),
        "T02": lambda: _box(-0.08185, FAR["T02"], -0.018, 0.012, -0.014, 0.008)},
    1: {"T01": lambda: _wedge(FAR["T01"], 0.08235, -0.012, 0.018, -0.008, 0.014, 0.012),
        "T02": lambda: _wedge(-0.08185, FAR["T02"], -0.018, 0.012, -0.014, 0.008, 0.012)},
    2: {"T01": lambda: _box(FAR["T01"], 0.08235, -0.016, 0.020, -0.010, 0.016),
        "T02": lambda: _box(-0.08185, FAR["T02"], -0.020, 0.016, -0.016, 0.010)},
}
OCC = {  # mors : repère de pince (jaw_left pour Banc.*, P pour Pince_mobile_*) ; au-dessus (z>0) des os
    "Banc.040": lambda: _box(-0.012, 0.012, 0.022, 0.050, 0.012, 0.030),
    "Banc.041": lambda: _box(-0.012, 0.012, -0.050, -0.022, 0.012, 0.030),
    "Pince_mobile_A": lambda: _box(-0.010, 0.010, 0.022, 0.050, 0.012, 0.030),
    "Pince_mobile_B": lambda: _box(-0.010, 0.010, -0.050, -0.022, 0.012, 0.030),
}


def write_obj(path: Path, V, F):
    path.parent.mkdir(parents=True, exist_ok=True)
    lines = [f"v {x:.9f} {y:.9f} {z:.9f}" for x, y, z in V] + [f"f {a+1} {b+1} {c+1}" for a, b, c in F]
    path.write_text("# FIXTURE — maillage factice, non issu du kit\n" + "\n".join(lines) + "\n")


def write_assets(root: Path):
    mf = yaml.safe_load((root / "assets/mesh_frames.yaml").read_text())
    for cls, d in mf["bone_meshes"].items():
        for frag, rel in d.items():
            write_obj(root / rel, *BONES[int(cls)][frag]())
    for name, rel in mf["occluder_meshes"].items():
        write_obj(root / rel, *OCC[name]())


# ---------------------------------------------------------------------- géométrie indépendante
def _rx(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[1, 0, 0, 0], [0, c, -s, 0], [0, s, c, 0], [0, 0, 0, 1.0]])


def _tx(x):
    T = np.eye(4)
    T[0, 3] = x
    return T


def _hull(pts):
    pts = sorted(set(map(tuple, np.round(pts, 9))))
    if len(pts) <= 2:
        return np.array(pts)
    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    lo, up = [], []
    for p in pts:
        while len(lo) >= 2 and cross(lo[-2], lo[-1], p) <= 0:
            lo.pop()
        lo.append(p)
    for p in reversed(pts):
        while len(up) >= 2 and cross(up[-2], up[-1], p) <= 0:
            up.pop()
        up.append(p)
    return np.array(lo[:-1] + up[:-1])


def _poly_mask(poly, offset_px=0.5):
    """Point-dans-polygone convexe (ccw) aux centres de pixel (i+offset, j+offset)."""
    xs = np.arange(W_PX)[None, :] + offset_px
    ys = np.arange(H_PX)[:, None] + offset_px
    m = np.ones((H_PX, W_PX), bool)
    n = len(poly)
    for i in range(n):
        a, b = poly[i], poly[(i + 1) % n]
        m &= ((b[0] - a[0]) * (ys - a[1]) - (b[1] - a[1]) * (xs - a[0])) >= -1e-9
    return m


def _project(K, cam_T_world, V_world):
    P = (cam_T_world @ np.c_[V_world, np.ones(len(V_world))].T).T[:, :3]
    return np.c_[K[0, 0] * P[:, 0] / P[:, 2] + K[0, 2], K[1, 1] * P[:, 1] / P[:, 2] + K[1, 2]], P[:, 2]


def visible_masks(K, cam_T_world, objs, offset_px=0.5):
    """objs = [(name, V_world)] -> masques visibles par peintre (tri par profondeur du centroïde)."""
    shapes = []
    for name, V in objs:
        uv, z = _project(K, cam_T_world, V)
        shapes.append((name, _poly_mask(_hull(uv), offset_px), float(np.mean(z))))
    shapes.sort(key=lambda s: -s[2])  # loin -> proche
    owner = np.full((H_PX, W_PX), -1, int)
    for i, (_, m, _) in enumerate(shapes):
        owner[m] = i
    return {name: owner == i for i, (name, _, _) in enumerate(shapes)}


# ------------------------------------------------------------------------------- dataset brut
def make_raw_dataset(root: Path, name="SYN_FIXTURE", n_train=4, n_val=1, n_test=4, seed=7, seg_labels=False,
                     include_old_id2=True, inject=(), half_pixel_masks=False):
    """Écrit data/<name>/source/. `inject` : anomalies parmi
    duplicate, leak, conflict, missing_mask, swap_order, bad_matrix, bad_mount, unresolved."""
    rnd = random.Random(seed)
    cfgd = root / "config"
    frames = yaml.safe_load((cfgd / "frames.yaml").read_text())
    mounts = yaml.safe_load((cfgd / "mounts.yaml").read_text())
    mf = yaml.safe_load((root / "assets/mesh_frames.yaml").read_text())
    B_T_W = np.array(frames["B_T_W"], float)
    fx = (W_PX / 2) / math.tan(math.radians(70.4 / 2))
    fy = (H_PX / 2) / math.tan(math.radians(43.3 / 2))
    K = [[fx, 0, W_PX / 2], [0, fy, H_PX / 2], [0, 0, 1]]
    flip = np.diag([1.0, -1.0, -1.0, 1.0])
    cams = {}
    for v, key in (("top", "design_B_T_Ct_cv"), ("side", "design_B_T_Cs_cv")):
        B_T_Ccv = np.array(frames[key], float)
        c2w = np.linalg.inv(B_T_W) @ B_T_Ccv @ flip  # inverse de la règle du générateur
        c2w[:3, 3] *= 1000.0  # translation source en mm
        cams[v] = (c2w.tolist(), np.linalg.inv(B_T_Ccv))
    src = root / "data" / name / "source"
    if src.exists():
        shutil.rmtree(src)
    for sub in ("images", "labels", "masks"):
        for s in ("train", "val", "test"):
            (src / sub / s).mkdir(parents=True, exist_ok=True)
    W1 = np.array(mounts["W_T_F1_home_roll0"], float)
    W2 = np.array(mounts["W_T_F2_home_roll0"], float)
    Wp = np.array(mounts["W_T_P_home_generator"], float)
    def mm(T):  # translation m -> mm (format brut du générateur)
        M = np.array(T, float)
        M[:3, 3] *= 1000.0
        return M
    plan = []
    for split, n in (("train", n_train), ("val", n_val), ("test", n_test)):
        for k in range(n):
            plan.append((split, k))
    raw_pairs = [(0, 0), (1, 1), (3, 3), (0, 1), (3, 0), (1, 3)]  # mixtes inclus ; 3 = ancien chevron renuméroté
    rows = []
    imgs_by_id = {}
    n_id = 0

    def mesh_world(cls_name, frag, cur_cls, W_T_obj):
        V, _ = (BONES[cur_cls][frag]() if cls_name == "bone" else OCC[frag]())
        return (W_T_obj @ np.c_[V, np.ones(len(V))].T).T[:, :3]

    def make_scn(sid, split, raw_pair, mnt):
        cur = [{0: 0, 1: 1, 3: 2}.get(c, None) for c in raw_pair]
        dpos = np.array([rnd.uniform(-0.008, 0.008), rnd.uniform(-0.010, 0.010), rnd.uniform(-0.010, 0.010)])
        droll, dpitch, dyaw = (math.radians(rnd.uniform(-6, 6)) for _ in range(3))
        D = np.eye(4)
        D[:3, :3] = (np.array([[math.cos(dyaw), -math.sin(dyaw), 0], [math.sin(dyaw), math.cos(dyaw), 0], [0, 0, 1]])
                     @ np.array([[math.cos(dpitch), 0, math.sin(dpitch)], [0, 1, 0], [-math.sin(dpitch), 0, math.cos(dpitch)]])
                     @ _rx(droll)[:3, :3])
        D[:3, 3] = dpos
        # P se déplace autour de sa position home ; F1 fixe (pince gauche), F2 suit P
        W_T_P = Wp @ D
        W_T_F1 = W1 @ _rx(math.radians(mnt[0]))
        W_T_F2 = W_T_P @ np.linalg.inv(Wp) @ W2 @ _rx(math.radians(mnt[1]))  # = W_T_P @ Tx(0.002) @ Rx(r2)
        # jaw frames (jamais de rotation de montage sur les pinces)
        W_T_jawL = W_T_F1 @ _rx(-math.radians(mnt[0]))
        W_T_jawP = W_T_F2 @ np.linalg.inv(_tx(0.002) @ _rx(math.radians(mnt[1])))
        out = {"angles": [round(rnd.uniform(-10, 10), 4) for _ in range(6)],  # FIXTURE : valeurs factices, pas d'IK
               "cls": cur, "W_T_F1": W_T_F1, "W_T_F2": W_T_F2, "W_T_jawL": W_T_jawL, "W_T_jawP": W_T_jawP,
               "pose": {"X_mm": dpos[0] * 1000, "Y_mm": dpos[1] * 1000, "Z_mm": dpos[2] * 1000,
                        "roll_deg": math.degrees(droll), "pitch_deg": math.degrees(dpitch), "yaw_deg": math.degrees(dyaw)}}
        return out

    def render_write(sid, split, raw_pair, mnt, scn, tag, inject_here=()):
        for v in ("top", "side"):
            c2w, cam_T_B = cams[v]
            cam_T_world = cam_T_B @ B_T_W
            objs = []
            if scn["cls"][0] is not None:
                objs.append(("T01", mesh_world("bone", "T01", scn["cls"][0], scn["W_T_F1"])))
            else:  # ancien ID 2 : géométrie quelconque (classe 1 par défaut) — le scénario sera exclu
                objs.append(("T01", mesh_world("bone", "T01", 0, scn["W_T_F1"])))
            c2 = scn["cls"][1] if scn["cls"][1] is not None else 0
            objs.append(("T02", mesh_world("bone", "T02", c2, scn["W_T_F2"])))
            for nm in OCC:
                Wj = scn["W_T_jawL"] if nm.startswith("Banc") else scn["W_T_jawP"]
                objs.append((nm, mesh_world("occ", nm, 0, Wj)))
            masks = visible_masks(np.array(K), cam_T_world, objs, 0.0 if half_pixel_masks else 0.5)
            stem = f"{tag}_{v}"
            img = np.zeros((H_PX, W_PX, 3), np.uint8)
            img[:] = (20, 25 + 30 * (v == "side"), 40)
            col = {"T01": (200, 180, 120), "T02": (120, 180, 200)}
            for nm, m in masks.items():
                img[m] = col.get(nm, (90, 90, 90))
            Image.fromarray(img).save(src / "images" / split / f"{stem}.jpg", quality=95)
            m1, m2 = masks["T01"].copy(), masks["T02"].copy()
            if "conflict" in inject_here:
                m2[np.nonzero(m1)[0][0:50], np.nonzero(m1)[1][0:50]] = True  # recouvrement T01/T02
            for frag, m in (("T01", m1), ("T02", m2)):
                if "missing_mask" in inject_here and frag == "T02" and v == "top":
                    continue
                Image.fromarray(m.astype(np.uint8) * 255, "L").save(src / "masks" / split / f"{stem}_{frag}.png")
            lines = []
            for frag, m, rc in (("T01", m1, raw_pair[0]), ("T02", m2, raw_pair[1])):
                ys, xs = np.nonzero(m)
                x0, x1, y0, y1 = xs.min(), xs.max() + 1, ys.min(), ys.max() + 1
                if seg_labels:
                    p = _hull(np.c_[xs + 0.5, ys + 0.5])
                    lines.append(f"{rc} " + " ".join(f"{x / W_PX:.6f} {y / H_PX:.6f}" for x, y in p))
                else:
                    lines.append(f"{rc} {(x0 + x1) / 2 / W_PX:.6f} {(y0 + y1) / 2 / H_PX:.6f} "
                                 f"{(x1 - x0) / W_PX:.6f} {(y1 - y0) / H_PX:.6f}")
            if "swap_order" in inject_here:
                lines = lines[::-1]
            if "unresolved" in inject_here:  # étiquettes décalées : ne recouvrent aucun masque
                lines = [f"{rc} 0.02 0.02 0.01 0.01" for rc in raw_pair]
            (src / "labels" / split / f"{stem}.txt").write_text("\n".join(lines) + "\n")
            T01m, T02m = mm(scn["W_T_F1"]), mm(scn["W_T_F2"])
            row = {"id": sid, "split": split, "vue": v, "classes": list(raw_pair), "montages": list(mnt),
                   "pose": scn["pose"], "image": f"images/{split}/{stem}.jpg", "taille_px": [W_PX, H_PX], "K": K,
                   "camera_vers_monde": c2w,
                   "objets_vers_monde": {"T01": T01m.tolist(), "T02": T02m.tolist()},
                   "angles_palonnier_depuis_home_deg": scn["angles"]}
            if "bad_matrix" in inject_here:
                row["objets_vers_monde"]["T01"][0][0] = 2.0
            if "bad_mount" in inject_here:
                row["montages"] = [90.0, 0.0]
            rows.append(row)
            imgs_by_id.setdefault(sid, []).append((split, stem))

    for i, (split, k) in enumerate(plan):
        n_id += 1
        sid = f"{n_id:05d}"
        raw_pair = raw_pairs[i % len(raw_pairs)]
        mnt = (MOUNTS[(i >> 0) & 1], MOUNTS[(i >> 1) & 1])
        scn = make_scn(sid, split, raw_pair, mnt)
        render_write(sid, split, raw_pair, mnt, scn, f"raw{sid}")
    if include_old_id2:
        n_id += 1
        sid = f"{n_id:05d}"
        scn = make_scn(sid, "test", (2, 0), (0.0, 0.0))
        render_write(sid, "test", (2, 0), (0.0, 0.0), scn, f"raw{sid}")
    # anomalies injectées sur des scénarios dédiés (split test)
    for name in inject:
        n_id += 1
        sid = f"{n_id:05d}"
        raw_pair = (0, 1)
        mnt = (0.0, 180.0)
        scn = make_scn(sid, "test", raw_pair, mnt)
        render_write(sid, "test", raw_pair, mnt, scn, f"raw{sid}", inject_here=(name,))
        if name == "duplicate":  # deuxième exemplaire strictement identique (autre id, même split)
            n_id += 1
            sid2 = f"{n_id:05d}"
            render_write(sid2, "test", raw_pair, mnt, scn, f"raw{sid2}")
            _clone(src, "test", f"raw{sid}", f"raw{sid2}")
        if name == "leak":  # mêmes images dans un autre split (train)
            n_id += 1
            sid2 = f"{n_id:05d}"
            render_write(sid2, "train", raw_pair, mnt, scn, f"raw{sid2}")
            _clone(src, "train", f"raw{sid}", f"raw{sid2}", src_split="test")
    with open(src / "manifest.jsonl", "w") as f:
        for r in rows:
            f.write(json.dumps(r, sort_keys=True, allow_nan=False) + "\n")
    ds = {"fixture": True, "fixture_notes": "FIXTURE déterministe tests/fixture_syn.py — aucune donnée réelle ; "
          "angles_palonnier_depuis_home_deg = valeurs factices (pas d'IK)", "path": ".",
          "names": {0: "transversale", 1: "oblique_30", 2: "ancien_id2_retire", 3: "chevron"},
          "train": "images/train", "val": "images/val", "test": "images/test"}
    (src / "dataset.yaml").write_text(yaml.safe_dump(ds, sort_keys=True, allow_unicode=True))
    return src


def _clone(src: Path, split: str, a: str, b: str, src_split=None):
    """Force l'image de b à être octet-identique à celle de a (doublon / fuite)."""
    for v in ("top", "side"):
        sa = src / "images" / (src_split or split) / f"{a}_{v}.jpg"
        sb = src / "images" / split / f"{b}_{v}.jpg"
        shutil.copyfile(sa, sb)


def make_repo_root(dst: Path) -> Path:
    """Racine de test : copie config/, calibration/, assets/mesh_frames.yaml, schemas/ + OBJ fixture."""
    for d in ("config", "calibration", "schemas"):
        shutil.copytree(REPO / d, dst / d, dirs_exist_ok=True)
    (dst / "assets").mkdir(parents=True, exist_ok=True)
    shutil.copyfile(REPO / "assets/mesh_frames.yaml", dst / "assets/mesh_frames.yaml")
    write_assets(dst)
    return dst


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description="Génère une racine de dépôt FIXTURE (jamais SYN réel)")
    ap.add_argument("--root", required=True)
    ap.add_argument("--name", default="SYN", help="dossier data/<name>/source (SYN pour tester les chemins par défaut)")
    ap.add_argument("--seg", action="store_true", help="étiquettes polygonales YOLO-seg")
    ap.add_argument("--n-train", type=int, default=4)
    ap.add_argument("--n-val", type=int, default=1)
    ap.add_argument("--n-test", type=int, default=4)
    ap.add_argument("--inject", default="", help="anomalies séparées par des virgules : duplicate,leak,conflict,"
                    "missing_mask,swap_order,bad_matrix,bad_mount,unresolved")
    a = ap.parse_args()
    r = make_repo_root(Path(a.root))
    print(make_raw_dataset(r, a.name, n_train=a.n_train, n_val=a.n_val, n_test=a.n_test, seg_labels=a.seg,
                           inject=tuple(x for x in a.inject.split(",") if x)))
