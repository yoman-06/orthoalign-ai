#!/usr/bin/env python3
"""tools/make_wide.py — M3 : jeux de test « grande distance » data/SYN/wide/fast/ (sans Blender).

Rend directement avec geometry.project.render_scene (M1) : masques exacts puis perturbés, mors (occulteurs) et
occultations mutuelles. Graine fixe ; rasterisation basse résolution (K adapté) pour le criblage puis pleine
résolution pour les masques publiés ; durées mesurées et consignées (aucune promesse de durée).

Sorties (racine du dépôt) :
  data/SYN/wide/fast/index.json                 liste des cas, paramètres, graine, durées
  data/SYN/wide/fast/cases/<id>/pair.json       contrat pair (source=SYN, horloge simulée)
  data/SYN/wide/fast/cases/<id>/{exact,perturbed}/observations.json + masques PNG
  data/SYN/wide/fast/cases/<id>/images/{top,side}.jpg
  data/SYN/wide/fast/gt/<id>.json               VÉRITÉ 6D ISOLÉE — jamais lue par l'inférence
  data/SYN/wide/rgb/                            réservé (≈24 paires Blender, voir make_blender_batch.py)

Définitions (distinctes, toutes enregistrées dans le GT) :
  gap_x_m        = min_X(surface F2) - max_X(surface F1) après rotation (sommets des maillages dans B)
                   [mesuré/ajusté seulement pour les cas « larges » en séparation axiale ; F1 est déplacé
                   VIRTUELLEMENT en X pour régler le gap]
  origin_gap_m   = X(origine F2) - X(origine F1)
  platform_delta = déplacement du plateau P par rapport à P_home (t en m, rpy en rad, repère B)
Optique seulement : poses jamais présentées comme exécutables (executable=false, aucune solve()).
Si les OBJ réels sont absents, les maillages sont ceux de la FIXTURE (statut consigné dans index.json).
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
import os
import sys
import time
from pathlib import Path
from typing import Dict, List, Optional

import numpy as np
import yaml
from PIL import Image
from scipy import ndimage as ndi

ROOT_DEFAULT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT_DEFAULT))
from geometry import project as gp  # noqa: E402

W_PX, H_PX = 640, 360
FOV_HV = (70.4, 43.3)                       # config/frames.yaml optics_design
SIM_PERIOD_NS = 33_333_333
SIM_T0_NS = 2_000_000_000
LOWRES = 4
ANGLES = (0.0, 18.0, -18.0, 30.0, -30.0)
GAPS_MM = (100.0, 125.0, 150.0)
MOUNTS = ((0, 0), (0, 180), (180, 0), (180, 180))   # « 00,01,10,11 » : (r1,r2) en degrés
P_TO_F2_X = 0.002                           # M2 = Tx(0.002) @ Rx(r2)

# enveloppe mécanique GROSSIÈRE (workspace.yaml firmware_single_axis_test) : ne remplace PAS solve()/IK.
def mech_flag(t_mm, rpy_deg, ws) -> str:
    plus = np.array(ws["firmware_single_axis_test"]["plus"], float)
    minus = np.array(ws["firmware_single_axis_test"]["minus_magnitudes"], float)
    v = np.r_[t_mm, rpy_deg]
    # B -> axes firmware : seuls des ordres de grandeur ; un dépassement sur UN axe suffit à signaler.
    over = np.where(v > plus, v / plus, np.where(-v > minus, -v / minus, 0.0))
    return "OUT_OF_IK_ENVELOPE" if np.any(over > 1.0) else "WITHIN_SINGLE_AXIS_ENVELOPE"


# ------------------------------------------------------------------------------------ scène
def make_views(root: Path) -> Dict[str, Dict]:
    frames = yaml.safe_load((root / "config/frames.yaml").read_text())
    fx = (W_PX / 2) / math.tan(math.radians(FOV_HV[0] / 2))
    fy = (H_PX / 2) / math.tan(math.radians(FOV_HV[1] / 2))
    K = np.array([[fx, 0, W_PX / 2], [0, fy, H_PX / 2], [0, 0, 1.0]])
    return {"Top": {"K": K, "size_px": [W_PX, H_PX], "B_T_C": gp.as_T(frames["design_B_T_Ct_cv"], "Ct")},
            "Side": {"K": K.copy(), "size_px": [W_PX, H_PX], "B_T_C": gp.as_T(frames["design_B_T_Cs_cv"], "Cs")}}


class Store:
    def __init__(self, root: Path):
        from coarse.score import MeshStore
        self.m = MeshStore(root)
        self.root = root

    def bones(self, cls):
        return self.m.bones(cls)

    def occ(self):
        return self.m.occluders()


def poses_from_spec(spec: Dict, cfg: Dict, store: Store) -> Dict:
    """Construit P, F2 (pose platéau + montage) puis place F1 pour obtenir le gap demandé (cas larges)."""
    Phome = gp.as_T(cfg["frames"]["CAD_B_T_P_home"], "P_home")
    d = spec["platform_delta"]
    D = gp.rpy_to_T(*(math.radians(a) for a in d["rpy_deg"]), t=np.array(d["t_mm"]) / 1000.0)
    P = Phome @ D
    r1, r2 = (math.radians(m) for m in spec["mount_deg"])
    F2 = P @ gp.tx(P_TO_F2_X) @ gp.rx(r2)
    bones = store.bones(spec["class_t01"]), store.bones(spec["class_t02"])
    V1, V2 = bones[0]["T01"][0], bones[1]["T02"][0]
    G1 = gp.rpy_to_T(0, 0, 0, t=(0.0, 0.0, spec.get("f1_z_m", 0.0)))
    nominal_G1x = (cfg["frames"]["B_T_W"] @ gp.as_T(cfg["mounts"]["W_T_F1_home_roll0"]))[0, 3]
    G1[0, 3] = nominal_G1x
    F1 = G1 @ gp.rx(r1)
    max_x_f1_local = (F1 @ np.c_[V1, np.ones(len(V1))].T).T[:, 0].max() - F1[0, 3]
    min_x_f2 = (F2 @ np.c_[V2, np.ones(len(V2))].T).T[:, 0].min()
    if spec["gap_mm"] is not None:
        F1[0, 3] = min_x_f2 - spec["gap_mm"] / 1000.0 - max_x_f1_local        # déplacement virtuel de F1 en X
    gap = float((F2 @ np.c_[V2, np.ones(len(V2))].T).T[:, 0].min() - (F1 @ np.c_[V1, np.ones(len(V1))].T).T[:, 0].max())
    return {"P": P, "F1": F1, "F2": F2, "gap_x_m": gap, "origin_gap_m": float(F2[0, 3] - F1[0, 3]), "D": D}


def render_case(views, F1, F2, mounts_deg, cls, store, f=1, convention="corner"):
    from coarse.score import ROLE_ID
    sc = {v: gp_scale(views[v], f) for v in views}
    inst = gp.scene_instances(F1, F2, *mounts_deg, {"T01": store.bones(cls[0])["T01"], "T02": store.bones(cls[1])["T02"]},
                              store.occ(), dict(ROLE_ID))
    return gp.render_scene(sc, inst, convention=convention)


def gp_scale(view, f):
    K = np.array(view["K"], float)
    K[:2] /= f
    return {"K": K, "size_px": [view["size_px"][0] // f, view["size_px"][1] // f], "B_T_C": view["B_T_C"]}


# ---------------------------------------------------------------------------- perturbations
def perturb_mask(m: np.ndarray, rng: np.random.Generator, level: int = 1) -> np.ndarray:
    """Perturbation déterministe (rng) d'un masque : décalage, dilatation/érosion, bruit de bord, trou local."""
    out = m.copy()
    dy, dx = rng.integers(-level, level + 1, 2)
    out = np.roll(np.roll(out, int(dy), 0), int(dx), 1)
    k = int(rng.integers(-level, level + 1))
    if k > 0:
        out = ndi.binary_dilation(out, iterations=k)
    elif k < 0:
        out = ndi.binary_erosion(out, iterations=-k)
    band = out ^ ndi.binary_erosion(out)
    flip = band & (rng.random(out.shape) < 0.25)
    out = out ^ flip
    if level >= 2 and out.sum() > 400:                      # trou local de masque
        ys, xs = np.nonzero(out)
        i = int(rng.integers(len(xs)))
        r = 4 * level
        yy, xx = np.ogrid[:out.shape[0], :out.shape[1]]
        out = out & ~((yy - ys[i]) ** 2 + (xx - xs[i]) ** 2 <= r * r)
    return out


# ------------------------------------------------------------------------------- cas
def build_case_specs(seed: int = 20260, include_invalid: bool = True) -> List[Dict]:
    rng = np.random.default_rng(seed)
    specs: List[Dict] = []

    def add(kind, cls, mount, gap, rpy=(0, 0, 0), t=(0, 0, 0), **kw):
        specs.append({"kind": kind, "class_t01": cls, "class_t02": kw.pop("class_t02", cls), "mount_deg": list(mount),
                      "gap_mm": gap, "platform_delta": {"t_mm": list(t), "rpy_deg": list(rpy)}, **kw})

    for c in (0, 1, 2):                                          # A : séparation axiale pure
        for m in MOUNTS:
            for g in GAPS_MM:
                add("axial", c, m, g)
    for c in (0, 1, 2):                                          # B : rotations séparées (roll,pitch,yaw)
        for ax in range(3):
            for a in ANGLES[1:]:
                rpy = [0.0, 0.0, 0.0]
                rpy[ax] = a
                add("rot_single", c, MOUNTS[int(rng.integers(4))], GAPS_MM[int(rng.integers(3))], rpy=rpy)
    for c in (0, 1, 2):                                          # C : rotations combinées
        for _ in range(4):
            rpy = [float(rng.choice(ANGLES)) for _ in range(3)]
            if not any(rpy):
                rpy[0] = 18.0
            add("rot_combined", c, MOUNTS[int(rng.integers(4))], GAPS_MM[int(rng.integers(3))], rpy=rpy)
    for c in (0, 1, 2):                                          # D : translations Y/Z
        for _ in range(4):
            t = [0.0, float(rng.choice((-40, -20, 20, 40))), float(rng.choice((-30, -15, 15, 30)))]
            add("translation_yz", c, MOUNTS[int(rng.integers(4))], GAPS_MM[int(rng.integers(3))], t=t)
    for c in (0, 1, 2):                                          # E : cas proches (non « larges »)
        for g in (0.0, 10.0, 30.0):
            add("close", c, MOUNTS[int(rng.integers(4))], g)
    if include_invalid:                                          # F : cas invalides
        for c in (0, 1, 2):
            add("invalid_class_disparity", c, (0, 0), 125.0, class_t02=(c + 1) % 3, invalid="CLASS_DISPARITY")
            add("invalid_missing_mask", c, (180, 0), 125.0, invalid="MASK_MISSING")
            add("invalid_out_of_field", c, (0, 0), 125.0, t=(250.0, 0, 0), invalid="OUT_OF_FIELD")
    for i, s in enumerate(specs):
        s["id"] = f"w{i:04d}"
    return specs


def write_masks_and_obs(root: Path, prefix: str, case_rel: str, variant: str, views, masks_by_view, classes, rng_perm,
                        model_id: str, pair_id: str, calib_id: str, status: str, drop_mask: Optional[str] = None):
    """masks_by_view[v] = {"F1": bool, "F2": bool}. instance_id = permutation déterministe indépendante du rôle."""
    obs = {"schema_version": "1.0", "pair_id": pair_id, "calibration_id": calib_id, "status": status,
           "source": "GT", "model_id": model_id, "views": {}}
    roles_by_view = {}
    for v in ("Top", "Side"):
        order = list(rng_perm[v])                         # ex. [1, 0] : F2 reçoit l'id 1
        insts = []
        roles_by_view[v] = {}
        for k, role in enumerate(("F1", "F2")):
            iid = order[k] + 1
            roles_by_view[v][role] = iid
            m = masks_by_view[v][role]
            rel = f"{prefix}/{case_rel}/{variant}/masques/{v.lower()}_inst{iid}.png"   # relatif à la racine du dépôt
            if drop_mask == f"{v}/{role}":
                continue                                    # masque absent : instance omise (échec imposé)
            p = root / rel
            p.parent.mkdir(parents=True, exist_ok=True)
            Image.fromarray(m.astype(np.uint8) * 255, "L").save(p)
            ys, xs = np.nonzero(m)
            bb = [float(xs.min()), float(ys.min()), float(xs.max() + 1), float(ys.max() + 1)] if len(xs) else [0, 0, 0, 0]
            insts.append({"class_id": int(classes[k]), "score": 1.0, "bbox_xyxy_px": bb, "mask_png": rel,
                          "instance_id": iid})
        insts.sort(key=lambda d: d["instance_id"])
        obs["views"][v] = {"instances": insts}
    return obs, roles_by_view


def main_generate(root: Path, level: str = "fast", out_rel: str = "data/SYN/wide", seed: int = 20260,
                  max_cases: Optional[int] = None, log=print) -> Dict:
    if level != "fast":
        raise SystemExit("seul le niveau fast est généré ici ; rgb/ passe par tools/make_blender_batch.py (Blender)")
    root = Path(root).resolve()
    out = root / out_rel / "fast"
    cfg = {k: yaml.safe_load((root / f"config/{k}.yaml").read_text()) for k in ("frames", "mounts", "workspace", "classes")}
    cfg["frames"]["B_T_W"] = gp.as_T(cfg["frames"]["B_T_W"], "B_T_W")
    store = Store(root)
    views = make_views(root)
    specs = build_case_specs(seed)
    if max_cases:
        specs = specs[:max_cases]
    rng = np.random.default_rng(seed + 1)
    timings: Dict[str, float] = {"lowres_s": 0.0, "fullres_s": 0.0, "perturb_s": 0.0, "n_cases": 0}
    index = {"level": "fast", "seed": seed, "tool": "make_wide-1.0", "pixel_convention": "corner",
             "image_size_px": [W_PX, H_PX], "lowres_factor": LOWRES, "cases": [],
             "mesh_source": "FIXTURE_OR_REAL (voir mesh_missing)", "mesh_missing": store.m.missing,
             "note": "Scènes optiques uniquement : executable=false pour toutes ; GT isolé dans gt/."}
    mf = store.m.cfg
    first_bones = store.bones(0)
    if first_bones is None:
        print(f"[make_wide] OBJ absents : {store.m.missing} — rien n'est fabriqué (essai en attente)", file=sys.stderr)
        raise SystemExit(3)
    calib = "SYN-DESIGN-CAMERAS"
    for k, s in enumerate(specs):
        cid = s["id"]
        cls = (s["class_t01"], s["class_t02"])
        # Les scènes invalides de disparité de classes utilisent chaque maillage de sa classe
        P = poses_from_spec({**s, "class_t01": cls[0], "class_t02": cls[1]}, cfg, store)
        F1, F2 = P["F1"], P["F2"]
        if s.get("invalid") == "OUT_OF_FIELD":
            pass                                       # translation X du plateau fournie dans platform_delta
        t0 = time.perf_counter()
        lo = render_case(views, F1, F2, s["mount_deg"], cls, store, f=LOWRES)
        timings["lowres_s"] += time.perf_counter() - t0
        t0 = time.perf_counter()
        full = render_case(views, F1, F2, s["mount_deg"], cls, store, f=1)
        timings["fullres_s"] += time.perf_counter() - t0
        flags = []
        vis = {}
        for v in ("Top", "Side"):
            for role, rid in (("F1", 1), ("F2", 2)):
                n_lo = int((lo[v]["id_map"] == rid).sum())
                n_full = int((full[v]["id_map"] == rid).sum())
                vis[f"{v}/{role}"] = {"px_lowres": n_lo, "px_full": n_full}
                m = full[v]["id_map"] == rid
                touches = bool(m[0, :].any() or m[-1, :].any() or m[:, 0].any() or m[:, -1].any())
                if n_full == 0:
                    flags.append(f"OUT_OF_FIELD:{v}/{role}")
                elif touches:
                    flags.append(f"TOUCHES_IMAGE_BORDER:{v}/{role}")
        t_mm = (np.array(s["platform_delta"]["t_mm"]))
        rpy = np.array(s["platform_delta"]["rpy_deg"])
        mech = mech_flag(t_mm, rpy, cfg["workspace"])
        pair_id = cid
        # images factices (niveaux de gris : id-map) — pour le contrat pair (aucune photométrie réaliste)
        case_rel = f"cases/{cid}"
        pair = {"schema_version": "1.0", "pair_id": pair_id, "calibration_id": calib, "status": "SYN_FAST_GT",
                "source": "SYN", "stable": True, "pixel_domain": "undistorted",
                "clock": {"type": "SIMULATED", "period_ns": SIM_PERIOD_NS},
                "provenance": {"level": "fast", "pixel_convention": "corner", "executable": False}, "views": {}}
        for v in ("Top", "Side"):
            img = np.full((H_PX, W_PX), 25, np.uint8)
            img[full[v]["id_map"] == 1] = 190
            img[full[v]["id_map"] == 2] = 140
            img[(full[v]["id_map"] >= 10)] = 90
            rel_img = f"{out_rel}/fast/{case_rel}/images/{v.lower()}.jpg"
            (root / rel_img).parent.mkdir(parents=True, exist_ok=True)
            Image.fromarray(img).convert("RGB").save(root / rel_img, quality=95)
            pair["views"][v] = {"image": rel_img, "size_px": [W_PX, H_PX], "timestamp_ns": SIM_T0_NS + k * SIM_PERIOD_NS,
                                "K": views[v]["K"].tolist(), "D": [0.0] * 5, "B_T_C": views[v]["B_T_C"].tolist(),
                                "camera_id": f"SYN_{v.upper()}"}
        exact = {v: {r: full[v]["id_map"] == rid for r, rid in (("F1", 1), ("F2", 2))} for v in ("Top", "Side")}
        perm = {v: [int(x) for x in rng.permutation(2)] for v in ("Top", "Side")}
        drop = None
        if s.get("invalid") == "MASK_MISSING":
            drop = "Top/F2"
        t0 = time.perf_counter()
        cdir = out / case_rel
        obs_exact, roles = write_masks_and_obs(root, f"{out_rel}/fast", case_rel, "exact", views, exact, cls, perm,
                                               "GT_FAST_EXACT", pair_id, calib, "SYN_FAST_GT", drop)
        lvl = 1 + (k % 2)
        prng = np.random.default_rng(seed * 1000 + k)
        pert = {v: {r: perturb_mask(exact[v][r], prng, lvl) for r in ("F1", "F2")} for v in exact}
        obs_pert, _ = write_masks_and_obs(root, f"{out_rel}/fast", case_rel, "perturbed", views, pert, cls, perm,
                                          f"GT_PERTURBED_L{lvl}", pair_id, calib, "SYN_FAST_GT", drop)
        timings["perturb_s"] += time.perf_counter() - t0
        for name, doc in (("pair.json", pair), ("exact/observations.json", obs_exact),
                          ("perturbed/observations.json", obs_pert)):
            p = cdir / name
            p.parent.mkdir(parents=True, exist_ok=True)
            p.write_text(json.dumps(doc, indent=2, sort_keys=True, allow_nan=False) + "\n")
        wide = s["kind"] in ("axial", "rot_single", "rot_combined", "translation_yz") and s["gap_mm"] is not None \
            and s["gap_mm"] >= 100.0 and not s.get("invalid")
        gt = {"id": cid, "level": "fast", "kind": s["kind"], "invalid": s.get("invalid"),
              "classes": {"T01": cls[0], "T02": cls[1]}, "mount_deg": s["mount_deg"],
              "B_T_F1": F1.tolist(), "B_T_F2": F2.tolist(), "B_T_P": P["P"].tolist(),
              "gap_x_m": P["gap_x_m"], "gap_target_mm": s["gap_mm"], "gap_is_wide_case": bool(wide),
              "origin_gap_m": P["origin_gap_m"],
              "platform_delta": {"t_m": (np.array(s["platform_delta"]["t_mm"]) / 1000).tolist(),
                                 "rpy_rad": [math.radians(a) for a in s["platform_delta"]["rpy_deg"]]},
              "mechanical_flag": mech, "flags": flags, "executable": False,
              "instance_id_by_role": roles, "visible_px": vis,
              "observable_clean": bool(not s.get("invalid") and not flags and s["kind"] != "close")}
        (out / "gt").mkdir(parents=True, exist_ok=True)
        (out / "gt" / f"{cid}.json").write_text(json.dumps(gt, indent=2, sort_keys=True, allow_nan=False) + "\n")
        index["cases"].append({"id": cid, "kind": s["kind"], "classes": list(cls), "mount_deg": s["mount_deg"],
                               "invalid": s.get("invalid"), "mechanical_flag": mech, "flags": flags,
                               "gap_x_mm": round(P["gap_x_m"] * 1000, 3), "origin_gap_mm": round(P["origin_gap_m"] * 1000, 3)})
        timings["n_cases"] += 1
    (out / "rgb").mkdir(exist_ok=True)
    # --- vérification d'une sélection par une autre projection (sommets -> enveloppe convexe)
    from coarse.score import independent_check
    sel = [c for c in index["cases"] if not c["invalid"]][::17][:6]
    checks = {}
    for c in sel:
        gt = json.loads((out / "gt" / f"{c['id']}.json").read_text())
        cls = (gt["classes"]["T01"], gt["classes"]["T02"])
        R = render_case(views, np.array(gt["B_T_F1"]), np.array(gt["B_T_F2"]), gt["mount_deg"], cls, store)
        bones = {"T01": store.bones(cls[0])["T01"], "T02": store.bones(cls[1])["T02"]}
        checks[c["id"]] = independent_check(views, bones, np.array(gt["B_T_F1"]), np.array(gt["B_T_F2"]), R)
    index["independent_projection_check"] = checks
    index["timings_s"] = {k: (round(v, 3) if isinstance(v, float) else v) for k, v in timings.items()}
    index["timings_note"] = "durées mesurées sur cette machine (1 CPU, pas de GPU) ; aucune promesse de durée"
    (out / "index.json").write_text(json.dumps(index, indent=2, sort_keys=True, allow_nan=False) + "\n")
    log(f"[make_wide] {len(index['cases'])} cas -> {out_rel}/fast ; durées {index['timings_s']}")
    return index


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--root", default=str(ROOT_DEFAULT))
    ap.add_argument("--level", default="fast", choices=["fast"])
    ap.add_argument("--out", default="data/SYN/wide")
    ap.add_argument("--seed", type=int, default=20260)
    ap.add_argument("--max-cases", type=int, default=None)
    a = ap.parse_args(argv)
    main_generate(Path(a.root), a.level, a.out, a.seed, a.max_cases)
    return 0


if __name__ == "__main__":
    sys.exit(main())
