#!/usr/bin/env python3
"""tools/verify_syn.py — M1 : vérification géométrique du split test de data/SYN/clean.

Pour chaque scénario test : rend les silhouettes visibles (geometry/project.py) avec K/taille_px du
manifeste, les compare aux PNG de masques (IoU par vue/rôle), publie
  runs/<id>/pair.json et runs/<id>/observations.json (GT, source="GT")
  reports/M1/overlays/*.png, reports/M1/iou_cases.csv, iou_by_role_view.csv, by_class.csv, summary.json
  reports/M1/gt/<id>.json    (vérités 6D, séparées des observations)
Cibles d'audit (objectifs testés, pas des garanties) : IoU médiane >= 0.98 par vue/rôle ; tout cas < 0.95 examiné.
Jamais d'étiquette vraie utilisée « pour estimer » : ici le GT sert uniquement à contrôler la géométrie.

Codes de sortie : 0 ok, 3 clean absent (essai réel en attente), 5 cible non atteinte, 6 erreur de contrat.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import os
import sys
from collections import Counter, defaultdict
from pathlib import Path
from typing import Dict, List, Optional

import numpy as np
import yaml
from PIL import Image

ROOT_DEFAULT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT_DEFAULT))
from geometry import project as gp  # noqa: E402

VIEW_NAMES = {"top": "Top", "side": "Side"}
IOU_TARGET_MEDIAN = 0.98
IOU_REVIEW = 0.95
SIM_PERIOD_NS = 33_333_333
SIM_T0_NS = 1_000_000_000
EXIT_OK, EXIT_ABSENT, EXIT_TARGET, EXIT_CONTRACT = 0, 3, 5, 6


# --------------------------------------------------------------------------------- E/S atomiques
def canon_json(obj) -> str:
    return json.dumps(obj, indent=2, sort_keys=True, ensure_ascii=False, allow_nan=False) + "\n"


def write_atomic(path: Path, text: str, overwrite: bool = False) -> str:
    """Écrit via fichier temporaire + os.replace. Refuse d'écraser un contenu différent (pas de
    réutilisation silencieuse d'un résultat précédent) sauf overwrite=True. Retourne 'written'/'unchanged'."""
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


def load_yaml(p: Path):
    with open(p, "r", encoding="utf-8") as f:
        return yaml.safe_load(f)


# ------------------------------------------------------------------------------------ configuration
class Cfg:
    def __init__(self, root: Path):
        self.root = Path(root)
        self.frames = load_yaml(self.root / "config/frames.yaml")
        self.mounts = load_yaml(self.root / "config/mounts.yaml")
        self.classes = load_yaml(self.root / "config/classes.yaml")
        self.mesh_frames = load_yaml(self.root / "assets/mesh_frames.yaml")
        self.B_T_W = gp.as_T(self.frames["B_T_W"], "B_T_W")
        self._mesh_cache: Dict[str, tuple] = {}
        self.missing_meshes: List[str] = []

    def mesh(self, rel: str):
        if rel in self._mesh_cache:
            return self._mesh_cache[rel]
        p = self.root / rel
        if not p.is_file():
            if rel not in self.missing_meshes:
                self.missing_meshes.append(rel)
            self._mesh_cache[rel] = None
            return None
        m = gp.load_obj(p, self.mesh_frames.get("obj_scale_to_m", 1))
        self._mesh_cache[rel] = m
        return m

    def bones(self, cls_T01: int, cls_T02: int):
        bm = self.mesh_frames["bone_meshes"]
        a = self.mesh(bm[str(cls_T01)]["T01"])
        b = self.mesh(bm[str(cls_T02)]["T02"])
        return None if (a is None or b is None) else {"T01": a, "T02": b}

    def occluders(self) -> Dict[str, tuple]:
        out = {}
        for name, rel in self.mesh_frames.get("occluder_meshes", {}).items():
            m = self.mesh(rel)
            if m is not None:
                out[name] = m
        return out


def consistency_checks(cfg: Cfg) -> List[str]:
    """Contrôles de cohérence des constantes nominales (simulation uniquement). Retourne les écarts."""
    issues = []
    BW = cfg.B_T_W
    P = BW @ gp.as_T(cfg.mounts["W_T_P_home_generator"], "W_T_P_home")
    if not np.allclose(P, gp.as_T(cfg.frames["CAD_B_T_P_home"], "CAD_B_T_P_home"), atol=1e-8):
        issues.append("B_T_W @ W_T_P_home_generator != CAD_B_T_P_home")
    F1, F2 = (gp.as_T(cfg.mounts[k]) for k in ("W_T_F1_home_roll0", "W_T_F2_home_roll0"))
    legacy = gp.as_T(load_yaml(cfg.root / "config/golden.yaml")["legacy_reference_F1_T_F2"])
    if not np.allclose(gp.inv_T(F1) @ F2, legacy, atol=1e-8):
        issues.append("inv(W_T_F1_home) @ W_T_F2_home != legacy_reference_F1_T_F2")
    if not np.allclose(gp.inv_T(P if False else gp.as_T(cfg.mounts["W_T_P_home_generator"])) @ F2,
                       cfg.mounts["M2_P_T_F2_roll0"], atol=1e-8):
        issues.append("inv(W_T_P_home) @ W_T_F2_home != M2_P_T_F2_roll0")
    return issues


def scale_diagnosis(named_T: Dict[str, np.ndarray]) -> List[str]:
    """Détecte erreur ×1000 (mm pris pour m) et double conversion (×0.001 en trop)."""
    out = []
    for n, T in named_T.items():
        out += gp.check_translation_scale(T, n)
    ts = [np.max(np.abs(np.asarray(T)[:3, 3])) for n, T in named_T.items() if n.startswith("B_T_F")]
    if ts and max(ts) < 1e-3:
        out.append("fragments : |t|max < 1 mm — double conversion mm->m suspectée (×0.001 en trop)")
    return out


# ------------------------------------------------------------------------------------ scénario
class Scenario:
    def __init__(self, cfg: Cfg, rows: Dict[str, dict]):
        self.cfg, self.rows = cfg, rows
        r = rows["top"]
        self.id, self.stem, self.split = r["id"], r["stem"], r["split"]
        self.classes = list(r["classes"])
        self.mount_deg = [float(m) for m in r["montages"]]
        self.objets = r["objets_vers_monde"]

    def obj(self, k):
        return self.objets[k] if isinstance(self.objets, dict) else self.objets[0 if k == "T01" else 1]

    def poses(self):
        B_T_W = self.cfg.B_T_W
        F1 = gp.frag_B_T_F(B_T_W, self.obj("T01"))
        F2 = gp.frag_B_T_F(B_T_W, self.obj("T02"))
        P = gp.jaw_poses(F1, F2, *self.mount_deg)["P"]
        return F1, F2, P

    def views_cfg(self, flip: bool = True):
        v = {}
        for k, r in self.rows.items():
            v[k] = {"K": r["K"], "size_px": r["taille_px"],
                    "B_T_C": gp.cam_B_T_Ccv(self.cfg.B_T_W, r["camera_vers_monde"], flip=flip)}
        return v

    def render(self, convention="corner", flip=True, swap=False, use_occluders=True):
        bones = self.cfg.bones(*self.classes)
        if bones is None:
            return None, None
        F1, F2, _ = self.poses()
        occ = self.cfg.occluders() if use_occluders else {}
        ids = {"T01": 1, "T02": 2}
        inst = gp.scene_instances(F1, F2, *self.mount_deg, bones, occ, ids)
        return gp.render_scene(self.views_cfg(flip), inst, convention=convention), ids


def read_mask(root: Path, rel: str) -> Optional[np.ndarray]:
    p = root / rel
    if not p.is_file():
        return None
    return np.asarray(Image.open(p).convert("L")) > 0


def audit_scenario(cfg: Cfg, scn: Scenario, diagnose: bool = True) -> List[dict]:
    """IoU par vue/rôle + diagnostics des cas < 0.95. Retourne une liste d'enregistrements (un par vue/rôle)."""
    recs: List[dict] = []
    F1, F2, P = scn.poses()
    sd = scale_diagnosis({"B_T_F1": F1, "B_T_F2": F2, **{f"B_T_C[{k}]": gp.cam_B_T_Ccv(cfg.B_T_W, r["camera_vers_monde"])
                                                           for k, r in scn.rows.items()}})
    base, ids = scn.render("corner", True)
    alt, _ = scn.render("opencv", True) if base is not None else (None, None)
    for vk, vname in VIEW_NAMES.items():
        row = scn.rows[vk]
        for role, cls in (("T01", scn.classes[0]), ("T02", scn.classes[1])):
            rec = {"id": scn.id, "stem": scn.stem, "split": scn.split, "view": vname, "role": role,
                   "class_id": cls, "iou": None, "iou_opencv": None, "status": None, "diagnosis": "",
                   "n_render_px": None, "n_mask_px": None}
            m = read_mask(cfg.root, row["masks"][role])
            if m is None:
                rec.update(status="MASK_MISSING")
                recs.append(rec)
                continue
            rec["n_mask_px"] = int(m.sum())
            if base is None:
                rec.update(status="PENDING_MESHES", diagnosis="maillages OBJ absents : " + ", ".join(cfg.missing_meshes))
                recs.append(rec)
                continue
            sil = base[vk]["silhouettes"][ids[role]]
            rec["n_render_px"] = int(sil.sum())
            rec["iou"] = gp.silhouette_iou(sil, m)
            rec["iou_opencv"] = gp.silhouette_iou(alt[vk]["silhouettes"][ids[role]], m)
            if rec["iou"] is None or not np.isfinite(rec["iou"]):
                rec["iou"] = 0.0
            if rec["iou"] >= IOU_TARGET_MEDIAN:
                rec["status"] = "PASS"
            elif rec["iou"] >= IOU_REVIEW:
                rec["status"] = "REVIEW"
            else:
                rec["status"] = "FAIL"
            if rec["status"] != "PASS" and diagnose:
                rec["diagnosis"] = "; ".join(sd + diagnose_case(scn, vk, role, ids, m, rec["iou"]))
            recs.append(rec)
    return recs


def diagnose_case(scn: Scenario, vk: str, role: str, ids, mask: np.ndarray, iou0: float) -> List[str]:
    """Teste des hypothèses de défaut ; retient celles qui ramènent l'IoU >= 0.95 (ou le gagnent de >=0.1)."""
    found = []

    def gain(r):
        s = r[vk]["silhouettes"][ids[role]]
        return gp.silhouette_iou(s, mask)

    def ok(i):
        return i is not None and np.isfinite(i) and (i >= IOU_REVIEW or i - iou0 >= 0.1)

    try:
        r, _ = scn.render("opencv", True)
        i = gain(r)
        if ok(i):
            found.append(f"HALF_PIXEL_SHIFT (convention opencv: IoU {i:.3f})")
        r, _ = scn.render("corner", False)
        i = gain(r)
        if ok(i):
            found.append(f"AXIS_INVERSION (conversion caméra Blender->CV absente/doublée: IoU {i:.3f})")
        other = "T02" if role == "T01" else "T01"
        r, _ = scn.render("corner", True)
        i = gp.silhouette_iou(r[vk]["silhouettes"][ids[other]], mask)
        if ok(i):
            found.append(f"ROLE_SWAP ({other} explique mieux le masque: IoU {i:.3f})")
    except gp.GeometryError as e:
        found.append(f"GEOMETRY_ERROR {e}")
    if not found:
        found.append("CAUSE_INCONNUE (aucune hypothèse testée n'explique l'écart)")
    return found


# ----------------------------------------------------------------------------------- publication
def mask_bbox(m: np.ndarray):
    ys, xs = np.nonzero(m)
    return [float(xs.min()), float(ys.min()), float(xs.max() + 1), float(ys.max() + 1)]  # bords de pixel (corner)


def build_pair(scn: Scenario, k_idx: int, manifest_sha: str, fixture: bool) -> dict:
    t = SIM_T0_NS + k_idx * SIM_PERIOD_NS
    views = {}
    for vk, vname in VIEW_NAMES.items():
        r = scn.rows[vk]
        Bc = gp.cam_B_T_Ccv(scn.cfg.B_T_W, r["camera_vers_monde"])
        views[vname] = {"image": r["image"], "size_px": [int(x) for x in r["taille_px"]],
                        "timestamp_ns": int(t), "K": np.asarray(r["K"], float).tolist(),
                        "D": [0.0] * 5, "B_T_C": Bc.tolist(), "camera_id": f"SYN_{vname.upper()}"}
    return {"schema_version": "1.0", "pair_id": scn.stem, "calibration_id": f"SYN-MANIFEST-{manifest_sha[:12]}",
            "status": "SYN_FIXTURE_GT" if fixture else "SYN_GT", "source": "SYN", "stable": True,
            "pixel_domain": "undistorted",
            "clock": {"type": "SIMULATED", "period_ns": SIM_PERIOD_NS},
            "provenance": {"clean_manifest_sha256": manifest_sha, "pixel_convention": "corner (centre = i+0.5)",
                           "fixture": bool(fixture)},
            "views": views}


def build_observations(scn: Scenario, pair: dict) -> dict:
    """Observations GT. instance_id = rang gauche->droite du bbox dans la vue (indépendant du rôle T01/T02).
    Le rôle mécanique n'apparaît pas ici : il est dans reports/M1/gt/."""
    out_views, roles = {}, {}
    for vk, vname in VIEW_NAMES.items():
        r = scn.rows[vk]
        dets = []
        for role, cls in (("T01", scn.classes[0]), ("T02", scn.classes[1])):
            m = read_mask(scn.cfg.root, r["masks"][role])
            if m is None or not m.any():
                raise ValueError(f"{scn.stem}/{vname}/{role}: masque absent ou vide")
            dets.append((mask_bbox(m), role, cls, r["masks"][role]))
        dets.sort(key=lambda d: (d[0][0], d[0][1]))
        inst = []
        roles[vname] = {}
        for n, (bb, role, cls, mp) in enumerate(dets, 1):
            inst.append({"class_id": int(cls), "score": 1.0, "bbox_xyxy_px": bb, "mask_png": mp, "instance_id": n})
            roles[vname][role] = n
        out_views[vname] = {"instances": inst}
    obs = {"schema_version": "1.0", "pair_id": pair["pair_id"], "calibration_id": pair["calibration_id"],
           "status": pair["status"], "source": "GT", "model_id": "GT_SYN_MASKS", "views": out_views}
    return obs, roles


def build_gt6d(scn: Scenario, roles: dict, fixture: bool) -> dict:
    F1, F2, P = scn.poses()
    Phome = gp.as_T(scn.cfg.frames["CAD_B_T_P_home"], "CAD_B_T_P_home")
    D = P @ gp.inv_T(Phome)
    rpy = gp.T_to_rpy(D)
    return {"pair_id": scn.stem, "id": scn.id, "split": scn.split, "source": "GT_SYN",
            "fixture": bool(fixture), "units": {"translation": "m", "rotation": "rad", "display": "mm/deg"},
            "classes": {"T01": scn.classes[0], "T02": scn.classes[1]}, "mount_deg": scn.mount_deg,
            "instance_id_by_role": roles, "B_T_F1": F1.tolist(), "B_T_F2": F2.tolist(), "B_T_P": P.tolist(),
            "B_T_P_home_nominal": Phome.tolist(),
            "display": {"delta_t_B_mm_vs_nominal_home": (D[:3, 3] * 1000).round(4).tolist(),
                        "delta_rpy_B_deg_vs_nominal_home": [round(math.degrees(a), 5) for a in rpy]}}


def validate_contract(root: Path, pair: dict, obs: dict) -> List[str]:
    """JSON Schema 2020-12 + contrôles que le schéma n'exprime pas (SO(3), tailles PNG, binaire, ids uniques)."""
    from jsonschema import Draft202012Validator
    errs = []
    for doc, name in ((pair, "pair"), (obs, "observations")):
        sch = json.loads((root / f"schemas/{name}.schema.json").read_text())
        errs += [f"{name}: {e.message}" for e in Draft202012Validator(sch).iter_errors(doc)]
    for vn, v in pair["views"].items():
        try:
            gp.as_T(v["B_T_C"], f"{vn}.B_T_C")
            gp.as_K(v["K"], f"{vn}.K")
        except gp.GeometryError as e:
            errs.append(str(e))
        if not (root / v["image"]).is_file():
            errs.append(f"{vn}: image introuvable {v['image']}")
        ids = [i["instance_id"] for i in obs["views"][vn]["instances"]]
        if len(set(ids)) != len(ids):
            errs.append(f"{vn}: instance_id dupliqués")
        for i in obs["views"][vn]["instances"]:
            p = root / i["mask_png"]
            if not p.is_file():
                errs.append(f"{vn}: masque introuvable {i['mask_png']}")
                continue
            a = np.asarray(Image.open(p))
            if a.shape != (v["size_px"][1], v["size_px"][0]):
                errs.append(f"{vn}: masque {i['mask_png']} taille {a.shape} != vue")
            if not set(np.unique(a)).issubset({0, 255}):
                errs.append(f"{vn}: masque non binaire {i['mask_png']}")
    return errs


# ------------------------------------------------------------------------------------ superpositions
def _edge(m: np.ndarray) -> np.ndarray:
    e = np.zeros_like(m)
    e[1:-1, 1:-1] = m[1:-1, 1:-1] & ~(m[:-2, 1:-1] & m[2:, 1:-1] & m[1:-1, :-2] & m[1:-1, 2:])
    return e


def write_overlay(path: Path, image_path: Path, rendered: Dict[str, np.ndarray], masks: Dict[str, np.ndarray]):
    """Contours : rouge = PNG de masque (GT), vert = silhouette rendue. Bleu = rendu seul quand pas de masque."""
    im = np.asarray(Image.open(image_path).convert("RGB")).copy()
    for m in masks.values():
        im[_edge(m)] = (255, 40, 40)
    for s in rendered.values():
        e = _edge(s)
        im[e] = (40, 255, 40)
    path.parent.mkdir(parents=True, exist_ok=True)
    Image.fromarray(im).save(path, format="PNG")


# ------------------------------------------------------------------------------------ rapports
def _stats(vals):
    v = np.array([x for x in vals if x is not None and np.isfinite(x)], float)
    if len(v) == 0:
        return {"n": 0, "median": None, "p05": None, "min": None}
    return {"n": int(len(v)), "median": float(np.median(v)), "p05": float(np.percentile(v, 5)), "min": float(v.min())}


def write_csv(path: Path, header: List[str], rows: List[list]):
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_name(f".{path.name}.tmp-{os.getpid()}")
    with open(tmp, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(header)
        w.writerows(rows)
    os.replace(tmp, path)


def fmt(x):
    return "" if x is None else (f"{x:.6f}" if isinstance(x, float) else x)


def run(root: Path, clean_rel="data/SYN/clean", split="test", reports_rel="reports/M1", runs_rel="runs",
        overwrite=False, log=print) -> dict:
    root = Path(root).resolve()
    clean = root / clean_rel
    if not (clean / "manifest.jsonl").is_file():
        raise FileNotFoundError(f"clean absent : {clean_rel}/manifest.jsonl")
    cfg = Cfg(root)
    issues = consistency_checks(cfg)
    mf_bytes = (clean / "manifest.jsonl").read_bytes()
    import hashlib
    manifest_sha = hashlib.sha256(mf_bytes).hexdigest()
    fixture = bool((load_yaml(clean / "dataset.yaml") or {}).get("fixture", False))
    rows = [json.loads(l) for l in mf_bytes.decode().splitlines() if l.strip()]
    by_stem: Dict[str, Dict[str, dict]] = defaultdict(dict)
    for r in rows:
        if r["split"] == split:
            by_stem[r["stem"]][r["vue"]] = r
    reports = root / reports_rel
    all_recs: List[dict] = []
    contract_errors: List[str] = []
    written = Counter()
    for k, stem in enumerate(sorted(by_stem)):
        scn = Scenario(cfg, by_stem[stem])
        pair = build_pair(scn, k, manifest_sha, fixture)
        obs, roles = build_observations(scn, pair)
        errs = validate_contract(root, pair, obs)
        contract_errors += [f"{stem}: {e}" for e in errs]
        if not errs:
            d = Path(runs_rel) / stem
            written[write_atomic(root / d / "pair.json", canon_json(pair), overwrite)] += 1
            written[write_atomic(root / d / "observations.json", canon_json(obs), overwrite)] += 1
            written[write_atomic(reports / "gt" / f"{stem}.json", canon_json(build_gt6d(scn, roles, fixture)), overwrite)] += 1
        recs = audit_scenario(cfg, scn)
        all_recs += recs
        base, ids = scn.render("corner", True)
        if base is not None:
            for vk, vname in VIEW_NAMES.items():
                write_overlay(reports / "overlays" / f"{stem}_{vk}.png", root / scn.rows[vk]["image"],
                              {r: base[vk]["silhouettes"][i] for r, i in ids.items() if r in ("T01", "T02")},
                              {r: read_mask(root, scn.rows[vk]["masks"][r]) for r in ("T01", "T02")})
    # CSV par cas
    all_recs.sort(key=lambda r: (r["stem"], r["view"], r["role"]))
    write_csv(reports / "iou_cases.csv",
              ["id", "stem", "split", "view", "role", "class_id", "iou", "iou_opencv", "n_render_px", "n_mask_px", "status", "diagnosis"],
              [[r["id"], r["stem"], r["split"], r["view"], r["role"], r["class_id"], fmt(r["iou"]), fmt(r["iou_opencv"]),
                fmt(r["n_render_px"]), fmt(r["n_mask_px"]), r["status"], r["diagnosis"]] for r in all_recs])
    # CSV par rôle et vue
    summ_rows, targets = [], {}
    for view in ("Top", "Side"):
        for role in ("T01", "T02"):
            sel = [r for r in all_recs if r["view"] == view and r["role"] == role]
            st = _stats([r["iou"] for r in sel])
            n_below = sum(1 for r in sel if r["iou"] is not None and r["iou"] < IOU_REVIEW)
            n_miss = sum(1 for r in sel if r["status"] == "MASK_MISSING")
            n_pend = sum(1 for r in sel if r["status"] == "PENDING_MESHES")
            io = _stats([r["iou_opencv"] for r in sel])
            met = (st["median"] is not None and st["median"] >= IOU_TARGET_MEDIAN)
            targets[f"{view}/{role}"] = {"median_iou": st["median"], "target_met": bool(met) if st["n"] else None,
                                         "n": len(sel), "n_below_0p95": n_below, "n_mask_missing": n_miss,
                                         "n_pending_meshes": n_pend}
            summ_rows.append([view, role, len(sel), st["n"], fmt(st["median"]), fmt(st["p05"]), fmt(st["min"]), n_below,
                              n_miss, n_pend, fmt(io["median"]),
                              "" if not st["n"] else ("opencv" if (io["median"] or 0) > (st["median"] or 0) + 0.005 else "corner"),
                              "" if not st["n"] else str(bool(met))])
    write_csv(reports / "iou_by_role_view.csv",
              ["view", "role", "n_cases", "n_scored", "iou_median", "iou_p05", "iou_min", "n_below_0.95", "n_mask_missing",
               "n_pending_meshes", "iou_median_if_opencv_center", "best_pixel_convention", "median_target_0.98_met"], summ_rows)
    # par classe, y compris rejets
    qdir = clean / "_meta"
    quarantine = [json.loads(l) for l in (qdir / "quarantine.jsonl").read_text().splitlines() if l.strip()] \
        if (qdir / "quarantine.jsonl").is_file() else []
    excluded = [json.loads(l) for l in (qdir / "excluded.jsonl").read_text().splitlines() if l.strip()] \
        if (qdir / "excluded.jsonl").is_file() else []
    names = {int(k): v for k, v in cfg.classes["classes"].items()}
    cls_rows = []
    for c in sorted(names):
        sel = [r for r in all_recs if r["class_id"] == c]
        st = _stats([r["iou"] for r in sel])
        kept_rows = {(r["stem"]) for r in rows if c in r["classes"]}
        cls_rows.append([c, names[c], len(kept_rows), len(sel), st["n"], fmt(st["median"]), fmt(st["min"]),
                         sum(1 for r in sel if r["iou"] is not None and r["iou"] < IOU_REVIEW)])
    write_csv(reports / "by_class.csv",
              ["class_id", "name", "scenarios_kept_all_splits", f"fragment_cases_{split}", "scored", "iou_median", "iou_min", "n_below_0.95"], cls_rows)
    rej_rows = []
    raw_to_cur = {int(k): v for k, v in cfg.classes["raw_to_current"].items()}
    for q in quarantine:
        rej_rows.append([q["id"], "QUARANTINE", ";".join(q["reasons"]), ";".join(map(str, q.get("raw_classes") or [])),
                         ";".join("" if raw_to_cur.get(c) is None else str(raw_to_cur[c]) for c in (q.get("raw_classes") or []))])
    for e in excluded:
        rej_rows.append([e["id"], "EXCLUDED", e["reason"], ";".join(map(str, e.get("raw_classes") or [])), ""])
    write_csv(reports / "rejections.csv", ["id", "kind", "reasons", "raw_classes", "mapped_classes"], rej_rows)

    below = [r for r in all_recs if r["iou"] is not None and r["iou"] < IOU_REVIEW]
    summary = {
        "fixture": fixture, "clean": clean_rel, "split": split, "n_scenarios": len(by_stem),
        "manifest_sha256": manifest_sha, "pixel_convention_default": "corner",
        "consistency_issues": issues, "contract_errors": contract_errors,
        "files": dict(written), "missing_meshes": cfg.missing_meshes,
        "targets_median_iou_ge_0p98": targets,
        "cases_below_0p95": [{"stem": r["stem"], "view": r["view"], "role": r["role"], "iou": r["iou"],
                              "diagnosis": r["diagnosis"]} for r in below],
        "status_counts": dict(Counter(r["status"] for r in all_recs)),
        "obstacles_not_integrated": [
            "P31/P32 carter (config/limits.yaml: test de collision commenté)", "P08 (plaque, zone jaune)",
            "supports chariot P04/P25 (config/carriage.yaml)"] ,
        "obstacles_note": "Non présents dans assets/mesh_frames.yaml ; à extraire de la scène Blender d'origine (absente) — EN ATTENTE.",
    }
    write_atomic(reports / "summary.json", canon_json(summary), overwrite=True)
    return summary


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--root", default=str(ROOT_DEFAULT))
    ap.add_argument("--clean", default="data/SYN/clean")
    ap.add_argument("--split", default="test")
    ap.add_argument("--reports", default="reports/M1")
    ap.add_argument("--runs", default="runs")
    ap.add_argument("--overwrite", action="store_true", help="remplacer des runs/<id>/*.json différents")
    a = ap.parse_args(argv)
    try:
        s = run(Path(a.root), a.clean, a.split, a.reports, a.runs, a.overwrite)
    except FileNotFoundError as e:
        print(f"[verify] CLEAN_ABSENT: {e}\n[verify] essai réel EN ATTENTE — aucune mesure fabriquée.", file=sys.stderr)
        return EXIT_ABSENT
    except FileExistsError as e:
        print(f"[verify] REFUS: {e}", file=sys.stderr)
        return EXIT_CONTRACT
    print(json.dumps({k: s[k] for k in ("fixture", "n_scenarios", "status_counts", "targets_median_iou_ge_0p98",
                                         "cases_below_0p95", "consistency_issues", "contract_errors", "missing_meshes")},
                     indent=2, ensure_ascii=False))
    if s["contract_errors"] or s["consistency_issues"]:
        return EXIT_CONTRACT
    met = [t["target_met"] for t in s["targets_median_iou_ge_0p98"].values() if t["target_met"] is not None]
    return EXIT_OK if (met and all(met)) or not met else EXIT_TARGET


if __name__ == "__main__":
    sys.exit(main())
