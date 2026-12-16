#!/usr/bin/env python3
"""tools/migrate_syn.py — M1 : migration du dataset-synthetic BRUT (4 classes) vers data/SYN/clean.

Entrée  : data/SYN/source/{dataset.yaml, manifest.jsonl, images/, labels/, masks|masques/}
Sortie  : data/SYN/clean/{manifest.jsonl, dataset.yaml, images/, labels/, masques/, _meta/}
Jamais d'écriture dans source/. Sortie construite dans un répertoire de travail puis publiée par
os.replace (atomique) ; contenu déterministe (aucun horodatage) => deux migrations identiques.

HYPOTHÈSE DE DISPOSITION BRUTE (le prompt ne la fixe pas ; à confirmer sur le vrai export) :
  manifest.image = chemin relatif à source/ (ex. images/train/xxx.jpg) ;
  label  = source/labels/<split>/<stem>.txt  (ligne = "cls cx cy w h" ou "cls x1 y1 x2 y2 ...") ;
  masque = source/masks/<split>/<stem>_T01.png et _T02.png (repli : dossier masques/).
Chaque ligne du manifeste = une vue ; champs : id, split, vue, classes=[T01,T02] (ids bruts),
montages=[r1,r2] en degrés, pose, image, taille_px, K, camera_vers_monde, objets_vers_monde
({"T01":4x4,"T02":4x4} ou liste [T01,T02], translations mm), angles_palonnier_depuis_home_deg.

Codes de sortie : 0 ok/inchangé, 2 source refusée, 3 source absente, 4 clean existant différent.
"""
from __future__ import annotations

import argparse
import hashlib
import io
import json
import math
import os
import re
import shutil
import sys
from collections import Counter, OrderedDict, defaultdict
from pathlib import Path
from typing import Dict, List, Optional, Tuple

import numpy as np
import yaml
from PIL import Image, ImageDraw

ROOT_DEFAULT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT_DEFAULT))
from geometry.project import GeometryError, as_K, as_T  # noqa: E402

TOOL_VERSION = "m1-migrate-1.0"
VIEWS = ("top", "side")
REQUIRED_FIELDS = ["id", "split", "vue", "classes", "montages", "pose", "image", "taille_px", "K",
                   "camera_vers_monde", "objets_vers_monde", "angles_palonnier_depuis_home_deg"]
EXIT_OK, EXIT_REFUSED, EXIT_ABSENT, EXIT_EXISTS = 0, 2, 3, 4


class SourceRefused(Exception):
    pass


class SourceAbsent(Exception):
    pass


# --------------------------------------------------------------------------------- utilitaires
def sha256_bytes(b: bytes) -> str:
    return hashlib.sha256(b).hexdigest()


def sha256_file(p: Path) -> str:
    h = hashlib.sha256()
    with open(p, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def canon(obj) -> str:
    return json.dumps(obj, sort_keys=True, separators=(",", ":"), allow_nan=False)


def natural_key(s: str):
    return [int(t) if t.isdigit() else t for t in re.split(r"(\d+)", str(s))]


def tree_hash(root: Path) -> Dict[str, str]:
    return {str(p.relative_to(root)): sha256_file(p) for p in sorted(root.rglob("*")) if p.is_file()}


def load_yaml(p: Path):
    with open(p, "r", encoding="utf-8") as f:
        return yaml.safe_load(f)


def _png_bytes(mask: np.ndarray) -> bytes:
    buf = io.BytesIO()
    Image.fromarray((mask.astype(np.uint8) * 255), mode="L").save(buf, format="PNG", compress_level=6)
    return buf.getvalue()


# -------------------------------------------------------------------------- vérification source
def verify_source(src: Path, classes_cfg: dict) -> Tuple[dict, bytes, bytes]:
    """Vérifie d'abord dataset.yaml, manifest.jsonl et les quatre ID. Refuse YOLO seul / déjà converti."""
    if not src.is_dir():
        raise SourceAbsent(f"source absente : {src}")
    ds_p, mf_p = src / "dataset.yaml", src / "manifest.jsonl"
    if not ds_p.is_file():
        raise SourceRefused("dataset.yaml absent")
    if not mf_p.is_file():
        raise SourceRefused("manifest.jsonl absent : export YOLO seul refusé (le manifeste est indispensable)")
    ds_bytes, mf_bytes = ds_p.read_bytes(), mf_p.read_bytes()
    ds = yaml.safe_load(ds_bytes) or {}
    names = ds.get("names")
    if isinstance(names, list):
        names = {i: n for i, n in enumerate(names)}
    if not isinstance(names, dict):
        raise SourceRefused("dataset.yaml: 'names' absent")
    try:
        ids = sorted(int(k) for k in names)
    except Exception:
        raise SourceRefused("dataset.yaml: identifiants de classe non entiers")
    if str(ds.get("schema", "")).startswith("SYN_CLEAN") or ds.get("converted") or ds.get("migrated_from"):
        raise SourceRefused("dataset déjà converti (marqueur schema/converted/migrated_from) : refus")
    if ids == [0, 1, 2]:
        raise SourceRefused("dataset à trois classes : déjà converti ; la migration attend le BRUT à quatre classes")
    if ids != [0, 1, 2, 3]:
        raise SourceRefused(f"les quatre ID 0..3 sont attendus, trouvé {ids}")
    first = None
    for line in mf_bytes.decode("utf-8").splitlines():
        if line.strip():
            first = json.loads(line)
            break
    if first is None:
        raise SourceRefused("manifest.jsonl vide")
    if any(k in first for k in ("stem", "raw_id", "raw_classes")):
        raise SourceRefused("manifeste déjà converti (champs stem/raw_id/raw_classes) : refus")
    return ds, ds_bytes, mf_bytes


# ------------------------------------------------------------------------------------ étiquettes
def parse_label(text: str):
    """Retourne la liste de (cls:int, tokens:list[str]) ; lève ValueError si malformé."""
    out = []
    for ln, line in enumerate(text.splitlines(), 1):
        toks = line.split()
        if not toks:
            continue
        if len(toks) < 5:
            raise ValueError(f"ligne {ln}: moins de 5 colonnes")
        cls = int(toks[0])
        vals = [float(t) for t in toks[1:]]
        if not all(math.isfinite(v) for v in vals):
            raise ValueError(f"ligne {ln}: valeur non finie")
        out.append((cls, toks))
    return out


def label_region(toks: List[str], size: Tuple[int, int]) -> Tuple[str, np.ndarray]:
    """Région d'une ligne : ('poly', masque) si polygone YOLO-seg, sinon ('bbox', [x0,y0,x1,y1] px)."""
    w, h = size
    v = [float(t) for t in toks[1:]]
    if len(v) == 4:
        cx, cy, bw, bh = v
        return "bbox", np.array([(cx - bw / 2) * w, (cy - bh / 2) * h, (cx + bw / 2) * w, (cy + bh / 2) * h])
    if len(v) >= 6 and len(v) % 2 == 0:
        pts = [(v[i] * w, v[i + 1] * h) for i in range(0, len(v), 2)]
        im = Image.new("L", (w, h), 0)
        ImageDraw.Draw(im).polygon(pts, fill=1)
        return "poly", np.asarray(im, dtype=bool)
    raise ValueError("format de ligne ni bbox ni polygone")


def _iou_box(a, b) -> float:
    ix0, iy0, ix1, iy1 = max(a[0], b[0]), max(a[1], b[1]), min(a[2], b[2]), min(a[3], b[3])
    inter = max(0.0, ix1 - ix0) * max(0.0, iy1 - iy0)
    ua = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter
    return float(inter / ua) if ua > 0 else 0.0


def overlap_score(kind: str, region, mask: np.ndarray) -> float:
    ys, xs = np.nonzero(mask)
    if len(xs) == 0:
        return 0.0
    if kind == "bbox":
        return _iou_box(region, np.array([xs.min(), ys.min(), xs.max() + 1, ys.max() + 1], dtype=float))
    inter = np.logical_and(region, mask).sum()
    uni = np.logical_or(region, mask).sum()
    return float(inter / uni) if uni else 0.0


# ------------------------------------------------------------------------------- scénarios
def _objets(row, key):
    o = row["objets_vers_monde"]
    if isinstance(o, dict):
        return o[key]
    return o[0 if key == "T01" else 1]


def locate(src: Path, rel_image: str, split: str, suffix: str, kind: str) -> Path:
    stem = Path(rel_image).stem
    if kind == "label":
        return src / "labels" / split / f"{stem}.txt"
    for d in ("masks", "masques"):
        p = src / d / split / f"{stem}_{suffix}.png"
        if p.is_file():
            return p
    return src / "masks" / split / f"{stem}_{suffix}.png"


def load_scenarios(mf_bytes: bytes):
    rows = []
    for ln, line in enumerate(mf_bytes.decode("utf-8").splitlines(), 1):
        if not line.strip():
            continue
        try:
            rows.append(json.loads(line))
        except json.JSONDecodeError as e:
            rows.append({"_parse_error": f"ligne {ln}: {e}", "id": f"__line{ln}"})
    groups: "OrderedDict[str, List[dict]]" = OrderedDict()
    for r in rows:
        groups.setdefault(str(r.get("id")), []).append(r)
    return groups


def process(src: Path, root: Path, out_rel: str, cfg: dict, params: dict):
    """Analyse complète ; retourne (kept, quarantine, excluded, stats). Aucune écriture."""
    classes_cfg = cfg["classes"]
    mounts_cfg = cfg["mounts"]
    raw_to_cur = {int(k): v for k, v in classes_cfg["raw_to_current"].items()}
    excl_id = int(classes_cfg["exclude_whole_scenario_if_raw_id_present"])
    allowed_mounts = set(float(m) for m in mounts_cfg["mounts_deg"])
    _, _, mf_bytes = cfg["_source"]
    groups = load_scenarios(mf_bytes)

    excluded, quarantine, candidates = [], [], []
    for sid in sorted(groups, key=natural_key):
        rows = groups[sid]
        reasons: List[str] = []
        detail: Dict[str, object] = {}
        # -- ancien ID 2 : exclusion du scénario complet (les deux vues), avant toute autre analyse
        raw_cls_all = set()
        rc_rec = None
        for r in rows:
            if rc_rec is None and isinstance(r.get("classes"), list):
                rc_rec = [c for c in r["classes"] if isinstance(c, int)]
            try:
                raw_cls_all |= {int(c) for c in r.get("classes", [])}
            except Exception:
                pass
        if excl_id in raw_cls_all:
            excluded.append({"id": sid, "reason": "EXCLUDED_OLD_ID2", "n_rows": len(rows), "raw_classes": rc_rec,
                             "split": sorted({str(r.get("split")) for r in rows})})
            continue
        if any("_parse_error" in r for r in rows):
            quarantine.append({"id": sid, "reasons": ["MANIFEST_PARSE_ERROR"], "split": None, "raw_classes": rc_rec})
            continue
        # -- structure Top + Side
        vues = [str(r.get("vue", "")).lower() for r in rows]
        if len(rows) != len(set(vues)) or len(rows) > 2:
            reasons.append("DUPLICATE_ROW")
        if sorted(set(vues)) != sorted(VIEWS):
            reasons.append("VIEWS_NOT_TOP_SIDE")
        splits = {str(r.get("split")) for r in rows}
        if len(splits) != 1:
            reasons.append("SPLIT_MISMATCH")
        missing = [f for r in rows for f in REQUIRED_FIELDS if f not in r]
        if missing:
            reasons.append("FIELD_MISSING")
            detail["missing_fields"] = sorted(set(missing))
        if reasons:
            quarantine.append({"id": sid, "reasons": reasons, "split": sorted(splits), "raw_classes": rc_rec,
                               "detail": detail})
            continue
        byview = {str(r["vue"]).lower(): r for r in rows}
        ref = byview["top"]
        # -- cohérence inter-vues des champs partagés
        for f in ("classes", "montages", "pose", "objets_vers_monde", "angles_palonnier_depuis_home_deg"):
            if canon(byview["top"][f]) != canon(byview["side"][f]):
                reasons.append("FIELD_MISMATCH_BETWEEN_VIEWS")
                detail["mismatch_field"] = f
                break
        # -- classes / montages
        try:
            raw_cls = [int(c) for c in ref["classes"]]
            assert len(raw_cls) == 2
            cur_cls = [raw_to_cur[c] for c in raw_cls]
            if any(c is None for c in cur_cls):
                raise KeyError
        except Exception:
            reasons.append("CLASS_OUT_OF_RANGE")
            raw_cls, cur_cls = [], []
        try:
            mnt = [float(m) for m in ref["montages"]]
            if len(mnt) != 2 or any(m not in allowed_mounts for m in mnt):
                raise ValueError
        except Exception:
            reasons.append("MOUNT_NOT_ALLOWED")
        # -- matrices / caméras
        try:
            for k in ("T01", "T02"):
                as_T(_objets(ref, k), f"objets_vers_monde[{k}]")
            for v in VIEWS:
                as_T(byview[v]["camera_vers_monde"], f"{v}.camera_vers_monde")
                as_K(byview[v]["K"], f"{v}.K")
        except (GeometryError, KeyError, IndexError, TypeError, ValueError) as e:
            reasons.append("BAD_MATRIX")
            detail["matrix_error"] = str(e)
        # -- fichiers, tailles, étiquettes, masques
        per_view = {}
        for v in VIEWS:
            r = byview[v]
            vd: Dict[str, object] = {}
            imgp = src / r["image"]
            if not imgp.is_file():
                reasons.append("FILE_MISSING")
                vd["image_missing"] = r["image"]
                per_view[v] = vd
                continue
            vd["image_path"] = imgp
            vd["image_sha"] = sha256_file(imgp)
            try:
                with Image.open(imgp) as im:
                    size = im.size
                    vd["image_fmt"] = im.format
            except Exception:
                reasons.append("IMAGE_UNREADABLE")
                per_view[v] = vd
                continue
            tw, th = (int(x) for x in r["taille_px"])
            if size != (tw, th):
                reasons.append("SIZE_MISMATCH")
                vd["size_mismatch"] = [list(size), [tw, th]]
            vd["size"] = size
            lp = locate(src, r["image"], str(r["split"]), "", "label")
            masks = {}
            for frag in ("T01", "T02"):
                mp = locate(src, r["image"], str(r["split"]), frag, "mask")
                if not mp.is_file():
                    reasons.append("MASK_MISSING")
                    vd.setdefault("masks_missing", []).append(frag)
                    continue
                try:
                    m = np.asarray(Image.open(mp).convert("L")) > 0
                except Exception:
                    reasons.append("MASK_UNREADABLE")
                    continue
                if m.shape != (size[1], size[0]):
                    reasons.append("SIZE_MISMATCH")
                    continue
                if not m.any():
                    reasons.append("MASK_EMPTY")
                masks[frag] = m
            vd["masks"] = masks
            if not lp.is_file():
                reasons.append("FILE_MISSING")
                vd["label_missing"] = str(lp.relative_to(src))
                per_view[v] = vd
                continue
            try:
                lines = parse_label(lp.read_text())
            except ValueError as e:
                reasons.append("LABEL_PARSE")
                vd["label_error"] = str(e)
                per_view[v] = vd
                continue
            if len(lines) != 2:
                reasons.append("LABEL_COUNT")
                vd["label_lines"] = len(lines)
                per_view[v] = vd
                continue
            if any(c not in raw_to_cur or raw_to_cur[c] is None for c, _ in lines):
                reasons.append("CLASS_OUT_OF_RANGE")
                per_view[v] = vd
                continue
            vd["lines"] = lines
            per_view[v] = vd
        # -- conflit de masques visibles
        for v in VIEWS:
            m = per_view[v].get("masks", {})
            if "T01" in m and "T02" in m:
                n = int(np.logical_and(m["T01"], m["T02"]).sum())
                if n > params["conflict_px"]:
                    reasons.append("MASK_CONFLICT")
                    per_view[v]["conflict_px"] = n
        # -- ordre des instances par recouvrement avec les PNG
        order_info = {}
        for v in VIEWS:
            vd = per_view[v]
            if "lines" not in vd or set(vd.get("masks", {})) != {"T01", "T02"}:
                continue
            try:
                regs = [label_region(t, vd["size"]) for _, t in vd["lines"]]
            except ValueError:
                reasons.append("LABEL_PARSE")
                continue
            S = np.array([[overlap_score(k, reg, vd["masks"][f]) for f in ("T01", "T02")] for k, reg in regs])
            ident, swap = S[0, 0] + S[1, 1], S[0, 1] + S[1, 0]
            if max(ident, swap) / 2 < params["order_iou_min"] or abs(ident - swap) < params["order_margin"]:
                reasons.append("OVERLAP_UNRESOLVED")
                vd["overlap_matrix"] = S.round(4).tolist()
                continue
            reorder = bool(swap > ident)
            lines = list(vd["lines"])
            if reorder:
                lines = [lines[1], lines[0]]
            got = [c for c, _ in lines]
            if cur_cls and [raw_to_cur[c] for c in got] != cur_cls:
                reasons.append("LABEL_CLASS_MISMATCH")
                vd["label_classes_raw"] = got
                continue
            vd["lines_ordered"] = lines
            vd["reordered"] = reorder
            order_info[v] = reorder
        reasons = list(dict.fromkeys(reasons))
        if reasons:
            quarantine.append({"id": sid, "reasons": reasons, "split": sorted(splits), "raw_classes": rc_rec, "detail": {
                **detail, **{f"{v}": {k: x for k, x in per_view[v].items() if k in (
                    "image_missing", "label_missing", "masks_missing", "label_error", "label_lines",
                    "conflict_px", "overlap_matrix", "label_classes_raw", "size_mismatch")} for v in VIEWS}}})
            continue
        gt_sig = sha256_bytes(canon({"o": ref["objets_vers_monde"], "m": ref["montages"],
                                     "c": ref["classes"]}).encode())
        candidates.append({"id": sid, "split": next(iter(splits)), "rows": byview, "raw_cls": raw_cls,
                           "cur_cls": cur_cls, "views": per_view, "gt_sig": gt_sig,
                           "img_shas": [per_view[v]["image_sha"] for v in VIEWS]})
    # -- doublons et fuites inter-scénarios (sur les candidats valides)
    def _groups(keyfn):
        g = defaultdict(list)
        for c in candidates:
            for k in keyfn(c):
                g[k].append(c)
        return g

    bad: Dict[str, List[str]] = defaultdict(list)
    dup_of: Dict[str, str] = {}
    for key, members in list(_groups(lambda c: c["img_shas"]).items()) + list(_groups(lambda c: [c["gt_sig"]]).items()):
        ids = sorted({m["id"] for m in members}, key=natural_key)
        if len(ids) < 2:
            continue
        splits = {m["split"] for m in members}
        if len(splits) > 1:
            for i in ids:
                bad[i].append("LEAK_ACROSS_SPLITS")
        else:
            for i in ids[1:]:
                bad[i].append("DUPLICATE")
                dup_of.setdefault(i, ids[0])
    kept = []
    for c in candidates:
        if c["id"] in bad:
            rs = list(dict.fromkeys(bad[c["id"]]))
            q = {"id": c["id"], "reasons": rs, "split": [c["split"]], "raw_classes": c["raw_cls"], "detail": {}}
            if c["id"] in dup_of:
                q["detail"]["duplicate_of"] = dup_of[c["id"]]
            quarantine.append(q)
        else:
            kept.append(c)
    # -- numéros sNNNNN
    nums = {}
    digs = [re.search(r"(\d+)$", c["id"]) for c in kept]
    if kept and all(digs) and len({int(d.group(1)) for d in digs}) == len(kept):
        for c, d in zip(kept, digs):
            nums[c["id"]] = int(d.group(1))
    else:
        for n, c in enumerate(kept, 1):
            nums[c["id"]] = n
    for c in kept:
        c["stem"] = f"s{nums[c['id']]:05d}"
    kept.sort(key=lambda c: c["stem"])
    quarantine.sort(key=lambda q: natural_key(q["id"]))
    return kept, quarantine, excluded


# ------------------------------------------------------------------------------------ écriture
def build_clean(stage: Path, out_rel: str, src: Path, kept, quarantine, excluded, cfg, params, fp, ds_src):
    classes_cfg = cfg["classes"]
    raw_to_cur = {int(k): v for k, v in classes_cfg["raw_to_current"].items()}
    files: Dict[str, str] = {}
    rows_out = []
    for c in kept:
        for v in VIEWS:
            r, vd = c["rows"][v], c["views"][v]
            split, stem_v = c["split"], f"{c['stem']}_{v}"
            rel_img = f"images/{split}/{stem_v}.jpg"
            rel_lab = f"labels/{split}/{stem_v}.txt"
            rel_m = {f: f"masques/{split}/{stem_v}_{f}.png" for f in ("T01", "T02")}
            for rel in [rel_img, rel_lab, *rel_m.values()]:
                (stage / rel).parent.mkdir(parents=True, exist_ok=True)
            if vd["image_fmt"] == "JPEG":
                shutil.copyfile(vd["image_path"], stage / rel_img)
            else:  # ré-encodage consigné
                Image.open(vd["image_path"]).convert("RGB").save(stage / rel_img, quality=95, subsampling=0)
            txt = ""
            for cls, toks in vd["lines_ordered"]:
                txt += " ".join([str(raw_to_cur[cls])] + toks[1:]) + "\n"  # 3->2 une seule fois, coordonnées intactes
            (stage / rel_lab).write_text(txt)
            for f in ("T01", "T02"):
                (stage / rel_m[f]).write_bytes(_png_bytes(vd["masks"][f]))
            for rel in [rel_img, rel_lab, *rel_m.values()]:
                files[rel] = sha256_file(stage / rel)
            row = {k: r[k] for k in REQUIRED_FIELDS}
            row.update({
                "id": c["id"], "stem": c["stem"], "vue": v, "classes": c["cur_cls"], "raw_classes": c["raw_cls"],
                "image": f"{out_rel}/{rel_img}", "label": f"{out_rel}/{rel_lab}",
                "masks": {f: f"{out_rel}/{rel_m[f]}" for f in ("T01", "T02")},
                "raw_image": r["image"], "label_reordered": bool(vd["reordered"]),
                "image_reencoded": vd["image_fmt"] != "JPEG",
            })
            rows_out.append(row)
    rows_out.sort(key=lambda x: (x["stem"], x["vue"]))
    mf = "".join(canon(r) + "\n" for r in rows_out)
    (stage / "manifest.jsonl").write_text(mf)
    splits = sorted({c["split"] for c in kept})
    names = {int(k): v for k, v in classes_cfg["classes"].items()}
    ds = {"schema": "SYN_CLEAN_v3", "path": out_rel, "nc": len(names), "names": names,
          **{s: f"images/{s}" for s in splits},
          "fixture": bool(ds_src.get("fixture", False)), "source_fingerprint": fp}
    (stage / "dataset.yaml").write_text(yaml.safe_dump(ds, sort_keys=True, allow_unicode=True))
    files["manifest.jsonl"] = sha256_bytes(mf.encode())
    files["dataset.yaml"] = sha256_file(stage / "dataset.yaml")

    # contrôles de sortie : aucune classe hors 0..2, aucun ancien index
    for p in (stage / "labels").rglob("*.txt"):
        for line in p.read_text().splitlines():
            assert int(line.split()[0]) in (0, 1, 2), f"classe hors 0..2 dans {p}"
    for r in rows_out:
        assert all(c in (0, 1, 2) for c in r["classes"])

    def _count(key):
        cnt = Counter()
        for q in quarantine:
            for rs in q["reasons"]:
                cnt[rs] += 1
        return dict(sorted(cnt.items()))

    primary = Counter(q["reasons"][0] for q in quarantine)
    cls_cnt = Counter()
    for c in kept:
        for rc, cc in zip(c["raw_cls"], c["cur_cls"]):
            cls_cnt[f"raw{rc}->cur{cc}"] += 1
    split_cnt = Counter(c["split"] for c in kept)
    report = {
        "tool_version": TOOL_VERSION, "params": params, "fixture": bool(ds_src.get("fixture", False)),
        "source_fingerprint": fp,
        "counts": {"scenarios_in_manifest": len(kept) + len(quarantine) + len(excluded),
                   "kept": len(kept), "quarantined": len(quarantine), "excluded_old_id2": len(excluded),
                   "rows_kept": len(rows_out), "kept_by_split": dict(sorted(split_cnt.items())),
                   "fragment_class_mapping": dict(sorted(cls_cnt.items())),
                   "labels_reordered": sum(1 for r in rows_out if r["label_reordered"])},
        "quarantine_reasons_all": _count("all"), "quarantine_reasons_primary": dict(sorted(primary.items())),
        "excluded_ids": [e["id"] for e in excluded],
        "mapping_applied": classes_cfg["raw_to_current"],
    }
    meta = stage / "_meta"
    meta.mkdir()
    (meta / "migration_report.json").write_text(json.dumps(report, indent=2, sort_keys=True) + "\n")
    (meta / "quarantine.jsonl").write_text("".join(canon(q) + "\n" for q in quarantine))
    (meta / "excluded.jsonl").write_text("".join(canon(e) + "\n" for e in excluded))
    prov = {"tool_version": TOOL_VERSION, "source_fingerprint": fp, "params": params,
            "source_files": params["_source_hashes"], "output_sha256": dict(sorted(files.items()))}
    (meta / "provenance.json").write_text(json.dumps(prov, indent=2, sort_keys=True) + "\n")
    return report


def migrate(root: Path, src_rel: str = "data/SYN/source", out_rel: str = "data/SYN/clean",
            conflict_px: int = 0, order_iou_min: float = 0.3, order_margin: float = 0.1,
            replace: bool = False, kit_rel: Optional[str] = None, log=print) -> dict:
    root = Path(root).resolve()
    src, out = root / src_rel, root / out_rel
    if src.resolve() == out.resolve() or str(out.resolve()).startswith(str(src.resolve()) + os.sep):
        raise SourceRefused("la sortie ne peut pas recouvrir la source (aucun écrasement de source)")
    classes_cfg = load_yaml(root / "config/classes.yaml")
    mounts_cfg = load_yaml(root / "config/mounts.yaml")
    ds, ds_bytes, mf_bytes = verify_source(src, classes_cfg)
    params = {"conflict_px": conflict_px, "order_iou_min": order_iou_min, "order_margin": order_margin}
    src_hashes = {"dataset.yaml": sha256_bytes(ds_bytes), "manifest.jsonl": sha256_bytes(mf_bytes),
                  "config/classes.yaml": sha256_file(root / "config/classes.yaml"),
                  "config/mounts.yaml": sha256_file(root / "config/mounts.yaml")}
    fp = sha256_bytes(canon({"p": params, "s": src_hashes, "v": TOOL_VERSION, "out": out_rel}).encode())
    params["_source_hashes"] = src_hashes
    cfg = {"classes": classes_cfg, "mounts": mounts_cfg, "_source": (ds, ds_bytes, mf_bytes)}

    if out.exists():
        prov = out / "_meta" / "provenance.json"
        same = prov.is_file() and json.loads(prov.read_text()).get("source_fingerprint") == fp
        if same:
            # contrôle d'intégrité : les fichiers sortis doivent correspondre aux SHA256 consignés
            expected = json.loads(prov.read_text())["output_sha256"]
            actual = {k: v for k, v in tree_hash(out).items() if not k.startswith("_meta/")}
            if expected == actual:
                log(f"[migrate] clean déjà à jour (fingerprint {fp[:12]}) — inchangé")
                return {"status": "UNCHANGED", "fingerprint": fp}
            raise FileExistsError("clean existant : même fingerprint mais contenu altéré ; relancer avec --replace")
        if not replace:
            raise FileExistsError("clean existant issu d'une autre source/paramétrage ; --replace pour le remplacer "
                                  "(l'ancien est conservé, jamais réutilisé silencieusement)")
    kept, quarantine, excluded = process(src, root, out_rel, cfg, params)
    stage = out.parent / f".{out.name}.stage-{os.getpid()}"
    if stage.exists():
        shutil.rmtree(stage)
    stage.mkdir(parents=True)
    try:
        report = build_clean(stage, out_rel, src, kept, quarantine, excluded, cfg, params, fp, ds)
        if out.exists():
            old = out.parent / f"{out.name}.prev-{json.loads((out / '_meta/provenance.json').read_text()).get('source_fingerprint', 'unknown')[:12]}" \
                if (out / "_meta/provenance.json").is_file() else out.parent / f"{out.name}.prev"
            k = 0
            while old.exists():
                k += 1
                old = old.with_name(old.name + f".{k}")
            os.replace(out, old)
        os.replace(stage, out)  # publication atomique
    except BaseException:
        shutil.rmtree(stage, ignore_errors=True)
        raise
    result = {"status": "MIGRATED", "fingerprint": fp, **report["counts"],
              "quarantine_reasons_all": report["quarantine_reasons_all"]}
    if kit_rel:
        result["kit_v3"] = make_kit_v3(root, kit_rel, log=log)
    return result


# ------------------------------------------------------------------------- kit M3T / benchmark
def make_kit_v3(root: Path, kit_rel: str, log=print) -> dict:
    """Copie v3 du kit (vendor/m3t-kit -> vendor/m3t-kit.v3) : le kit d'origine n'est jamais modifié.

    Dans la copie : caches supprimés (anciens index de classe), marqueur V3_MIGRATION.json, et
    inventaire des tables de classes détectées dans benchmark.py/replay.cpp (lignes à réviser).
    La réécriture automatique des tables n'est PAS faite : la structure des tables est inconnue
    sans le fichier ; elles sont listées pour revue explicite (statut REQUIRES_REVIEW).
    """
    kit = Path(root) / kit_rel
    if not kit.is_dir():
        log(f"[kit] {kit_rel} absent — mise à jour des tables/caches EN ATTENTE (aucun kit fourni)")
        return {"status": "PENDING_KIT_ABSENT", "kit": kit_rel}
    dst = kit.with_name(kit.name + ".v3")
    if dst.exists():
        raise FileExistsError(f"{dst} existe déjà : copie v3 non écrasée")
    tmp = kit.with_name(f".{kit.name}.v3.stage-{os.getpid()}")
    shutil.copytree(kit, tmp)
    removed = []
    for p in sorted(tmp.rglob("*")):
        if p.is_file() and (p.suffix in (".npz", ".pkl", ".cache", ".pickle") or "cache" in p.parts[len(tmp.parts):]):
            removed.append(str(p.relative_to(tmp)))
            p.unlink()
    findings = []
    pat = re.compile(r"(?i)\b(class\w*|cls\w*|names|nc|num_classes)\b.*\b[0-3]\b")
    for name in ("benchmark.py", "replay.cpp"):
        f = tmp / name
        if f.is_file():
            for i, line in enumerate(f.read_text(errors="replace").splitlines(), 1):
                if pat.search(line):
                    findings.append({"file": name, "line": i, "text": line.strip()[:160]})
    info = {"status": "REQUIRES_REVIEW" if findings else "NO_CLASS_TABLE_DETECTED", "source_kit": kit_rel,
            "caches_removed_in_copy": removed, "class_table_candidates": findings,
            "mode_model_rule": "aucun repli sur les classes vraies ; aucun ancien index (0..2 uniquement)"}
    (tmp / "V3_MIGRATION.json").write_text(json.dumps(info, indent=2, sort_keys=True) + "\n")
    os.replace(tmp, dst)
    return info


# -------------------------------------------------------------------------------------- CLI
def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--root", default=str(ROOT_DEFAULT), help="racine du dépôt (contient config/, assets/, calibration/)")
    ap.add_argument("--src", default="data/SYN/source")
    ap.add_argument("--out", default="data/SYN/clean")
    ap.add_argument("--conflict-px", type=int, default=0, help="pixels de recouvrement T01/T02 tolérés")
    ap.add_argument("--order-iou-min", type=float, default=0.3)
    ap.add_argument("--order-margin", type=float, default=0.1)
    ap.add_argument("--replace", action="store_true", help="remplacer un clean différent (ancien conservé en .prev-*)")
    ap.add_argument("--kit", default=None, help="ex. vendor/m3t-kit : produit la copie v3 (tables/caches)")
    a = ap.parse_args(argv)
    try:
        res = migrate(Path(a.root), a.src, a.out, a.conflict_px, a.order_iou_min, a.order_margin, a.replace, a.kit)
    except SourceAbsent as e:
        print(f"[migrate] SOURCE_ABSENTE: {e}\n[migrate] essai réel EN ATTENTE — aucune donnée fabriquée.", file=sys.stderr)
        return EXIT_ABSENT
    except SourceRefused as e:
        print(f"[migrate] SOURCE_REFUSÉE: {e}", file=sys.stderr)
        return EXIT_REFUSED
    except FileExistsError as e:
        print(f"[migrate] REFUS: {e}", file=sys.stderr)
        return EXIT_EXISTS
    print(json.dumps(res, indent=2, sort_keys=True, ensure_ascii=False))
    return EXIT_OK


if __name__ == "__main__":
    sys.exit(main())
