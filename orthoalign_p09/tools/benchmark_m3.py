#!/usr/bin/env python3
"""tools/benchmark_m3.py — M3 : benchmark de l'initialisation grande distance sur data/SYN/wide/<niveau>/.

Pour chaque cas et variante de masques (exact | perturbed | yolo) :
  1. copie pair.json + observations.json dans runs/<id>_<variante>/ (jamais écrasé en silence) ;
  2. coarse.search.run_dir -> runs/<id>_<variante>/candidates.json   (l'inférence ne lit PAS gt/) ;
  3. SEULEMENT ensuite, lit gt/<id>.json pour noter : rappel top-K (3 mm / 5°), p50/p95 des erreurs, taux HOLD,
     faux acceptés (OK mais hypothèse rang 1 hors tolérance), durées — séparément par niveau, variante et classe,
     rejets inclus. Les seuils de décision de production (coarse.search.DECISION) ne dépendent pas du GT.
Reprenable : un résultat par cas dans reports/M3/cases/<id>_<variante>.json ; --budget-s limite la durée d'un appel
(les appels d'outil sont plafonnés ; relancer pour continuer). --report agrège ce qui existe déjà.

Erreur d'un fragment = distance d'origine (mm) + angle géodésique (deg) de la pose B_T_Fi. Succès d'un cas (top-K) :
une des K premières hypothèses a F1 ET F2 sous 3 mm / 5° ET montages égaux au GT. Rappel « sans montage » aussi rapporté.
Cas « observables propres » = fixture GT : hors rejets imposés, hors cas proches, champ complet (flags vides).
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import shutil
import sys
import time
from collections import defaultdict
from pathlib import Path
from typing import Dict, List, Optional

import numpy as np

ROOT_DEFAULT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT_DEFAULT))
from coarse import search as se  # noqa: E402
from coarse import score as sco  # noqa: E402
from geometry import project as gp  # noqa: E402

TOL_MM, TOL_DEG = 3.0, 5.0


def case_dirs(root: Path, level: str):
    return root / "data/SYN/wide" / level


def prepare_run(root: Path, level: str, cid: str, variant: str) -> str:
    src = case_dirs(root, level) / "cases" / cid
    rel = f"runs/{cid}_{variant}"
    dst = root / rel
    dst.mkdir(parents=True, exist_ok=True)
    for name, s in (("pair.json", src / "pair.json"), ("observations.json", src / variant / "observations.json")):
        if not s.is_file():
            raise FileNotFoundError(f"{s} (variante {variant} indisponible)")
        if (dst / name).exists() and (dst / name).read_bytes() != s.read_bytes():
            raise FileExistsError(f"{dst/name} diffère de la source : pas de réutilisation silencieuse")
        shutil.copyfile(s, dst / name)
    return rel


def score_against_gt(doc: Dict, gt: Dict, ks=(1, 3, 5, 8)) -> Dict:
    """Notation (utilise le GT — appelée après l'inférence uniquement)."""
    out = {"status": doc["status"], "reason": doc["reason"], "class_pred": doc["class_id"],
           "class_gt": gt["classes"]["T01"] if gt["classes"]["T01"] == gt["classes"]["T02"] else None}
    F1g, F2g = np.array(gt["B_T_F1"]), np.array(gt["B_T_F2"])
    errs = []
    for h in doc["hypotheses"]:
        e1 = se.pose_distance(np.array(h["B_T_F1"]), F1g)
        e2 = se.pose_distance(np.array(h["B_T_F2"]), F2g)
        errs.append({"rank": h["rank"], "mount_ok": h["mount_deg"] == gt["mount_deg"], "F1_mm": e1[0], "F1_deg": e1[1],
                     "F2_mm": e2[0], "F2_deg": e2[1],
                     "within_tol": bool(e1[0] <= TOL_MM and e2[0] <= TOL_MM and e1[1] <= TOL_DEG and e2[1] <= TOL_DEG)})
    out["hyp_errors"] = errs
    for k in ks:
        top = errs[:k]
        out[f"hit_top{k}"] = bool(any(e["within_tol"] and e["mount_ok"] for e in top))
        out[f"hit_top{k}_pose_only"] = bool(any(e["within_tol"] for e in top))
    if errs:
        out["rank1"] = errs[0]
    out["false_accept"] = bool(doc["status"] == "OK" and errs and not (errs[0]["within_tol"] and errs[0]["mount_ok"]))
    return out


def run_case(root: Path, level: str, cid: str, variant: str, params: se.Params, store, force=False) -> Dict:
    res_p = root / "reports/M3/cases" / f"{cid}_{variant}.json"
    if res_p.exists() and not force:
        return json.loads(res_p.read_text())
    rel = prepare_run(root, level, cid, variant)
    t0, c0 = time.perf_counter(), time.process_time()
    cand_p = root / rel / "candidates.json"
    if cand_p.exists():
        cand_p.unlink()                                                   # résultat précédent jamais réutilisé
    doc = se.run_dir(root, rel, params, overwrite=True, store=store)
    wall, cpu = time.perf_counter() - t0, time.process_time() - c0
    gt = json.loads((case_dirs(root, level) / "gt" / f"{cid}.json").read_text())          # lecture GT APRÈS inférence
    r = score_against_gt(doc, gt)
    r.update({"id": cid, "variant": variant, "level": level, "kind": gt["kind"], "invalid": gt["invalid"],
              "observable_clean": gt["observable_clean"], "mechanical_flag": gt["mechanical_flag"],
              "gap_is_wide_case": gt["gap_is_wide_case"], "gap_x_mm": gt["gap_x_m"] * 1000,
              "wall_s": wall, "cpu_s": cpu, "gpu_s": None, "stage_timing": doc.get("timing", {})})
    res_p.parent.mkdir(parents=True, exist_ok=True)
    res_p.write_text(json.dumps(r, indent=2, sort_keys=True, allow_nan=False) + "\n")
    return r


# --------------------------------------------------------------------------------- agrégation
def pct(a, q):
    return float(np.percentile(a, q)) if len(a) else None


def aggregate(results: List[Dict]) -> Dict:
    def block(rs):
        clean = [r for r in rs if r["observable_clean"]]
        n = len(rs)
        d = {"n_cases": n, "n_observable_clean": len(clean),
             "status": {s: sum(1 for r in rs if r["status"] == s) for s in sorted({r["status"] for r in rs})},
             "hold_rate": (sum(1 for r in rs if r["status"] == "HOLD") / n) if n else None,
             "false_accepted": sum(1 for r in rs if r["false_accept"]),
             "wall_s_p50": pct([r["wall_s"] for r in rs], 50), "wall_s_p95": pct([r["wall_s"] for r in rs], 95),
             "cpu_s_mean": float(np.mean([r["cpu_s"] for r in rs])) if rs else None}
        for k in (1, 3, 5, 8):
            d[f"recall_top{k}_clean"] = (sum(r[f"hit_top{k}"] for r in clean) / len(clean)) if clean else None
            d[f"recall_top{k}_pose_only_clean"] = (sum(r[f"hit_top{k}_pose_only"] for r in clean) / len(clean)) if clean else None
        e = [r["rank1"] for r in clean if "rank1" in r]
        for fr in ("F1", "F2"):
            d[f"{fr}_mm_p50"], d[f"{fr}_mm_p95"] = pct([x[f"{fr}_mm"] for x in e], 50), pct([x[f"{fr}_mm"] for x in e], 95)
            d[f"{fr}_deg_p50"], d[f"{fr}_deg_p95"] = pct([x[f"{fr}_deg"] for x in e], 50), pct([x[f"{fr}_deg"] for x in e], 95)
        best = []
        for r in clean:                                          # meilleure hypothèse du top-8 (plus petite erreur F2)
            if r["hyp_errors"]:
                b = min(r["hyp_errors"][:8], key=lambda x: x["F2_mm"] / TOL_MM + x["F2_deg"] / TOL_DEG)
                best.append(b)
        d["best_of_top8_F2_mm_p50"], d["best_of_top8_F2_mm_p95"] = pct([b["F2_mm"] for b in best], 50), pct([b["F2_mm"] for b in best], 95)
        d["best_of_top8_F2_deg_p50"], d["best_of_top8_F2_deg_p95"] = pct([b["F2_deg"] for b in best], 50), pct([b["F2_deg"] for b in best], 95)
        return d

    out = {"overall": block(results), "by_level_variant": {}, "by_class": {}, "by_kind": {}, "invalid_expected": {}}
    groups = defaultdict(list)
    for r in results:
        groups[(r["level"], r["variant"])].append(r)
    for (lv, va), rs in sorted(groups.items()):
        out["by_level_variant"][f"{lv}/{va}"] = block(rs)
        for c in (0, 1, 2):
            sub = [r for r in rs if r["class_gt"] == c and not r["invalid"]]
            if sub:
                out["by_class"][f"{lv}/{va}/class{c}"] = block(sub)
        for k in sorted({r["kind"] for r in rs}):
            out["by_kind"][f"{lv}/{va}/{k}"] = block([r for r in rs if r["kind"] == k])
        for inv in sorted({r["invalid"] for r in rs if r["invalid"]}):
            sub = [r for r in rs if r["invalid"] == inv]
            out["invalid_expected"][f"{lv}/{va}/{inv}"] = {"n": len(sub), "status": {s: sum(1 for r in sub if r["status"] == s) for s in sorted({r["status"] for r in sub})},
                                                          "reasons": sorted({x for r in sub for x in r["reason"]})}
    return out


def write_reports(root: Path, results: List[Dict]):
    rep = root / "reports/M3"
    rep.mkdir(parents=True, exist_ok=True)
    agg = aggregate(results)
    (rep / "summary.json").write_text(json.dumps(agg, indent=2, sort_keys=True, allow_nan=False) + "\n")
    with open(rep / "cases.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["id", "variant", "kind", "class_gt", "class_pred", "invalid", "observable_clean", "status", "reason", "hit_top1",
                    "hit_top3", "hit_top8", "F1_mm_rank1", "F1_deg_rank1", "F2_mm_rank1", "F2_deg_rank1", "false_accept", "wall_s", "cpu_s", "gpu_s"])
        for r in sorted(results, key=lambda r: (r["variant"], r["id"])):
            e = r.get("rank1", {})
            w.writerow([r["id"], r["variant"], r["kind"], r["class_gt"], r["class_pred"], r["invalid"], r["observable_clean"], r["status"],
                        "|".join(r["reason"]), r["hit_top1"], r["hit_top3"], r["hit_top8"], e.get("F1_mm", ""), e.get("F1_deg", ""),
                        e.get("F2_mm", ""), e.get("F2_deg", ""), r["false_accept"], round(r["wall_s"], 2), round(r["cpu_s"], 2), ""])
    with open(rep / "stage_timing.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["id", "variant", "stage", "cpu_s", "wall_s", "gpu_s"])
        for r in sorted(results, key=lambda r: (r["variant"], r["id"])):
            for st, v in r["stage_timing"].items():
                w.writerow([r["id"], r["variant"], st, v["cpu_s"], v["wall_s"], ""])
    return agg


def write_overlay(root: Path, level: str, cid: str, variant: str):
    """Superposition : contour des masques observés (rouge) + silhouette rendue de l'hypothèse rang 1 (vert)."""
    from PIL import Image
    rel = f"runs/{cid}_{variant}"
    doc = json.loads((root / rel / "candidates.json").read_text())
    if not doc["hypotheses"]:
        return None
    pair = json.loads((root / rel / "pair.json").read_text())
    h = doc["hypotheses"][0]
    store = sco.MeshStore(root)
    bones = store.bones(doc["class_id"])
    views = {v: {"K": np.array(pair["views"][v]["K"]), "size_px": pair["views"][v]["size_px"], "B_T_C": np.array(pair["views"][v]["B_T_C"])} for v in ("Top", "Side")}
    inst = gp.scene_instances(np.array(h["B_T_F1"]), np.array(h["B_T_F2"]), *h["mount_deg"], bones, store.occluders(), dict(sco.ROLE_ID))
    R = gp.render_scene(views, inst)
    obs = json.loads((root / rel / "observations.json").read_text())
    tiles = []
    for v in ("Top", "Side"):
        im = np.asarray(Image.open(root / pair["views"][v]["image"]).convert("RGB")).copy()
        for i in obs["views"][v]["instances"]:
            m = np.asarray(Image.open(root / i["mask_png"]).convert("L")) > 0
            im[sco.edge(m)] = (255, 40, 40)
        for rid in (1, 2):
            im[sco.edge(R[v]["id_map"] == rid)] = (40, 255, 40)
        tiles.append(im)
    p = root / "reports/M3/overlays" / f"{cid}_{variant}.png"
    p.parent.mkdir(parents=True, exist_ok=True)
    Image.fromarray(np.concatenate(tiles, axis=0)).save(p)
    return str(p.relative_to(root))


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--root", default=str(ROOT_DEFAULT))
    ap.add_argument("--level", default="fast")
    ap.add_argument("--variant", default="exact", choices=["exact", "perturbed", "yolo"])
    ap.add_argument("--stride", type=int, default=1, help="un cas sur N (échantillon déterministe)")
    ap.add_argument("--offset", type=int, default=0)
    ap.add_argument("--max-cases", type=int, default=None)
    ap.add_argument("--budget-s", type=float, default=250.0, help="durée max de cet appel (reprenable)")
    ap.add_argument("--force", action="store_true")
    ap.add_argument("--report", action="store_true", help="agrège seulement les résultats existants")
    ap.add_argument("--overlays", type=int, default=4, help="nombre de superpositions écrites (hypothèse rang 1)")
    ap.add_argument("--n-rand-rot", type=int, default=None)
    a = ap.parse_args(argv)
    root = Path(a.root).resolve()
    idx_p = case_dirs(root, a.level) / "index.json"
    if not idx_p.is_file():
        print(f"[benchmark] {idx_p} absent : lancer tools/make_wide.py d'abord (essai en attente)", file=sys.stderr)
        return 3
    index = json.loads(idx_p.read_text())
    ids = [c["id"] for c in index["cases"]][a.offset::a.stride]
    if a.max_cases:
        ids = ids[:a.max_cases]
    params = se.Params()
    if a.n_rand_rot is not None:
        params.n_rand_rot = a.n_rand_rot
    t_start = time.perf_counter()
    done = left = 0
    if not a.report:
        store = sco.MeshStore(root)
        for cid in ids:
            if (root / "reports/M3/cases" / f"{cid}_{a.variant}.json").exists() and not a.force:
                continue
            if time.perf_counter() - t_start > a.budget_s:
                left += 1
                continue
            try:
                run_case(root, a.level, cid, a.variant, params, store, a.force)
                done += 1
            except FileNotFoundError as e:
                print(f"[benchmark] {cid}: {e}", file=sys.stderr)
                return 3
    results = [json.loads(p.read_text()) for p in sorted((root / "reports/M3/cases").glob("*.json"))] if (root / "reports/M3/cases").is_dir() else []
    if not results:
        print("[benchmark] aucun résultat", file=sys.stderr)
        return 3
    agg = write_reports(root, results)
    for r in [r for r in results if r["variant"] == a.variant][:a.overlays]:
        write_overlay(root, r["level"], r["id"], r["variant"])
    print(json.dumps({"done_this_call": done, "remaining_in_selection": left, "n_results_total": len(results),
                      "overall": {k: agg["overall"][k] for k in ("n_cases", "n_observable_clean", "recall_top8_clean", "hold_rate", "false_accepted")}}, indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main())
