"""tests/test_m3.py — M3. Tout jeu de données ici est une FIXTURE (maillages factices, scènes optiques) :
les chiffres valident le code, pas des performances réelles."""
import copy
import hashlib
import json
import shutil
import sys
from pathlib import Path

import numpy as np
import pytest

REPO = Path(__file__).resolve().parents[1]
for p in (REPO, REPO / "tools", REPO / "tests"):
    sys.path.insert(0, str(p))

import fixture_syn as fx  # noqa: E402
import make_wide as mw  # noqa: E402
import make_blender_batch as mbb  # noqa: E402
import run_yolo as ry  # noqa: E402
import benchmark_m3 as bm  # noqa: E402
from coarse import search as se, score as sco, triangulate as tri  # noqa: E402
from geometry import project as gp  # noqa: E402
import yaml  # noqa: E402

FAST = Params = se.Params(n_rand_rot=8, roll_samples=8, top_n=3, max_evals_refine=40, stability_draws=2)


def tree(root):
    return {str(p.relative_to(root)): hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted(root.rglob("*")) if p.is_file()}


@pytest.fixture(scope="module")
def wide(tmp_path_factory):
    fx.use_short_bones(True)
    root = fx.make_repo_root(tmp_path_factory.mktemp("m3"))
    mw.main_generate(root, log=lambda *_: None)
    return root


def stage(root, cid, variant="exact"):
    base = root / "data/SYN/wide/fast/cases" / cid
    rd = root / "runs" / f"{cid}_{variant}"
    rd.mkdir(parents=True, exist_ok=True)
    shutil.copyfile(base / "pair.json", rd / "pair.json")
    shutil.copyfile(base / variant / "observations.json", rd / "observations.json")
    return f"runs/{cid}_{variant}"


def gt_of(root, cid):
    return json.loads((root / "data/SYN/wide/fast/gt" / f"{cid}.json").read_text())


# ------------------------------------------------------------------------------ triangulation
def test_triangulation_exact_and_conditioning():
    P = np.array([-0.3, 0.02, 0.01])
    K = np.array([[450.0, 0, 320], [0, 450, 180], [0, 0, 1]])
    Tt = np.array(yaml.safe_load((REPO / "config/frames.yaml").read_text())["design_B_T_Ct_cv"], float)
    Ts = np.array(yaml.safe_load((REPO / "config/frames.yaml").read_text())["design_B_T_Cs_cv"], float)
    uv = []
    for T in (Tt, Ts):
        u, z = gp.project_points(K, T, P[None])
        uv.append(u[0])
    r1, r2 = tri.pixel_ray(K, Tt, uv[0]), tri.pixel_ray(K, Ts, uv[1])
    t = tri.triangulate_rays(*r1, *r2)
    assert np.allclose(t["point"], P, atol=1e-9) and t["ray_distance"] < 1e-9 and t["positive"]
    assert 85.0 < t["angle_deg"] < 91.0                                  # caméras à ~90° : bien conditionné
    par = tri.triangulate_rays(np.zeros(3), np.array([0, 0, 1.0]), np.array([0.1, 0, 0]), np.array([0, 0, 1.0]))
    assert par["point"] is None and par["cond"] == float("inf")        # rayons parallèles : refus
    assert not tri.triangulate_rays(np.zeros(3), np.array([0, 0, 1.0]), np.array([1.0, 0, 0]), np.array([1.0, 0, -1.0]))["positive"]


# ------------------------------------------------------------------------------------ YOLO
def _stub(masks_orig, orig_wh, fmt):
    """Faux modèle : produit proto + coefficients encodant des masques connus, en coordonnées letterbox 768."""
    W, H = orig_wh
    s = min(768 / H, 768 / W)
    nw, nh = round(W * s), round(H * s)
    px, py = (768 - nw) // 2, (768 - nh) // 2
    nm, pr = len(masks_orig), 192
    proto = np.zeros((nm, pr, pr), np.float32)
    rows = []
    from PIL import Image
    for k, m in enumerate(masks_orig):
        lb = np.zeros((768, 768), np.float32)
        lb[py:py + nh, px:px + nw] = np.asarray(Image.fromarray(m.astype(np.uint8) * 255).resize((nw, nh), Image.BILINEAR)) / 255.0
        small = np.asarray(Image.fromarray(lb, mode="F").resize((pr, pr), Image.BILINEAR))
        proto[k] = np.where(small > 0.5, 8.0, -8.0)
        ys, xs = np.nonzero(lb > 0.5)
        coef = np.zeros(nm, np.float32)
        coef[k] = 1.0
        rows.append((xs.min(), ys.min(), xs.max() + 1, ys.max() + 1, 0.9 - 0.1 * k, k % 3, coef))
    if fmt == "end2end":
        det = np.array([[*r[:6], *r[6]] for r in rows], np.float32)[None]
    else:
        A = np.zeros((4 + 3 + nm, len(rows) + 5), np.float32)
        for i, r in enumerate(rows):
            A[:4, i] = [(r[0] + r[2]) / 2, (r[1] + r[3]) / 2, r[2] - r[0], r[3] - r[1]]
            A[4 + r[5], i] = r[4]
            A[7:, i] = r[6]
        det = A[None]
    return det, proto[None], (s, (px, py), (nw, nh))


@pytest.mark.parametrize("fmt", ["end2end", "raw"])
def test_letterbox_decode_parity_known_pair(fmt):
    W, H = 640, 360
    m1 = np.zeros((H, W), bool); m1[100:160, 80:330] = True
    m2 = np.zeros((H, W), bool); m2[120:180, 380:600] = True
    det, proto, (s, pad, nw) = _stub([m1, m2], (W, H), fmt)
    out = ry.decode_seg(det, proto, (W, H), s, pad, nw, nc=3, conf=0.25)
    assert len(out) == 2 and ry.detect_format(det, proto, 3) == fmt
    for m, o in zip((m1, m2), sorted(out, key=lambda i: -i["score"])):
        assert (np.logical_and(m, o["mask"]).sum() / np.logical_or(m, o["mask"]).sum()) > 0.95
    # padding inversé : boîte renvoyée dans le repère d'origine (pas 768)
    b = out[0]["bbox_xyxy_px"]
    assert abs(b[0] - 80) < 3 and abs(b[1] - 100) < 3 and abs(b[2] - 330) < 3 and abs(b[3] - 160) < 3


def test_letterbox_geometry_and_missing_weights(tmp_path):
    img = np.zeros((360, 640, 3), np.uint8)
    c, s, pad, nwh = ry.letterbox(img)
    assert c.shape == (768, 768, 3) and s == pytest.approx(1.2) and pad == (0, 168) and nwh == (768, 432)
    assert np.all(c[0] == 114) and ry.unletterbox_box([0, 168, 768, 600], s, pad, (640, 360)) == [0.0, 0.0, 640.0, 360.0]
    assert ry.main(["--root", str(tmp_path), "--run", "runs/x"]) == ry.EXIT_PENDING     # aucun poids : en attente


# -------------------------------------------------------------------------------- make_wide
def test_gap_definition_and_gt_isolated(wide):
    idx = json.loads((wide / "data/SYN/wide/fast/index.json").read_text())
    n_wide = 0
    for c in idx["cases"]:
        g = gt_of(wide, c["id"])
        if g["gap_is_wide_case"]:
            n_wide += 1
            assert abs(g["gap_x_m"] * 1000 - g["gap_target_mm"]) < 1e-6          # gap mesuré après rotation = cible
            assert abs(g["origin_gap_m"] - g["gap_x_m"]) > 0.05                   # gap != écart d'origines
        assert g["executable"] is False
    assert n_wide >= 30
    assert "B_T_F2" not in json.dumps(idx)                                         # index sans vérité terrain
    for p in (wide / "data/SYN/wide/fast/cases").rglob("*.json"):
        assert "B_T_F" not in p.read_text()                                        # pair/observations sans GT
    kinds = {c["kind"] for c in idx["cases"]}
    assert {"axial", "rot_single", "rot_combined", "translation_yz", "close", "invalid_class_disparity",
            "invalid_missing_mask", "invalid_out_of_field"} <= kinds


def test_make_wide_deterministic_and_independent_check(tmp_path_factory):
    fx.use_short_bones(True)
    r1 = fx.make_repo_root(tmp_path_factory.mktemp("d1"))
    r2 = fx.make_repo_root(tmp_path_factory.mktemp("d2"))
    for r in (r1, r2):
        mw.main_generate(r, max_cases=6, log=lambda *_: None)
    a, b = tree(r1 / "data/SYN/wide/fast"), tree(r2 / "data/SYN/wide/fast")
    a.pop("index.json"), b.pop("index.json")                                       # index contient des durées
    assert a == b
    chk = json.loads((r1 / "data/SYN/wide/fast/index.json").read_text())["independent_projection_check"]
    for v in chk.values():
        for r in v.values():
            assert r["inside"] > 0.999 and r["bbox_overshoot_px"] < 1.0


def test_specs_cover_required_matrix():
    specs = mw.build_case_specs()
    assert {(s["class_t01"]) for s in specs if not s.get("invalid")} == {0, 1, 2}
    assert {tuple(s["mount_deg"]) for s in specs} >= set(mw.MOUNTS)
    assert {s["gap_mm"] for s in specs if s["kind"] == "axial"} == {100.0, 125.0, 150.0}
    angs = {a for s in specs if s["kind"] == "rot_single" for a in s["platform_delta"]["rpy_deg"] if a}
    assert angs == {18.0, -18.0, 30.0, -30.0}
    assert any(s["kind"] == "rot_combined" for s in specs) and any(s["kind"] == "translation_yz" for s in specs)
    assert {s.get("invalid") for s in specs if s.get("invalid")} == {"CLASS_DISPARITY", "MASK_MISSING", "OUT_OF_FIELD"}


def test_blender_batch_prepared_not_run(tmp_path_factory):
    fx.use_short_bones(True)
    r = fx.make_repo_root(tmp_path_factory.mktemp("b"))
    doc1 = mbb.emit(r)
    t1 = tree(r / "data/SYN/wide/rgb")
    doc2 = mbb.emit(r)
    assert t1 == tree(r / "data/SYN/wide/rgb") and doc1["n_jobs"] == 24
    import ast
    ast.parse((r / "data/SYN/wide/rgb/blender_render_job.py").read_text())
    j = doc1["jobs"][1]
    gt = json.loads((r / "data/SYN/wide/rgb/gt" / f"{j['job_id']}.json").read_text())
    assert j["executable"] is False and "B_T_F1" not in json.dumps(doc1)
    # les mors mobiles suivent P : delta @ repos(P_home) = P courant (en W, mm)
    cfg_b = yaml.safe_load((r / "config/frames.yaml").read_text())
    BW = np.array(cfg_b["B_T_W"], float)
    Wp = np.array(yaml.safe_load((r / "config/mounts.yaml").read_text())["W_T_P_home_generator"], float)
    d = np.array(j["jaw_delta_mobile_W_mm"]); d[:3, 3] /= 1000
    assert np.allclose(d @ Wp, gp.inv_T(BW) @ np.array(gt["B_T_P"]), atol=1e-9)
    assert mbb.main(["--root", str(r), "--run"]) == 3                               # Blender/.blend absents


# ------------------------------------------------------------------------------- recherche
def test_search_finds_true_pose_in_topk_and_never_reads_gt(wide, monkeypatch):
    cid = "w0030" if (wide / "data/SYN/wide/fast/gt/w0030.json").exists() else "w0004"
    rel = stage(wide, cid)
    gt = gt_of(wide, cid)
    hidden = wide / "data/SYN/wide/fast/gt"
    shutil.move(hidden, wide / "gt_hidden")                                         # l'inférence tourne sans GT
    try:
        doc = se.run_dir(wide, rel, FAST, overwrite=True)
    finally:
        shutil.move(wide / "gt_hidden", hidden)
    assert doc["class_id"] == gt["classes"]["T01"] and doc["executable"] is False
    r = bm.score_against_gt(doc, gt)
    assert r["hit_top8_pose_only"], r["hyp_errors"][:3]
    assert [h["rank"] for h in doc["hypotheses"]] == list(range(1, len(doc["hypotheses"]) + 1))
    assert doc["hypotheses"][0]["score"] >= doc["hypotheses"][-1]["score"]
    assert set(doc["timing"]) >= {"associate", "F1_search", "F2_sample", "F2_refine", "joint_score"}
    assert all(v["gpu_s"] is None for v in doc["timing"].values())
    from jsonschema import Draft202012Validator
    sch = json.loads((REPO / "schemas/candidates.schema.json").read_text())
    assert not list(Draft202012Validator(sch).iter_errors(doc))


def test_forced_failures_class_disparity_missing_mask_and_real_null(wide):
    idx = json.loads((wide / "data/SYN/wide/fast/index.json").read_text())
    inv = {c["invalid"]: c["id"] for c in idx["cases"] if c["invalid"]}
    d = se.run_dir(wide, stage(wide, inv["CLASS_DISPARITY"]), FAST, overwrite=True)
    assert d["status"] == "TYPE_INVALID" and d["hypotheses"] == [] and d["class_id"] is None
    d = se.run_dir(wide, stage(wide, inv["MASK_MISSING"]), FAST, overwrite=True)
    assert d["status"] == "REJECTED" and any(r.startswith("INSTANCE_COUNT") for r in d["reason"]) and d["hypotheses"] == []
    # masque PNG supprimé sur disque
    cid = idx["cases"][0]["id"]
    rel = stage(wide, cid)
    obs = json.loads((wide / rel / "observations.json").read_text())
    (wide / obs["views"]["Side"]["instances"][0]["mask_png"]).rename(wide / "tmp_mask.png")
    try:
        d = se.run_dir(wide, rel, FAST, overwrite=True)
    finally:
        (wide / "tmp_mask.png").rename(wide / obs["views"]["Side"]["instances"][0]["mask_png"])
    assert d["status"] == "REJECTED" and any(r.startswith("MASK_MISSING") for r in d["reason"])
    # donnée réelle null interdit la fonction dépendante
    rel = stage(wide, cid)
    p = json.loads((wide / rel / "pair.json").read_text())
    p["source"] = "REAL"
    (wide / rel / "pair.json").write_text(json.dumps(p))
    d = se.run_dir(wide, rel, FAST, overwrite=True)
    assert d["status"] == "HOLD" and d["reason"] == ["REAL_F1_MOUNT_DATUM_NULL"] and d["hypotheses"] == []


def test_mount_undetermined_when_geometry_symmetric(tmp_path_factory):
    """Fragments symétriques (roll pi invariant) et mors hors champ : le montage n'est pas observable -> plusieurs
    montages conservés et jamais OK."""
    fx.use_short_bones(True)
    root = fx.make_repo_root(tmp_path_factory.mktemp("sym"))
    mf = yaml.safe_load((root / "assets/mesh_frames.yaml").read_text())
    for frag, (x0, x1) in (("T01", (-0.04, 0.08235)), ("T02", (-0.08185, 0.04))):
        V, F = fx._box(x0, x1, -0.015, 0.015, -0.01, 0.01)
        fx.write_obj(root / mf["bone_meshes"]["0"][frag], V, F)
    for name, rel in mf["occluder_meshes"].items():
        V, F = fx._box(-0.01, 0.01, 0.5, 0.52, 0.5, 0.52)                         # loin de la scène
        fx.write_obj(root / rel, V, F)
    mw.main_generate(root, max_cases=1, log=lambda *_: None)
    d = se.run_dir(root, stage(root, "w0000"), FAST, overwrite=True)
    mounts = {tuple(h["mount_deg"]) for h in d["hypotheses"]}
    assert d["status"] == "HOLD" and len(mounts) >= 2
    assert {"MOUNT_UNDETERMINED", "AMBIGUOUS_MARGIN", "VISIBLE_SYMMETRY"} & set(d["reason"])


def test_score_prefers_true_pose_and_contours_exclude_occlusion(wide):
    cid = "w0000"
    gt = gt_of(wide, cid)
    pair = json.loads((wide / "data/SYN/wide/fast/cases" / cid / "pair.json").read_text())
    store = sco.MeshStore(wide)
    views = {v: {"K": np.array(pair["views"][v]["K"]), "size_px": [640, 360], "B_T_C": np.array(pair["views"][v]["B_T_C"])} for v in ("Top", "Side")}
    bones = store.bones(gt["classes"]["T01"])
    F1, F2 = np.array(gt["B_T_F1"]), np.array(gt["B_T_F2"])
    r1, r2 = (np.radians(m) for m in gt["mount_deg"])
    inst = gp.scene_instances(F1, F2, *gt["mount_deg"], bones, store.occluders(), dict(sco.ROLE_ID))
    R = gp.render_scene(views, inst)
    masks = {v: {"F1": R[v]["id_map"] == 1, "F2": R[v]["id_map"] == 2} for v in views}
    sc = sco.Scorer(views, masks, bones, store.occluders(), 1)
    s0 = sc.score(F1, F2, r1, r2)
    assert s0 > 0.999
    shifted = F2.copy(); shifted[0, 3] += 0.01
    assert sc.score(F1, shifted, r1, r2) < s0 - 0.01
    assert sc.score(F1, F2, r1, r2, roles=("F2",)) > 0.999


# --------------------------------------------------------------------------------- benchmark
def test_benchmark_scoring_and_aggregation(wide):
    gt = gt_of(wide, "w0000")
    doc = {"status": "OK", "reason": [], "class_id": 0, "hypotheses": [
        {"rank": 1, "mount_deg": gt["mount_deg"], "B_T_F1": gt["B_T_F1"], "B_T_F2": gt["B_T_F2"]},
    ]}
    r = bm.score_against_gt(doc, gt)
    assert r["hit_top1"] and not r["false_accept"] and r["rank1"]["F2_mm"] < 1e-9
    bad = copy.deepcopy(doc)
    T = np.array(gt["B_T_F2"]); T[0, 3] += 0.02
    bad["hypotheses"][0]["B_T_F2"] = T.tolist()
    rb = bm.score_against_gt(bad, gt)
    assert not rb["hit_top1"] and rb["false_accept"] and rb["rank1"]["F2_mm"] == pytest.approx(20.0)
    base = {"id": "x", "variant": "exact", "level": "fast", "kind": "axial", "invalid": None, "observable_clean": True,
            "class_gt": 0, "wall_s": 1.0, "cpu_s": 1.0, "stage_timing": {}, "hyp_errors": []}
    agg = bm.aggregate([{**base, **r}, {**base, **rb, "id": "y"}])
    assert agg["overall"]["false_accepted"] == 1 and agg["overall"]["recall_top1_clean"] == 0.5
    assert agg["by_class"]["fast/exact/class0"]["n_cases"] == 2
