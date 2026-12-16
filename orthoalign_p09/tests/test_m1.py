"""tests/test_m1.py — M1. TOUS les jeux de données ci-dessous sont des FIXTURES (tests/fixture_syn.py),
jamais le dataset SYN réel ; les IoU mesurées ici valident le code, pas des données réelles."""
import copy
import csv
import json
import math
import shutil
import sys
from pathlib import Path

import numpy as np
import pytest
import yaml
from PIL import Image

REPO = Path(__file__).resolve().parents[1]
for p in (REPO, REPO / "tools", REPO / "tests"):
    sys.path.insert(0, str(p))

import fixture_syn as fx  # noqa: E402
import migrate_syn as mig  # noqa: E402
import verify_syn as ver  # noqa: E402
from geometry import project as gp  # noqa: E402

ALL_INJECT = ("duplicate", "leak", "conflict", "missing_mask", "swap_order", "bad_matrix", "bad_mount", "unresolved")


# ---------------------------------------------------------------------------------- helpers
def make_root(tmp: Path, name="root", **kw) -> Path:
    root = fx.make_repo_root(tmp / name)
    fx.make_raw_dataset(root, "SYN", **kw)
    return root


def read_jsonl(p: Path):
    return [json.loads(l) for l in p.read_text().splitlines() if l.strip()]


@pytest.fixture(scope="module")
def base(tmp_path_factory):
    root = make_root(tmp_path_factory.mktemp("base"))
    res = mig.migrate(root, log=lambda *_: None)
    return root, res


@pytest.fixture(scope="module")
def verified(tmp_path_factory):
    root = make_root(tmp_path_factory.mktemp("ver"), n_train=2, n_val=1, n_test=6)
    mig.migrate(root, log=lambda *_: None)
    summary = ver.run(root, log=lambda *_: None)
    return root, summary


# ============================================================ 1. migration : refus de la source
def test_refuse_yolo_only(tmp_path):
    root = make_root(tmp_path)
    (root / "data/SYN/source/manifest.jsonl").unlink()
    with pytest.raises(mig.SourceRefused, match="YOLO"):
        mig.migrate(root)


def test_refuse_missing_four_ids_and_converted(tmp_path):
    root = make_root(tmp_path)
    ds = root / "data/SYN/source/dataset.yaml"
    d = yaml.safe_load(ds.read_text())
    d["names"] = {0: "a", 1: "b", 2: "c"}
    ds.write_text(yaml.safe_dump(d))
    with pytest.raises(mig.SourceRefused):
        mig.migrate(root)
    d["names"] = {0: "a", 1: "b", 2: "c", 3: "d"}
    d["schema"] = "SYN_CLEAN_v3"
    ds.write_text(yaml.safe_dump(d))
    with pytest.raises(mig.SourceRefused, match="déjà converti"):
        mig.migrate(root)


def test_refuse_already_converted_clean_as_source(base):
    root, _ = base
    with pytest.raises(mig.SourceRefused):
        mig.migrate(root, src_rel="data/SYN/clean", out_rel="data/SYN/clean2")


def test_source_absent_exit_code(tmp_path):
    root = fx.make_repo_root(tmp_path / "r")
    assert mig.main(["--root", str(root)]) == mig.EXIT_ABSENT
    assert ver.main(["--root", str(root)]) == ver.EXIT_ABSENT


def test_output_cannot_overlap_source(tmp_path):
    root = make_root(tmp_path)
    with pytest.raises(mig.SourceRefused):
        mig.migrate(root, out_rel="data/SYN/source/clean")


# ================================================== 2. migration : structure et correspondances
def test_structure_per_scenario(base):
    root, res = base
    clean = root / "data/SYN/clean"
    rows = read_jsonl(clean / "manifest.jsonl")
    by = {}
    for r in rows:
        by.setdefault(r["stem"], []).append(r)
    assert res["kept"] == len(by) > 0
    for stem, rs in by.items():
        assert sorted(r["vue"] for r in rs) == ["side", "top"], stem          # exactement Top + Side
        assert len({r["split"] for r in rs}) == 1                              # split commun
        for r in rs:
            assert (root / r["image"]).is_file() and r["image"].endswith(f"{stem}_{r['vue']}.jpg")
            assert (root / r["label"]).is_file()
            assert set(r["masks"]) == {"T01", "T02"} and all((root / m).is_file() for m in r["masks"].values())
    for split in ("train", "val", "test"):
        n_scn = len({r["stem"] for r in rows if r["split"] == split})
        assert len(list((clean / "images" / split).glob("*.jpg"))) == 2 * n_scn
        assert len(list((clean / "labels" / split).glob("*.txt"))) == 2 * n_scn   # deux TXT par scénario
        assert len(list((clean / "masques" / split).glob("*.png"))) == 4 * n_scn  # quatre PNG par scénario


def test_no_class_outside_0_2_and_mapping_once(base):
    root, _ = base
    clean = root / "data/SYN/clean"
    rows = read_jsonl(clean / "manifest.jsonl")
    src_rows = {(r["id"], r["vue"]): r for r in read_jsonl(root / "data/SYN/source/manifest.jsonl")}
    for r in rows:
        assert all(c in (0, 1, 2) for c in r["classes"])
        raw = r["raw_classes"]
        assert r["classes"] == [{0: 0, 1: 1, 3: 2}[c] for c in raw]            # 3->2 une seule fois
        lab = [l.split() for l in (root / r["label"]).read_text().splitlines()]
        assert [int(t[0]) for t in lab] == r["classes"]                        # première colonne TXT
        src_lab = [l.split() for l in (root / "data/SYN/source/labels" / r["split"] /
                                       (Path(r["raw_image"]).stem + ".txt")).read_text().splitlines()]
        order = [1, 0] if r["label_reordered"] else [0, 1]
        for k, t in enumerate(lab):
            assert t[1:] == src_lab[order[k]][1:]                              # coordonnées intactes
        # matrices, ID, split, K inchangés
        s = src_rows[(r["id"], r["vue"])]
        for f in ("K", "camera_vers_monde", "objets_vers_monde", "montages", "split", "taille_px"):
            assert r[f] == s[f]
    assert any(r["classes"] == [0, 1] for r in rows)       # couples mixtes survivants
    assert any(r["classes"] == [2, 0] for r in rows) and any(r["classes"] == [1, 2] for r in rows)


def test_old_id2_scenario_excluded_in_both_views(base):
    root, res = base
    excluded = read_jsonl(root / "data/SYN/clean/_meta/excluded.jsonl")
    assert len(excluded) == 1 and excluded[0]["reason"] == "EXCLUDED_OLD_ID2" and excluded[0]["n_rows"] == 2
    sid = excluded[0]["id"]
    rows = read_jsonl(root / "data/SYN/clean/manifest.jsonl")
    assert all(r["id"] != sid for r in rows)
    assert not any(sid in p.name for p in (root / "data/SYN/clean").rglob("*") if p.is_file() and "_meta" not in p.parts)
    assert res["excluded_old_id2"] == 1


def test_two_migrations_identical_and_source_untouched(tmp_path):
    r1 = make_root(tmp_path, "a")
    r2 = tmp_path / "b"
    shutil.copytree(r1, r2)
    before = mig.tree_hash(r1 / "data/SYN/source")
    a = mig.migrate(r1, log=lambda *_: None)
    b = mig.migrate(r2, log=lambda *_: None)
    assert a["status"] == b["status"] == "MIGRATED" and a["fingerprint"] == b["fingerprint"]
    assert mig.tree_hash(r1 / "data/SYN/clean") == mig.tree_hash(r2 / "data/SYN/clean")   # octet à octet
    assert mig.tree_hash(r1 / "data/SYN/source") == before                                  # source intacte
    # idempotence : relancer ne réécrit rien
    t0 = mig.tree_hash(r1 / "data/SYN/clean")
    assert mig.migrate(r1, log=lambda *_: None)["status"] == "UNCHANGED"
    assert mig.tree_hash(r1 / "data/SYN/clean") == t0


def test_existing_clean_other_params_requires_replace(tmp_path):
    root = make_root(tmp_path)
    mig.migrate(root, log=lambda *_: None)
    with pytest.raises(FileExistsError):
        mig.migrate(root, conflict_px=5, log=lambda *_: None)
    res = mig.migrate(root, conflict_px=5, replace=True, log=lambda *_: None)
    assert res["status"] == "MIGRATED"
    assert any(p.name.startswith("clean.prev-") for p in (root / "data/SYN").iterdir())   # ancien conservé


def test_tampered_clean_not_silently_reused(tmp_path):
    root = make_root(tmp_path)
    mig.migrate(root, log=lambda *_: None)
    p = next((root / "data/SYN/clean/labels").rglob("*.txt"))
    p.write_text(p.read_text() + "\n0 0.5 0.5 0.1 0.1\n")
    with pytest.raises(FileExistsError, match="altéré"):
        mig.migrate(root, log=lambda *_: None)


# ================================================================ 3. quarantaine et anomalies
@pytest.fixture(scope="module")
def anomalous(tmp_path_factory):
    root = make_root(tmp_path_factory.mktemp("anom"), n_train=3, n_val=1, n_test=3, inject=ALL_INJECT)
    res = mig.migrate(root, log=lambda *_: None)
    q = read_jsonl(root / "data/SYN/clean/_meta/quarantine.jsonl")
    return root, res, q


def _reasons(q):
    out = {}
    for rec in q:
        for r in rec["reasons"]:
            out.setdefault(r, []).append(rec["id"])
    return out


def test_quarantine_reasons_all_detected(anomalous):
    root, res, q = anomalous
    r = _reasons(q)
    for expected in ("DUPLICATE", "LEAK_ACROSS_SPLITS", "MASK_CONFLICT", "MASK_MISSING", "BAD_MATRIX",
                     "MOUNT_NOT_ALLOWED", "OVERLAP_UNRESOLVED"):
        assert expected in r, expected
    assert len(r["LEAK_ACROSS_SPLITS"]) == 2          # les deux membres de la fuite sont mis en quarantaine
    assert len(r["DUPLICATE"]) == 1                    # le premier exemplaire est conservé
    rep = json.loads((root / "data/SYN/clean/_meta/migration_report.json").read_text())
    assert rep["quarantine_reasons_all"]["MASK_CONFLICT"] >= 1 and rep["counts"]["quarantined"] == len(q)
    # comptes cohérents : tout scénario du manifeste est gardé, en quarantaine ou exclu
    assert rep["counts"]["scenarios_in_manifest"] == rep["counts"]["kept"] + rep["counts"]["quarantined"] + \
        rep["counts"]["excluded_old_id2"]
    prov = json.loads((root / "data/SYN/clean/_meta/provenance.json").read_text())   # SHA256 consignés
    assert prov["output_sha256"] and all(len(h) == 64 for h in prov["output_sha256"].values())


def test_quarantined_not_in_clean_and_swap_reordered(anomalous):
    root, res, q = anomalous
    qids = {rec["id"] for rec in q}
    rows = read_jsonl(root / "data/SYN/clean/manifest.jsonl")
    assert not (qids & {r["id"] for r in rows})
    assert any(r["label_reordered"] for r in rows)    # lignes inversées -> remises en ordre T01,T02 par recouvrement
    for r in rows:
        assert all(c in (0, 1, 2) for c in r["classes"])


def test_seg_labels_ordering(tmp_path):
    root = make_root(tmp_path, seg_labels=True, n_train=2, n_val=1, n_test=2, inject=("swap_order",))
    res = mig.migrate(root, log=lambda *_: None)
    rows = read_jsonl(root / "data/SYN/clean/manifest.jsonl")
    assert res["kept"] >= 5 and any(r["label_reordered"] for r in rows)
    assert all(len(l.split()) > 5 for r in rows for l in (root / r["label"]).read_text().splitlines())


# ====================================================================== 4. géométrie : projection
def _cam(rot_deg=(0, 0, 0), t=(0.0, 0.0, 0.0)):
    T = gp.rpy_to_T(*(math.radians(a) for a in rot_deg), t=t)
    return T


K_TEST = np.array([[453.6, 0, 320.0], [0, 453.5, 180.0], [0, 0, 1]])


@pytest.mark.parametrize("pose", [_cam(), _cam((10, -20, 35), (0.05, -0.1, 0.2)), _cam((180, 0, 0), (-0.3, 0, 0.35))])
def test_projection_analytic_below_0p01px(pose):
    import cv2
    pts_C = np.array([[0.0, 0.0, 0.5], [0.1, -0.05, 0.5], [-0.12, 0.07, 0.35], [0.02, 0.03, 0.9]])
    pts_B = (pose @ np.c_[pts_C, np.ones(4)].T).T[:, :3]            # points connus : on les place via la pose
    uv, z = gp.project_points(K_TEST, pose, pts_B)
    exp = np.c_[K_TEST[0, 0] * pts_C[:, 0] / pts_C[:, 2] + K_TEST[0, 2],
                K_TEST[1, 1] * pts_C[:, 1] / pts_C[:, 2] + K_TEST[1, 2]]   # formule analytique directe
    assert np.max(np.abs(uv - exp)) < 0.01 and np.allclose(z, pts_C[:, 2])
    inv = gp.inv_T(pose)
    rvec, _ = cv2.Rodrigues(inv[:3, :3])
    cv_uv, _ = cv2.projectPoints(pts_B.reshape(-1, 1, 3), rvec, inv[:3, 3], K_TEST, None)   # référence indépendante
    assert np.max(np.abs(uv - cv_uv.reshape(-1, 2))) < 0.01


def test_project_behind_camera_is_nan():
    uv, z = gp.project_points(K_TEST, np.eye(4), [[0, 0, -1.0]])
    assert np.isnan(uv).all() and z[0] < 0


def _quad(z, half=0.05, cx=0.0, cy=0.0):
    V = np.array([[cx - half, cy - half, z], [cx + half, cy - half, z], [cx + half, cy + half, z], [cx - half, cy + half, z]])
    return V, np.array([[0, 1, 2], [0, 2, 3]])


def _view():
    return {"v": {"K": K_TEST, "size_px": [640, 360], "B_T_C": np.eye(4)}}


def test_render_fronto_parallel_plane_exact_depth_and_extent():
    V, F = _quad(0.5, 0.05)
    r = gp.render_scene(_view(), [{"instance_id": 1, "role": "a", "vertices": V, "faces": F, "B_T_obj": np.eye(4)}])["v"]
    sil = r["silhouettes"][1]
    u0, u1 = K_TEST[0, 0] * -0.05 / 0.5 + 320, K_TEST[0, 0] * 0.05 / 0.5 + 320
    v0, v1 = K_TEST[1, 1] * -0.05 / 0.5 + 180, K_TEST[1, 1] * 0.05 / 0.5 + 180
    nx = len([i for i in range(640) if u0 <= i + 0.5 <= u1])
    ny = len([j for j in range(360) if v0 <= j + 0.5 <= v1])
    assert sil.sum() == nx * ny
    assert np.allclose(r["depth_m"][sil], 0.5, atol=1e-6)
    assert np.isinf(r["depth_m"][~sil]).all() and (r["id_map"][~sil] == 0).all()


def test_render_tilted_plane_perspective_correct_depth():
    # plan Z = 0.5 + 0.2 X (coordonnées caméra) ; sur le rayon (a,b) : Z = 0.5 / (1 - 0.2 a)
    V = np.array([[-0.08, -0.06, 0.5 - 0.016], [0.08, -0.06, 0.5 + 0.016], [0.08, 0.06, 0.5 + 0.016], [-0.08, 0.06, 0.5 - 0.016]])
    F = np.array([[0, 1, 2], [0, 2, 3]])
    r = gp.render_scene(_view(), [{"instance_id": 3, "role": "p", "vertices": V, "faces": F, "B_T_obj": np.eye(4)}])["v"]
    jj, ii = np.nonzero(r["silhouettes"][3])
    a = (ii + 0.5 - 320.0) / K_TEST[0, 0]
    expected = 0.5 / (1 - 0.2 * a)
    assert len(ii) > 1000 and np.max(np.abs(r["depth_m"][jj, ii] - expected)) < 1e-5


def test_occlusion_nearest_wins_independent_of_instance_order():
    far = _quad(0.60, 0.06)
    near = _quad(0.40, 0.03, cx=0.02)
    inst = lambda i, q, role: {"instance_id": i, "role": role, "vertices": q[0], "faces": q[1], "B_T_obj": np.eye(4)}
    a = gp.render_scene(_view(), [inst(1, far, "far"), inst(2, near, "near")])["v"]
    b = gp.render_scene(_view(), [inst(2, near, "near"), inst(1, far, "far")])["v"]
    assert np.array_equal(a["id_map"], b["id_map"])
    # centre de la zone de recouvrement : le plus proche est visible, profondeur 0.40
    u = int(K_TEST[0, 0] * 0.02 / 0.4 + 320)
    assert a["id_map"][180, u] == 2 and abs(a["depth_m"][180, u] - 0.40) < 1e-6
    assert a["silhouettes"][1].sum() < gp.render_scene(_view(), [inst(1, far, "far")])["v"]["silhouettes"][1].sum()
    assert not (a["silhouettes"][1] & a["silhouettes"][2]).any()          # silhouettes visibles disjointes


def test_near_plane_clipping_and_behind():
    V = np.array([[-0.1, -0.1, -0.5], [0.1, -0.1, 0.5], [0.0, 0.1, 0.5]])  # traverse le plan proche
    F = np.array([[0, 1, 2]])
    r = gp.render_scene(_view(), [{"instance_id": 1, "role": "t", "vertices": V, "faces": F, "B_T_obj": np.eye(4)}])["v"]
    assert r["silhouettes"][1].sum() > 0 and np.all(r["depth_m"][r["silhouettes"][1]] >= gp.NEAR_DEFAULT_M - 1e-9)
    Vb = V.copy()
    Vb[:, 2] = -1.0
    r = gp.render_scene(_view(), [{"instance_id": 1, "role": "t", "vertices": Vb, "faces": F, "B_T_obj": np.eye(4)}])["v"]
    assert r["silhouettes"][1].sum() == 0


def test_pixel_center_convention_half_pixel():
    V, F = _quad(0.5, 0.05)
    inst = [{"instance_id": 1, "role": "a", "vertices": V, "faces": F, "B_T_obj": np.eye(4)}]
    c = gp.render_scene(_view(), inst, convention="corner")["v"]["silhouettes"][1]
    o = gp.render_scene(_view(), inst, convention="opencv")["v"]["silhouettes"][1]
    ys, xs = np.nonzero(c)
    yo, xo = np.nonzero(o)
    assert (xo.min() - xs.min()) in (0, 1) and (xo.max() - xs.max()) in (0, 1) and not np.array_equal(c, o)


def test_duplicate_or_zero_instance_ids_rejected():
    V, F = _quad(0.5)
    i = {"instance_id": 1, "role": "a", "vertices": V, "faces": F, "B_T_obj": np.eye(4)}
    with pytest.raises(gp.GeometryError):
        gp.render_scene(_view(), [i, dict(i)])
    with pytest.raises(gp.GeometryError):
        gp.render_scene(_view(), [dict(i, instance_id=0)])


# ================================================================ 5. unités, repères, montages
def test_units_converted_once_and_matrices_validated():
    d = {"X_mm": 12.0, "roll_deg": 180.0, "nested": {"y_mm": [1.0, 2.0]}}
    c = gp.convert_suffixed_units(d)
    assert c["X_m"] == pytest.approx(0.012) and c["roll_rad"] == pytest.approx(math.pi)
    assert c["nested"]["y_m"] == pytest.approx([0.001, 0.002])
    with pytest.raises(gp.GeometryError, match="double conversion"):
        gp.convert_suffixed_units(c)
    T = np.eye(4)
    T[:3, 3] = [100, 0, 0]
    assert gp.metres(T)[0, 3] == pytest.approx(0.1)                       # ×0.001 une fois
    bad = np.eye(4)
    bad[0, 0] = -1                                                        # det = -1 (miroir)
    with pytest.raises(gp.GeometryError, match="det"):
        gp.as_T(bad)
    bad = np.eye(4)
    bad[3] = [0, 0, 0.5, 1]
    with pytest.raises(gp.GeometryError, match="dernière ligne"):
        gp.as_T(bad)
    bad = np.eye(4)
    bad[0, 3] = float("nan")
    with pytest.raises(gp.GeometryError):
        gp.as_T(bad)


def test_rpy_convention_roundtrip():
    r, p, y = 0.1, -0.2, 0.3
    T = gp.rpy_to_T(r, p, y)
    assert np.allclose(T[:3, :3], gp.rz(y)[:3, :3] @ gp.ry(p)[:3, :3] @ gp.rx(r)[:3, :3])
    assert np.allclose(gp.T_to_rpy(T), (r, p, y))


def test_config_constants_consistent(tmp_path):
    cfg = ver.Cfg(REPO)
    assert ver.consistency_checks(cfg) == []                               # B_T_W, home P/F1/F2, golden, M2
    # B choisi au centre de P09 : B_T_W @ W_T_P_home == CAD_B_T_P_home
    assert np.allclose(cfg.B_T_W @ np.array(cfg.mounts["W_T_P_home_generator"]), cfg.frames["CAD_B_T_P_home"], atol=1e-8)


@pytest.mark.parametrize("r1", [0.0, 180.0])
@pytest.mark.parametrize("r2", [0.0, 180.0])
def test_four_mounts_jaws_have_no_mount_rotation(tmp_path_factory, r1, r2):
    """Les 4 montages (r1,r2) ∈ {0,180}² : les repères de pince restent identiques, les os pas (assymétriques)."""
    G1 = gp.rpy_to_T(0.01, -0.02, 0.03, t=(-0.32, 0.0, 0.0))             # repère de pince gauche (fixe)
    P = gp.rpy_to_T(0.02, 0.01, -0.03, t=(-0.15, 0.004, -0.003))
    F1 = G1 @ gp.rx(math.radians(r1))
    F2 = P @ gp.tx(0.002) @ gp.rx(math.radians(r2))
    jaws = gp.jaw_poses(F1, F2, r1, r2)
    assert np.allclose(jaws["jaw_left"], G1, atol=1e-12) and np.allclose(jaws["P"], P, atol=1e-12)
    if r1 == 180.0:   # sensibilité du test : appliquer le montage à la pince change la pose
        assert not np.allclose(F1, G1)
    # rendu avec les maillages fixture : silhouettes de pince identiques quel que soit le montage
    root = fx.make_repo_root(tmp_path_factory.mktemp(f"m{int(r1)}{int(r2)}"))
    cfg = ver.Cfg(root)
    bones = cfg.bones(0, 0)
    occ = cfg.occluders()
    cam = np.array(cfg.frames["design_B_T_Ct_cv"], float)
    v = {"top": {"K": [[453.6, 0, 320], [0, 453.5, 180], [0, 0, 1]], "size_px": [640, 360], "B_T_C": cam}}
    G1 = gp.rpy_to_T(0, 0, 0, t=(-0.32721, 0, 0))
    P = gp.rpy_to_T(0, 0, 0, t=(-0.152, 0, 0))
    F1, F2 = G1 @ gp.rx(math.radians(r1)), P @ gp.tx(0.002) @ gp.rx(math.radians(r2))
    ids = {"T01": 1, "T02": 2}
    res = gp.render_scene(v, gp.scene_instances(F1, F2, r1, r2, bones, occ, ids))["top"]
    ref_f1 = gp.scene_instances(G1, P @ gp.tx(0.002), 0.0, 0.0, bones, occ, ids)
    ref = gp.render_scene(v, ref_f1)["top"]
    for name in occ:
        i = next(x["instance_id"] for x in gp.scene_instances(F1, F2, r1, r2, bones, occ, ids) if x["role"] == name)
        j = next(x["instance_id"] for x in ref_f1 if x["role"] == name)
        full_sil = gp.render_scene(v, [x for x in gp.scene_instances(F1, F2, r1, r2, bones, occ, ids) if x["role"] == name])["top"]["id_map"] == i
        full_ref = gp.render_scene(v, [x for x in ref_f1 if x["role"] == name])["top"]["id_map"] == j
        assert np.array_equal(full_sil, full_ref), f"pince {name} dépend du montage ({r1},{r2})"


def test_world_vertices_to_P_rule():
    Wp = np.array(yaml.safe_load((REPO / "config/mounts.yaml").read_text())["W_T_P_home_generator"])
    v_mm = np.array([[92.718259, 0.0, 166.0], [100.0, 5.0, 170.0]])
    out = gp.world_vertices_to_P(v_mm, Wp)
    assert np.allclose(out[0], 0.0, atol=1e-9)                            # origine de P au repos
    assert np.allclose(out[1], [0.100 - 0.092718259, 0.005, 0.004], atol=1e-9)  # mm->m une seule fois


# ================================================ 6. vérification : audit, runs, erreurs détectées
def test_runs_published_valid_and_gt_separated(verified):
    root, s = verified
    assert s["contract_errors"] == [] and s["consistency_issues"] == [] and s["n_scenarios"] == 6
    for stem in {r["stem"] for r in read_jsonl(root / "data/SYN/clean/manifest.jsonl") if r["split"] == "test"}:
        pair = json.loads((root / "runs" / stem / "pair.json").read_text())
        obs = json.loads((root / "runs" / stem / "observations.json").read_text())
        gt = json.loads((root / "reports/M1/gt" / f"{stem}.json").read_text())
        assert pair["source"] == "SYN" and pair["pixel_domain"] == "undistorted" and pair["clock"]["type"] == "SIMULATED"
        assert pair["views"]["Top"]["timestamp_ns"] == pair["views"]["Side"]["timestamp_ns"]
        assert all(v["D"] == [0.0] * 5 for v in pair["views"].values())
        assert obs["source"] == "GT" and obs["model_id"]
        for vn in ("Top", "Side"):
            insts = obs["views"][vn]["instances"]
            assert len(insts) == 2 and {i["class_id"] for i in insts} <= {0, 1, 2}
            assert {"T01", "T02"}.isdisjoint(json.dumps(obs))             # pas de rôle mécanique dans les observations
            assert sorted(i["instance_id"] for i in insts) == [1, 2]
            assert sorted(gt["instance_id_by_role"][vn].values()) == [1, 2]
        assert {"B_T_F1", "B_T_F2", "B_T_P"} <= set(gt) and "B_T_F1" not in obs and "B_T_F1" not in pair
    ts = [json.loads((root / "runs" / st / "pair.json").read_text())["views"]["Top"]["timestamp_ns"]
          for st in sorted(p.name for p in (root / "runs").iterdir())]
    assert ts == sorted(ts) and len(set(ts)) == len(ts)                   # horloge simulée strictement monotone


def test_iou_median_target_on_fixture_and_csv(verified):
    root, s = verified
    for key, t in s["targets_median_iou_ge_0p98"].items():
        assert t["median_iou"] is not None and t["median_iou"] >= 0.98 and t["target_met"], key
    assert s["cases_below_0p95"] == [] and s["status_counts"].get("PASS", 0) == 24
    with open(root / "reports/M1/iou_by_role_view.csv") as f:
        rows = list(csv.DictReader(f))
    assert {(r["view"], r["role"]) for r in rows} == {("Top", "T01"), ("Top", "T02"), ("Side", "T01"), ("Side", "T02")}
    assert (root / "reports/M1/overlays").is_dir() and len(list((root / "reports/M1/overlays").glob("*.png"))) == 12
    assert (root / "reports/M1/by_class.csv").is_file() and (root / "reports/M1/rejections.csv").is_file()


def test_runs_not_silently_reused(verified):
    root, _ = verified
    ver.run(root)                                                          # identique -> inchangé, accepté
    stem = sorted(p.name for p in (root / "runs").iterdir())[0]
    p = root / "runs" / stem / "pair.json"
    d = json.loads(p.read_text())
    d["status"] = "STALE"
    p.write_text(ver.canon_json(d))
    with pytest.raises(FileExistsError):
        ver.run(root)
    ver.run(root, overwrite=True)
    assert json.loads(p.read_text())["status"] != "STALE"


def _first_test_scn(root):
    cfg = ver.Cfg(root)
    rows = read_jsonl(root / "data/SYN/clean/manifest.jsonl")
    stem = next(r["stem"] for r in rows if r["split"] == "test")
    return cfg, {r["vue"]: copy.deepcopy(r) for r in rows if r["stem"] == stem}


def test_axis_inversion_detected(verified):
    root, _ = verified
    cfg, rows = _first_test_scn(root)
    good = ver.audit_scenario(cfg, ver.Scenario(cfg, copy.deepcopy(rows)))
    assert all(r["status"] == "PASS" for r in good)
    flip = np.diag([1.0, -1.0, -1.0, 1.0])
    for v in rows:                                                         # conversion caméra Blender->CV appliquée en trop
        rows[v]["camera_vers_monde"] = (np.array(rows[v]["camera_vers_monde"]) @ flip).tolist()
    bad = ver.audit_scenario(cfg, ver.Scenario(cfg, rows))
    assert all(r["status"] == "FAIL" and r["iou"] < 0.5 for r in bad)
    assert all("AXIS_INVERSION" in r["diagnosis"] for r in bad)


def test_scale_x1000_detected(verified):
    root, _ = verified
    cfg, rows = _first_test_scn(root)
    for v in rows:
        for k in ("T01", "T02"):
            T = np.array(rows[v]["objets_vers_monde"][k])
            T[:3, 3] *= 1000.0                                             # erreur ×1000
            rows[v]["objets_vers_monde"][k] = T.tolist()
    bad = ver.audit_scenario(cfg, ver.Scenario(cfg, rows))
    assert all(r["status"] == "FAIL" for r in bad)
    assert all("x1000" in r["diagnosis"] for r in bad)
    # double conversion (×0.001 en trop)
    cfg, rows = _first_test_scn(root)
    F1 = gp.frag_B_T_F(cfg.B_T_W, rows["top"]["objets_vers_monde"]["T01"])
    tiny = F1.copy()
    tiny[:3, 3] *= 1e-6
    assert any("double conversion" in m for m in ver.scale_diagnosis({"B_T_F1": tiny, "B_T_F2": tiny}))
    assert ver.scale_diagnosis({"B_T_F1": F1, "B_T_F2": F1}) == []


def test_role_swap_detected(verified):
    root, _ = verified
    cfg, rows = _first_test_scn(root)
    for v in rows:
        o = rows[v]["objets_vers_monde"]
        o["T01"], o["T02"] = o["T02"], o["T01"]
    bad = ver.audit_scenario(cfg, ver.Scenario(cfg, rows))
    assert any("ROLE_SWAP" in r["diagnosis"] for r in bad)


def test_half_pixel_shift_reported(tmp_path):
    root = make_root(tmp_path, n_train=1, n_val=1, n_test=3, half_pixel_masks=True)
    mig.migrate(root, log=lambda *_: None)
    ver.run(root)
    with open(root / "reports/M1/iou_by_role_view.csv") as f:
        rows = list(csv.DictReader(f))
    assert all(r["best_pixel_convention"] == "opencv" for r in rows)       # masques échantillonnés aux entiers
    # contre-exemple : fixture standard -> 'corner'


def test_missing_mask_reported_not_fabricated(tmp_path):
    root = make_root(tmp_path, n_train=1, n_val=1, n_test=2)
    mig.migrate(root, log=lambda *_: None)
    victim = next((root / "data/SYN/clean/masques/test").glob("*_top_T02.png"))
    victim.unlink()
    with pytest.raises(ValueError, match="masque absent ou vide"):
        # observations GT impossibles sans masque -> la publication de ce scénario échoue explicitement
        ver.run(root)
    cfg = ver.Cfg(root)
    rows = read_jsonl(root / "data/SYN/clean/manifest.jsonl")
    stem = victim.name.split("_top_")[0]
    scn = ver.Scenario(cfg, {r["vue"]: r for r in rows if r["stem"] == stem})
    recs = ver.audit_scenario(cfg, scn)
    miss = [r for r in recs if r["status"] == "MASK_MISSING"]
    assert len(miss) == 1 and miss[0]["iou"] is None and miss[0]["view"] == "Top" and miss[0]["role"] == "T02"


def test_missing_meshes_pending_not_fabricated(tmp_path):
    root = make_root(tmp_path, n_train=1, n_val=1, n_test=2)
    shutil.rmtree(root / "assets/bones")
    mig.migrate(root, log=lambda *_: None)
    s = ver.run(root)
    assert set(s["status_counts"]) == {"PENDING_MESHES"} and s["missing_meshes"]
    with open(root / "reports/M1/iou_cases.csv") as f:
        assert all(r["iou"] == "" for r in csv.DictReader(f))              # aucune IoU inventée
    assert (root / "runs").is_dir() and any((root / "runs").rglob("pair.json"))  # le contrat GT reste publiable


# ============================================================================ 7. schémas
def test_schema_examples_valid_and_invalid():
    from jsonschema import Draft202012Validator
    ex = REPO / "schemas/examples"
    seen = {"valid": 0, "invalid": 0}
    for name in ("pair", "observations"):
        sch = json.loads((REPO / f"schemas/{name}.schema.json").read_text())
        Draft202012Validator.check_schema(sch)
        v = Draft202012Validator(sch)
        for p in sorted(ex.glob(f"{name}.valid*.json")):
            assert not list(v.iter_errors(json.loads(p.read_text()))), p.name
            seen["valid"] += 1
        for p in sorted(ex.glob(f"{name}.invalid*.json")):
            assert list(v.iter_errors(json.loads(p.read_text()))), p.name
            seen["invalid"] += 1
    assert seen["valid"] >= 2 and seen["invalid"] >= 8


# ============================================================================ 8. kit v3
def test_kit_v3_copy_original_untouched(tmp_path):
    root = tmp_path / "r"
    kit = root / "vendor/m3t-kit"
    (kit / "meshes").mkdir(parents=True)
    (kit / "cache").mkdir()
    (kit / "benchmark.py").write_text("CLASSES = {0: 'a', 1: 'b', 2: 'c', 3: 'd'}\nx = 1\n")
    (kit / "replay.cpp").write_text("// replay\n")
    (kit / "cache" / "idx.npz").write_bytes(b"old-index")
    before = mig.tree_hash(kit)
    info = mig.make_kit_v3(root, "vendor/m3t-kit", log=lambda *_: None)
    assert mig.tree_hash(kit) == before                                    # original jamais modifié
    v3 = root / "vendor/m3t-kit.v3"
    assert v3.is_dir() and not (v3 / "cache/idx.npz").exists() and (v3 / "V3_MIGRATION.json").is_file()
    assert info["status"] == "REQUIRES_REVIEW" and info["class_table_candidates"]
    with pytest.raises(FileExistsError):
        mig.make_kit_v3(root, "vendor/m3t-kit", log=lambda *_: None)
    assert mig.make_kit_v3(root, "vendor/absent", log=lambda *_: None)["status"] == "PENDING_KIT_ABSENT"
