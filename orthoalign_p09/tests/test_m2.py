"""Tests M2. TOUTES les données images/horloges ci-dessous sont SYN (simulées, déterministes).
Aucun test ne prétend mesurer le banc ; les essais matériels sont listés en PENDING (skip explicite).

Lancer : python -m pytest tests/test_m2.py -v
"""
from __future__ import annotations

import copy
import json
import math
import subprocess
import sys
from pathlib import Path

import cv2
import jsonschema
import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from calibration import capture_lock as cl  # noqa: E402
from calibration import intrinsics as im  # noqa: E402
from calibration import rig_to_base as rb  # noqa: E402
from calibration import validate_rig as vr  # noqa: E402

VIEWS = rb.VIEWS
SCHEMA = rb.load_doc(ROOT / "schemas" / "pair.schema.json")
S = 1e9


# ----------------------------------------------------------------- fixtures SYN
@pytest.fixture(scope="session")
def sim():
    """Chaîne SYN complète, 1 seule fois (bruit 1,0 niveau de gris, 25+8 vues par caméra)."""
    ctx: dict = {}
    rep = vr.run_sim(seed=0, noise=1.0, n_fit=25, n_hold=8, outdir=None, remounts=3, ctx=ctx)
    return rep, ctx


@pytest.fixture(scope="session")
def truth_intr(sim):
    """Intrinsics EXACTES de la sim, pour isoler les tests d'extrinsèques."""
    _, c = sim
    return {v: rb.Intrinsics(v, f"SYN-{v}", vr.SIM_SIZE, c["cams"][v].K, c["cams"][v].D, "t", "SYN") for v in VIEWS}


def _rig_from(cams, intr, jig, tmp_path, name="rig.json"):
    imgs = vr.sim_jig_images(cams, jig, noise=1.0, seed=5)
    cal = rb.calibrate_extrinsics(imgs, intr, jig, source="SYN")
    p = tmp_path / name
    rb.dump_doc(p, rb.build_rig_doc(cal, intr, jig, "SYN"))
    return rb.load_rig(p), cal


# ------------------------------------------------------------------ 1. bases
def test_se3_validation():
    rb.validate_se3(np.eye(4))
    bad_det = np.diag([1, 1, -1, 1.0])
    with pytest.raises(rb.M2Error, match="det"):
        rb.validate_se3(bad_det)
    bad_row = np.eye(4); bad_row[3, 3] = 2
    with pytest.raises(rb.M2Error, match="dernière ligne"):
        rb.validate_se3(bad_row)
    nan = np.eye(4); nan[0, 3] = np.nan
    with pytest.raises(rb.M2Error):
        rb.validate_se3(nan)
    R = rb.rpy_to_R(0.1, -0.2, 0.3)
    Rz = np.array([[math.cos(.3), -math.sin(.3), 0], [math.sin(.3), math.cos(.3), 0], [0, 0, 1]])
    assert np.allclose(R, Rz @ rb.rpy_to_R(0.1, -0.2, 0.0))   # Rz(yaw) à gauche


def test_units_converted_once():
    d = rb.to_si({"a_mm": [10, 20], "b_deg": 180.0, "fw_ik_mm_deg": {"A": 12}, "c": 5})
    assert d["a_m"] == [0.01, 0.02] and math.isclose(d["b_rad"], math.pi)
    assert d["fw_ik_mm_deg"] == {"A": 12} and d["c"] == 5
    assert rb.to_si(d) == d                      # idempotent : plus aucune clé suffixée


def test_load_doc_handles_json_exponent(tmp_path):
    p = tmp_path / "x.yaml"; p.write_text('{"e": 1e-06}')
    assert rb.load_doc(p)["e"] == 1e-06           # PyYAML 1.1 lirait une chaîne


# ------------------------------------------------------------------ 2. jig
def test_jig_real_fields_null_forbid_calibration():
    with pytest.raises(rb.MissingMeasurement, match="real"):
        rb.load_jig()


def test_jig_nominal_geometry():
    jig = rb.load_jig(allow_nominal=True)
    assert not jig.as_built and jig.status == "DESIGN_NOMINAL"
    t, s = jig.faces["top"], jig.faces["side"]
    assert (t.cols, t.rows, s.cols, s.rows) == (7, 5, 6, 4)
    o = rb.board_object_points(t.cols, t.rows, t.pitch_m)
    assert np.allclose(o[0], [0.01, 0.01, 0]) and np.allclose(o[1], [0.02, 0.01, 0])  # i intérieur
    assert np.allclose(o[7], [0.01, 0.02, 0]) and o.shape == (35, 3)
    assert np.allclose(t.dot_local_m, (-0.003, -0.002)) and np.allclose(s.dot_local_m, (-0.008, -0.003))
    # normale visible : Top voit +Z_B, Side voit -Y_B (colonne w de J_T_face = direction opposée)
    assert jig.B_T_face("top")[2, 2] == -1 and jig.B_T_face("side")[1, 2] == 1


# --------------------------------------------------------- 3. détection / orientation
@pytest.mark.parametrize("rot", [None, "Top"])
def test_orientation_resolved_whatever_the_board_rotation(sim, truth_intr, rot):
    """Que la face soit posée normalement ou à 180 deg, le détrompage rend la pose PHYSIQUE exacte."""
    _, c = sim
    jig = c["jig"]
    imgs = vr.sim_jig_images(c["cams"], jig, noise=1.0, seed=7, rotate180=rot)
    face = jig.faces["top"]
    corners, info = rb.detect_face_corners(imgs["Top"], face)
    assert abs(info["dot_scores"][0] - info["dot_scores"][1]) > 0.25
    sol = rb.solve_face_pose(corners, face, truth_intr["Top"].K, truth_intr["Top"].D)
    C_T_face = rb.inv_se3(c["cams"]["Top"].B_T_C) @ jig.B_T_face("top")
    if rot == "Top":
        C_T_face = C_T_face @ rb.make_T(np.diag([-1.0, -1.0, 1.0]),
                                         [face.outer_squares[0] * face.pitch_m, face.outer_squares[1] * face.pitch_m, 0])
    d, a = rb.pose_delta(C_T_face, sol["C_T_face"])
    assert d * 1e3 < 0.5 and math.degrees(a) < 0.3 and sol["rms_px"] <= 0.5


def test_physically_rotated_face_rejected_by_design_gate(sim, truth_intr):
    """Face posée à 180 deg sur le gabarit : détection correcte mais pose fausse de ~210 mm/180 deg.
    La garde de cohérence avec la conception doit la REJETER (jamais un rig accepté)."""
    _, c = sim
    imgs = vr.sim_jig_images(c["cams"], c["jig"], noise=1.0, seed=13, rotate180="Top")
    with pytest.raises(rb.PoseRejected, match="cohérence"):
        rb.calibrate_extrinsics(imgs, truth_intr, c["jig"], source="SYN")
    cal = rb.calibrate_extrinsics(imgs, truth_intr, c["jig"], source="SYN", enforce_design_gate=False)
    assert not cal["design_consistency"]["ok"]


def test_mirrored_face_is_rejected(sim):
    _, c = sim
    jig = c["jig"]
    imgs = vr.sim_jig_images(c["cams"], jig, noise=1.0, seed=8, mirror="Top")
    with pytest.raises(rb.M2Error):
        rb.detect_face_corners(imgs["Top"], jig.faces["top"])


def test_swapped_cameras_rejected(sim, truth_intr):
    _, c = sim
    imgs = vr.sim_jig_images(c["cams"], c["jig"], noise=1.0, seed=9)
    swapped = {"Top": imgs["Side"], "Side": imgs["Top"]}
    with pytest.raises(rb.M2Error):
        rb.calibrate_extrinsics(swapped, truth_intr, c["jig"], source="SYN")


def test_uncertain_orientation_rejected(sim):
    """Point de détrompage effacé -> aucune orientation défendable -> rejet."""
    _, c = sim
    jig = c["jig"]
    f = jig.faces["top"]
    tex, H = vr.face_texture(f)
    tex_nodot, H2 = vr.make_texture(f.outer_squares, f.pitch_m, (-0.005, -0.004), (0, 0), f.paper_wh_m,
                                    dot_local=None)
    img = vr.render(c["cams"]["Top"], tex_nodot, H2, rb.inv_se3(c["cams"]["Top"].B_T_C) @ jig.B_T_face("top"),
                    noise=1.0, rng=np.random.default_rng(1))
    with pytest.raises(rb.OrientationUncertain):
        rb.detect_face_corners(img, f)


# ------------------------------------------------------------ 4. intrinsics
def test_intrinsics_recovered_and_residual_targets(sim):
    rep, c = sim
    for v in VIEWS:
        r = rep["intrinsics"][v]
        assert r["fit_rms_px"] <= 0.5 and r["holdout_rms_px"] <= 0.5
        assert r["K_fx_err_px"] < 0.01 * c["cams"][v].K[0, 0]
        assert r["checks"]["enough_fit_views"] and r["checks"]["has_holdout"]
        assert r["checks"]["edges_covered"]
        z = r["zones_holdout"]
        assert z["centre"]["n"] > 0 and z["bord"]["n"] > 0           # résidus par zone présents
        assert z["bord"]["rms_px"] <= 1.0


def test_intrinsics_cli_refuses_syn_on_canonical_path(tmp_path):
    rc = im.main(["--role", "Top", "--fit", "x*.png", "--holdout", "y*.png", "--cols", "9", "--rows", "6",
                  "--square-m", "0.02", "--camera-id", "SYN-Top", "--source", "SYN",
                  "--out", str(ROOT / "calibration" / "top.yaml")])
    assert rc == 2 and not (ROOT / "calibration" / "top.yaml").exists()


# ------------------------------------------------------------ 5. extrinsics
@pytest.mark.parametrize("noise", [0.0, 3.0])
def test_extrinsics_exact_and_noisy(sim, truth_intr, noise):
    _, c = sim
    imgs = vr.sim_jig_images(c["cams"], c["jig"], noise=noise, seed=11)
    cal = rb.calibrate_extrinsics(imgs, truth_intr, c["jig"], source="SYN")
    lim = (0.4, 0.05) if noise == 0 else (0.6, 0.08)    # mm, deg (budget de test SYN)
    for v in VIEWS:
        dt, da = rb.pose_delta(c["cams"][v].B_T_C, cal["views"][v]["B_T_C"])
        assert dt * 1e3 < lim[0] and math.degrees(da) < lim[1], (v, dt * 1e3, math.degrees(da))
        assert cal["views"][v]["reproj_rms_px"] <= 0.5
        assert not cal["views"][v]["ambiguous"]
    # contrôle inv(B_T_Cs) @ B_T_Ct vs vérité simulée
    truth = rb.inv_se3(c["cams"]["Side"].B_T_C) @ c["cams"]["Top"].B_T_C
    d, a = rb.pose_delta(truth, cal["Cs_T_Ct"])
    assert d * 1e3 < 0.6 and math.degrees(a) < 0.1


def test_wrong_pitch_caught_by_independent_validation(sim, truth_intr, tmp_path):
    """Pas imprimé 10,5 mm supposé 10 mm : la reprojection de la mire seule ne le voit PAS (ambiguïté
    d'échelle), la validation indépendante par platine le détecte."""
    _, c = sim
    imgs = vr.sim_jig_images(c["cams"], c["jig"], noise=1.0, seed=12, pitch_print=0.0105)
    cal = rb.calibrate_extrinsics(imgs, truth_intr, c["jig"], source="SYN")
    assert all(cal["views"][v]["reproj_rms_px"] <= 0.5 for v in VIEWS)       # invisible en reprojection
    p = tmp_path / "bad.json"; rb.dump_doc(p, rb.build_rig_doc(cal, truth_intr, c["jig"], "SYN"))
    val = vr.validate_staged(rb.load_rig(p), truth_intr, c["shots"], c["vface"], c["jig"])
    assert val["err3d_mm"]["all"]["p95_mm"] > 1.0 and not val["all_pass"]


def test_ambiguity_flag_and_stage_points_resolve_it(sim, truth_intr):
    """Solutions IPPE quasi indiscernables (bruit fort + vue quasi frontale) : drapeau ambigu,
    puis levée par points indépendants étagés dans B."""
    _, c = sim
    face, jig = c["vface"], c["jig"]
    K, D = truth_intr["Top"].K, truth_intr["Top"].D
    obj = rb.board_object_points(face.cols, face.rows, face.pitch_m)
    T = rb.make_T(rb.rpy_to_R(*np.radians([2.0, 1.0, 0.0])), [0.0, 0.0, 0.5])   # quasi frontal
    rv, tv = rb.T_to_rvec_tvec(T)
    uv = cv2.projectPoints(obj, rv, tv, K, D)[0].reshape(-1, 2)
    rng = np.random.default_rng(3)
    noisy = uv + rng.normal(0, 0.4, uv.shape)
    sol = rb.solve_face_pose(noisy, face, K, D)
    assert sol["ambiguous"] and sol["ambiguity_ratio"] < 1.5
    # points étagés (B = repère de la mire ici) : pas de points hors plan = vrai test non planaire
    stageB = np.array([[0.02, 0.02, 0.05], [0.05, 0.01, 0.08], [0.0, 0.04, 0.03], [0.06, 0.05, 0.1]])
    suv = cv2.projectPoints(stageB, rv, tv, K, D)[0].reshape(-1, 2)
    sol2 = rb.solve_face_pose(noisy, face, K, D, stage_B=stageB, stage_uv=suv, B_T_face=np.eye(4))
    assert sol2["chosen_by"] == "stage_points" and not sol2["ambiguous"]
    d, a = rb.pose_delta(T, sol2["C_T_face"])
    assert math.degrees(a) < 3.0


def test_validation_reports_and_targets(sim):
    rep, c = sim
    v = rep["validation"]
    assert v["n_points"] >= 800 and not v["rejected_shots"]
    for k in ("all", "in_mire", "out_of_mire", "center", "off_center"):
        assert k in v["err3d_mm"]
    assert v["err3d_mm"]["out_of_mire"]["n"] >= vr.MIN_BIN_POINTS and v["err3d_mm"]["off_center"]["n"] >= vr.MIN_BIN_POINTS
    assert all(r <= 0.5 for r in v["reproj_rms_px"].values())
    assert v["err3d_mm"]["all"]["p95_mm"] <= 1.0
    assert v["checks"]["volume_coverage_ge_0p8"] and v["all_pass"]


def test_repeatability_three_remounts(sim):
    rep, c = sim
    r = rep["repeatability"]
    assert r["n_sessions"] == 3 and r["pass"] and r["induced_3d_max_mm"] <= 1.0
    with pytest.raises(rb.M2Error, match="3 remontages"):
        vr.repeatability(c["rigs"][:2])


# ------------------------------------------- 6. rayons, rig, pair.json, fingerprint
def test_rays_use_calibrated_B_T_C_only(sim):
    _, c = sim
    rig = c["rigs"][0]
    X = np.array([[-0.25, 0.02, 0.03], [-0.33, -0.04, -0.02]])
    for v in VIEWS:
        T = rb.inv_se3(rig.B_T_C[v])
        pc = (T[:3, :3] @ X.T).T + T[:3, 3]
        uv = (rig.K[v] @ (pc / pc[:, 2:3]).T).T[:, :2]
        o, d = rb.pixel_ray_B(rig.K[v], uv=uv, B_T_C=rig.B_T_C[v])
        dist = np.linalg.norm(np.cross(X - o, d), axis=1)
        assert dist.max() < 1e-9
    # un B_T_C faux change le rayon : aucun signe codé en dur ne compense
    bad = rig.B_T_C["Top"].copy(); bad[:3, :3] = bad[:3, :3] @ np.diag([1, -1, -1])
    o, d = rb.pixel_ray_B(rig.K["Top"], uv=[[960.0, 540.0]], B_T_C=bad)
    o2, d2 = rb.pixel_ray_B(rig.K["Top"], uv=[[960.0, 540.0]], B_T_C=rig.B_T_C["Top"])
    assert not np.allclose(d, d2)


def test_design_axes_conventions():
    """Cohérence de conception (frames.yaml) : +x image = +X, haut = +Y (Top) / +Z (Side)."""
    des = rb.design_B_T_C()
    assert np.allclose(des["Top"][:3, 0], [1, 0, 0]) and np.allclose(des["Top"][:3, 1], [0, -1, 0])
    assert np.allclose(des["Side"][:3, 0], [1, 0, 0]) and np.allclose(des["Side"][:3, 1], [0, 0, -1])


def test_design_rig_forbids_real_use(tmp_path):
    p = tmp_path / "rig.json"
    rb.write_design_stub(p)
    with pytest.raises(rb.MissingMeasurement):
        rb.load_rig(p)
    assert rb.main(["calibrate", "--top-image", "a", "--side-image", "b", "--out", str(tmp_path / "o.json")]) == 2


def test_rig_fingerprint_tamper_detected(sim, tmp_path):
    _, c = sim
    d = json.loads(json.dumps(rb.build_rig_doc(c["cals"][0], c["intr"], c["jig"], "SYN"), default=lambda o: np.asarray(o).tolist()))
    d["cameras"]["Top"]["B_T_C"][0][3] += 0.001
    p = tmp_path / "t.json"; p.write_text(json.dumps(d))
    with pytest.raises(rb.M2Error, match="empreinte"):
        rb.load_rig(p)


def test_syn_rig_cannot_overwrite_canonical(sim, tmp_path):
    rc = rb.main(["calibrate", "--simulation", "--top-image", "x", "--side-image", "y",
                  "--top-intrinsics", "x", "--side-intrinsics", "y", "--out", str(ROOT / "calibration" / "rig.yaml")])
    assert rc == 2


def test_write_pair_syn_valid_and_guards(sim, tmp_path):
    _, c = sim
    rig = c["rigs"][0]
    frames = {v: vr.sim_jig_images(c["cams"], c["jig"], noise=1.0, seed=3)[v] for v in VIEWS}
    clock = {"kind": "simulated", "origin_ns": 0}
    ts = {"Top": 1_000_000_000, "Side": 1_020_000_000}
    kw = dict(runs_dir=tmp_path / "runs", repo_root=tmp_path, stable=True)
    p = rb.write_pair(rig, "SYN_run_a", frames, ts, source="SYN", clock=clock, **kw)
    doc = json.loads(p.read_text())
    rb.validate_pair_doc(doc)
    assert doc["calibration_fingerprint"] == rig.fingerprint and doc["status"] == "SYN"
    for v in VIEWS:                                  # D nul, K effectif, origine de crop conservée
        assert doc["views"][v]["D"] == [0, 0, 0, 0, 0] and doc["views"][v]["crop_origin_px"] == [0, 0]
    with pytest.raises(FileExistsError):             # jamais de réutilisation silencieuse
        rb.write_pair(rig, "SYN_run_a", frames, ts, source="SYN", clock=clock, **kw)
    with pytest.raises(rb.M2Error, match="horloge simulée"):
        rb.write_pair(rig, "SYN_run_b", frames, ts, source="SYN", **kw)
    with pytest.raises(rb.M2Error, match="SYN"):     # SYN -> réel interdit
        rb.write_pair(rig, "REAL_run", frames, ts, source="REAL", **kw)


def test_rectify_crop_origin_and_K(sim):
    _, c = sim
    cam = c["cams"]["Top"]
    img = np.full((1080, 1920), 100, np.uint8)
    out, K, D, org, roi = rb.rectify(img, cam.K, cam.D, crop=True)
    assert np.all(D == 0) and out.shape[1] == roi[2] and org == (roi[0], roi[1])
    assert np.isclose(K[0, 2] + org[0], rb.rectify(img, cam.K, cam.D)[1][0, 2])


# ------------------------------------------------------------ schéma pair.json
def _good_pair():
    return json.loads((ROOT / "schemas/examples/pair.valid.json").read_text())


def test_pair_schema_valid_example():
    rb.validate_pair_doc(_good_pair())


INVALID = {
    "pair.invalid_syn_real_clock.json": lambda d: d["clock"].update(kind="CLOCK_MONOTONIC"),
    "pair.invalid_D_not_zero_when_undistorted.json": lambda d: d["views"]["Top"]["D"].__setitem__(0, 0.05),
    "pair.invalid_matrix_last_row.json": lambda d: d["views"]["Side"]["B_T_C"].__setitem__(3, [0, 0, 0, 2]),
    "pair.invalid_missing_timestamp.json": lambda d: d["views"]["Top"].pop("timestamp_ns"),
    "pair.invalid_absolute_image_path.json": lambda d: d["views"]["Top"].update(image="/tmp/top.png"),
    "pair.invalid_bad_fingerprint.json": lambda d: d.update(calibration_fingerprint="xyz"),
}


@pytest.mark.parametrize("name", sorted(INVALID))
def test_pair_schema_invalid_examples(name):
    ex = ROOT / "schemas/examples" / name
    assert ex.exists(), "exemple invalide manquant (python tests/test_m2.py --write-examples)"
    with pytest.raises(jsonschema.ValidationError):
        jsonschema.Draft202012Validator(SCHEMA).validate(json.loads(ex.read_text()))


def test_pair_semantic_non_so3_rejected():
    d = _good_pair()
    d["views"]["Top"]["B_T_C"][0][0] = 2.0
    jsonschema.Draft202012Validator(SCHEMA).validate(d)      # le schéma seul ne voit pas SO(3)
    with pytest.raises(rb.M2Error):
        rb.validate_pair_doc(d)


# --------------------------------------------------------- 7. capture : rejets
SHARP_MIN = 5.0


def _cfg():
    return cl.CaptureConfig(max_dt_ns=300_000_000, max_age_ns=200_000_000, max_jump_ns=100_000_000,
                            sharpness_min=SHARP_MIN, motion_max_px=0.5, stability_frames=4, purge_frames=2)


def _scene(seed=0):
    rng = np.random.default_rng(seed)
    img = (rng.random((1080, 1920)) * 255).astype(np.uint8)
    return cv2.GaussianBlur(img, (0, 0), 1.2)


def _frames(img, t0, n, dt=33_000_000):
    return [cl.Frame(img.copy(), t0 + k * dt) for k in range(n)]


def test_capture_accepts_clean_stable_pair():
    cfg = _cfg(); img = _scene(1)
    top, side = cl.ListSource(_frames(img, 0, 12)), cl.ListSource(_frames(img, 5_000_000, 12))
    out = cl.acquire_pair(top, side, cfg, now_fn=lambda: 6 * 33_000_000 + 10_000_000)
    assert abs(out["dt_ns"]) < cfg.max_dt_ns and out["stability"]["Top"]["stable"]


@pytest.mark.parametrize("case,expect", [
    ("stale", "périmée"), ("jump", "saut"), ("dt", "écart Top/Side"),
    ("blur", "flou"), ("motion", "mouvement"), ("nonmono", "non monotone"), ("mode", "mode négocié")])
def test_capture_rejections(case, expect):
    cfg = _cfg(); img = _scene(2)
    tf, sf = _frames(img, 0, 12), _frames(img, 1_000_000, 12)
    now = 6 * 33_000_000 + 10_000_000
    if case == "stale":
        now += 5_000_000_000
    elif case == "jump":
        for k in (4, 5):
            sf[k] = cl.Frame(sf[k].image, sf[k].t_ns + 900_000_000)
    elif case == "dt":
        sf = [cl.Frame(f.image, f.t_ns + 2_000_000_000) for f in sf]; now += 2_000_000_000
    elif case == "blur":
        tf = [cl.Frame(cv2.GaussianBlur(f.image, (0, 0), 12), f.t_ns) for f in tf]
    elif case == "motion":
        tf = [cl.Frame(np.roll(f.image, 3 * k, axis=1), f.t_ns) for k, f in enumerate(tf)]
    elif case == "nonmono":
        tf[4] = cl.Frame(tf[4].image, tf[3].t_ns)
    top, side = cl.ListSource(tf), cl.ListSource(sf)
    if case == "mode":
        top.mode = {"width": 1280, "height": 720, "fourcc": "YUYV", "fps": 30.0}
    with pytest.raises(cl.PairRejected) as e:
        cl.acquire_pair(top, side, cfg, now_fn=lambda: now)
    assert expect in " | ".join(e.value.reasons), e.value.reasons


def test_null_thresholds_forbid_capture():
    cfg = cl.CaptureConfig()            # seuils réels null
    img = _scene(3)
    with pytest.raises(cl.ConfigIncomplete):
        cl.acquire_pair(cl.ListSource(_frames(img, 0, 12)), cl.ListSource(_frames(img, 0, 12)), cfg)


def test_match_nearest_and_monotonic_guard():
    m = cl.match_nearest([0, 100, 200], [30, 90, 210, 400])
    assert [(i, j) for i, j, _ in m] == [(0, 0), (1, 1), (2, 2)] and m[0][2] == 30
    with pytest.raises(cl.PairRejected):
        cl.match_nearest([0, 100, 100], [0, 1, 2])


def test_replay_recorded_session(tmp_path):
    cfg = _cfg(); img = _scene(4)
    entries = []
    for k in range(4):
        t = k * 33_000_000
        entries.append({"now_ns": t + 5_000_000, "Top": cl.Frame(img, t), "Side": cl.Frame(img, t + (1_000_000 if k < 3 else 900_000_000))})
    cl.save_session(tmp_path / "sess", entries)
    rep = cl.replay(tmp_path / "sess", cfg)
    assert rep["n"] == 4 and rep["accepted"] == 3 and rep["rejected"] == 1
    assert "écart Top/Side" in rep["pairs"][3]["reasons"][0]


# ---------------------------------------------- V4L2 : analyse et verrouillage
V4L2_FORMAT_FIXTURE = """\
User Controls

                     brightness 0x00980900 (int)    : min=0 max=255 step=1 default=128 value=128
 focus_automatic_continuous 0x009a090c (bool)   : default=1 value=1
                       gain 0x00980913 (int)    : min=0 max=255 step=1 default=0 value=0
            focus_absolute 0x009a090a (int)    : min=0 max=250 step=5 default=0 value=0 flags=inactive
"""   # FIXTURE de format (pas une lecture du matériel)


class FakeV4L2:
    def __init__(self, stick=None):
        self.vals = {"focus_automatic_continuous": 1, "gain": 0, "focus_absolute": 0}
        self.stick = stick or {}

    def __call__(self, cmd):
        if cmd[0] == "udevadm":
            return "ID_SERIAL_SHORT=ABC123\nID_PATH=pci-0000:00:14.0-usb-0:2:1.0\n"
        if "--set-ctrl=" in " ".join(cmd):
            for kv in cmd[-1].split("=", 1)[1].split(","):
                k, v = kv.split("="); self.vals[k] = self.stick.get(k, int(v))
            return ""
        return "".join(f"{k} 0x0 (int) : min=0 max=255 step=1 default=0 value={v}\n" for k, v in self.vals.items())


def test_parse_list_ctrls_fixture():
    c = cl.parse_list_ctrls(V4L2_FORMAT_FIXTURE)
    assert c["gain"]["max"] == 255 and c["focus_automatic_continuous"]["value"] == 1


def test_lock_controls_readback_and_mismatch():
    ok = cl.lock_controls("/dev/video0", {"focus_automatic_continuous": 0, "gain": 80, "focus_absolute": 30}, FakeV4L2())
    assert ok["locked_ok"] and ok["readback"]["gain"] == 80
    bad = cl.lock_controls("/dev/video0", {"focus_automatic_continuous": 0, "gain": 80}, FakeV4L2(stick={"gain": 0}))
    assert not bad["locked_ok"] and bad["match"]["gain"] is False   # la valeur RELUE fait foi
    with pytest.raises(cl.ConfigIncomplete):
        cl.lock_controls("/dev/video0", {"gain": None}, FakeV4L2())
    with pytest.raises(rb.M2Error, match="indisponibles"):
        cl.lock_controls("/dev/video0", {"exposure_time_absolute": 100}, FakeV4L2())


def test_stable_path_and_serial_checks():
    with pytest.raises(rb.M2Error, match="stable"):
        cl.resolve_stable_device("/dev/video0", None, FakeV4L2())
    with pytest.raises(rb.M2Error, match="permutées"):
        cl.resolve_stable_device("/dev/v4l/by-id/usb-X-video-index0", "ZZZ", FakeV4L2())
    assert cl.resolve_stable_device("/dev/v4l/by-id/usb-X-video-index0", "ABC123", FakeV4L2())["serial"] == "ABC123"


# ------------------------------------------------------- 8. CLI/état global
def test_validate_status_cli_reports_pending():
    r = subprocess.run([sys.executable, str(ROOT / "calibration/validate_rig.py"), "status"],
                       capture_output=True, text=True)
    d = json.loads(r.stdout)
    assert d["status"] == "DESIGN" and d["real_trials"] == "PENDING"


@pytest.mark.parametrize("item", [
    "mesure de l'écart de temps Top/Side sur le matériel (capture_lock measure-sync)",
    "mode MJPG 1920x1080 négocié et commandes V4L2 relues sur les deux C920",
    "25 vues d'intrinsics par caméra + série indépendante (mire mesurée)",
    "extrinsèques réelles avec cotes as-built du gabarit (jig.real.* non null)",
    "validation par platine, erreur 3D hors mire / hors centre, 3 remontages"])
def test_real_hardware_trials_pending(item):
    pytest.skip("PENDING_HARDWARE : " + item)


# --------------------------------------------------------- exemples du schéma
def write_examples():
    sim_ctx: dict = {}
    vr.run_sim(seed=0, noise=1.0, n_fit=25, n_hold=8, ctx=sim_ctx)
    rig = sim_ctx["rigs"][0]
    imgs = vr.sim_jig_images(sim_ctx["cams"], sim_ctx["jig"], noise=1.0, seed=3)
    p = rb.write_pair(rig, "SYN_example", imgs, {"Top": 1_000_000_000, "Side": 1_020_000_000},
                      stable=True, source="SYN", clock={"kind": "simulated", "origin_ns": 0})
    doc = json.loads(p.read_text())
    for v in VIEWS:
        doc["views"][v]["image"] = f"runs/SYN_example/{v.lower()}.png"
    ex = ROOT / "schemas" / "examples"; ex.mkdir(parents=True, exist_ok=True)
    (ex / "pair.valid.json").write_text(json.dumps(doc, indent=2) + "\n")
    for name, mut in INVALID.items():
        d = copy.deepcopy(doc); mut(d)
        (ex / name).write_text(json.dumps(d, indent=2) + "\n")
    print("exemples écrits dans", ex)


if __name__ == "__main__":
    if "--write-examples" in sys.argv:
        write_examples()
    else:
        sys.exit(pytest.main([__file__, "-v"]))
