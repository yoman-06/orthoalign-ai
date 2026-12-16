"""Tests M4. Données SYN uniquement : fixtures déclarées (Gc, M2, limites, hessiens, bruits).
Aucun test ne valide M3T ni le banc : ces essais sont listés PENDING (skip explicite).
Lancer : python -m pytest tests/test_m4.py -v
"""
from __future__ import annotations

import copy
import json
import math
import shutil
import subprocess
import sys
from pathlib import Path

import jsonschema
import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from calibration import rig_to_base as rb  # noqa: E402
from control import admissibility as adm  # noqa: E402
from control import split as sp  # noqa: E402
from control import targets as tg  # noqa: E402
from tools import benchmark_m4 as bm  # noqa: E402

RES_SCHEMA = rb.load_doc(ROOT / "schemas/result.schema.json")
CMD_SCHEMA = rb.load_doc(ROOT / "schemas/command.schema.json")
J = lambda d: json.loads(json.dumps(rb._jsonable(d)))


@pytest.fixture(scope="module")
def stew():
    return adm.Stewart()


@pytest.fixture(scope="module")
def lim():
    return adm.load_limits(allow_sim=True)


def decide(stew, lim, cid=0, Et=(2, -1.5, 1.5), Er=(1, .5, .8), mount=(0, 0), est=None, **kw):
    hyp = bm.make_scenario(stew, cid, Et, Er, mount)
    args = dict(pair_id="SYN_t", cal_id="SYN", source="SYN", now_ns=10**9, obs_ts_ns=10**9,
                guard=adm.ClosedLoopGuard(), stew=stew, lim=lim, allow_sim=True, sim_assume_s7=True)
    args.update(kw)
    return sp.decide_step(hyp, bm.est_ok(**(est or {})), **args)


def valid(doc, schema):
    jsonschema.Draft202012Validator(schema).validate(J(doc))


# ------------------------------------------------------------- 1. formules
def _rand_pose(rng, s=0.1):
    return rb.make_T(rb.rpy_to_R(*rng.uniform(-.3, .3, 3)), rng.uniform(-s, s, 3))


def test_E_and_platform_formulas():
    rng = np.random.default_rng(0)
    A, D, Gc = _rand_pose(rng), _rand_pose(rng), tg.Tx(0.1645)
    M2, _ = tg.mount_M2(0.7, allow_sim=True)
    t = tg.compute_targets(A, D, Gc, M2)
    assert np.allclose(t["E"], rb.inv_se3(D) @ A @ Gc)                      # E = inv(inv(A) D) Gc
    assert np.allclose(A @ Gc, D @ t["E"])
    assert np.allclose(t["B_T_P"], D @ rb.inv_se3(M2)) and np.allclose(t["B_T_P_star"], A @ Gc @ rb.inv_se3(M2))
    assert np.allclose(t["delta_t_B_m"], t["B_T_P_star"][:3, 3] - t["B_T_P"][:3, 3])
    assert np.allclose(t["delta_R_B"] @ t["B_T_P"][:3, :3], t["B_T_P_star"][:3, :3])
    for T in (t["B_T_P"], t["B_T_P_star"]):
        rb.validate_se3(T)


def test_identity_to_target():
    st = adm.Stewart()
    hyp = bm.make_scenario(st, 0, (0, 0, 0), (0, 0, 0))
    Gc = tg.load_golden(0, allow_sim=True).Gc
    M2, _ = tg.mount_M2(0.0, allow_sim=True)
    t = tg.compute_targets(hyp["B_T_F1"], hyp["B_T_F2"], Gc, M2, tg.fracture_points_sim(0))
    assert np.allclose(t["delta_t_B_m"], 0, atol=1e-12) and np.allclose(t["delta_R_B"], np.eye(3), atol=1e-12)
    assert np.allclose(t["log_so3_E_rad"], 0, atol=1e-12) and t["fracture_mm"]["max"] < 1e-9


def test_rotation_with_lever_arm():
    """Rotation de F2 autour de son origine : P_now bouge de D (R-I) t_inv(M2) (bras de levier 2 mm de M2)."""
    rng = np.random.default_rng(1)
    D = _rand_pose(rng)
    M2, _ = tg.mount_M2(0.0, allow_sim=True)
    Rm = rb.make_T(rb.rpy_to_R(0.3, 0, 0), [0, 0, 0])
    P0, P1 = D @ rb.inv_se3(M2), (D @ Rm) @ rb.inv_se3(M2)
    t_inv = rb.inv_se3(M2)[:3, 3]
    assert np.allclose(P1[:3, 3] - P0[:3, 3], D[:3, :3] @ (Rm[:3, :3] - np.eye(3)) @ t_inv)
    assert abs(t_inv[0] + 0.002) < 1e-12


def test_M2_inversion_matters():
    rng = np.random.default_rng(2)
    D = _rand_pose(rng)
    M2, _ = tg.mount_M2(0.5, allow_sim=True)
    j = tg.jaw_poses(_rand_pose(rng), D, 0.2, M2)
    assert np.allclose(j["B_T_pince2"], D @ rb.inv_se3(M2))
    assert not np.allclose(D @ M2, j["B_T_pince2"])                         # M2 non inversé = faute détectée
    A = _rand_pose(rng)
    assert np.allclose(tg.jaw_poses(A, D, 0.2, M2)["B_T_pince1"], A @ tg.Rx(-0.2))


def test_mount_180_changes_P_not_delta_R():
    """D, A fixes : le montage 180 deg change P_now et P_star (Rx(-pi) en bout) mais pas delta_R."""
    rng = np.random.default_rng(5)
    A, D, Gc = _rand_pose(rng), _rand_pose(rng), tg.Tx(0.1645)
    t = {}
    for r2 in (0.0, math.pi):
        M2, _ = tg.mount_M2(r2, allow_sim=True)
        t[r2] = tg.compute_targets(A, D, Gc, M2)
    assert np.allclose(t[0.0]["delta_R_B"], t[math.pi]["delta_R_B"], atol=1e-9)
    assert np.allclose(t[math.pi]["B_T_P"][:3, :3], t[0.0]["B_T_P"][:3, :3] @ tg.Rx(-math.pi)[:3, :3], atol=1e-9)
    # la translation de M2 est portée par X, axe de la rotation Rx : seule la rotation de P change
    assert np.allclose(t[0.0]["B_T_P"][:3, 3], t[math.pi]["B_T_P"][:3, 3], atol=1e-12)
    assert not np.allclose(t[0.0]["B_T_P"][:3, :3], t[math.pi]["B_T_P"][:3, :3])


def test_golden_and_M2_required_real(tmp_path):
    for c in (0, 1, 2):
        with pytest.raises(rb.MissingMeasurement, match="Gc réel"):
            tg.load_golden(c)
    with pytest.raises(rb.MissingMeasurement, match="M2"):
        tg.mount_M2(0.0)
    g = tg.load_golden(0, allow_sim=True)
    assert g.source == "SIM_FIXTURE"
    # le Tx historique ne donne pas le jeu de 0,30 mm ; la valeur SIM oui (calcul géométrique du config)
    assert abs(tg.SIM_GC_X_M - (0.082350001 + 0.08185 + 0.0003)) < 1e-8
    assert abs((0.177218259 - (0.082350001 + 0.08185)) - 0.013018258) < 1e-8
    assert abs(g.Gc[0, 3] - 0.177218259) > 0.01


def test_classes_distinct_targets(stew):
    hyp = bm.make_scenario(stew, 0, (2, -1, 1.5), (1, .5, .8))
    M2, _ = tg.mount_M2(0.0, allow_sim=True)
    P = [tg.compute_targets(hyp["B_T_F1"], hyp["B_T_F2"], tg.load_golden(c, allow_sim=True).Gc, M2)["B_T_P_star"] for c in (0, 1, 2)]
    assert not np.allclose(P[0], P[1]) and not np.allclose(P[1], P[2])


def test_class_switch_rejected(stew, lim):
    res, cmd = decide(stew, lim, cid=1, previous_class_id=0)
    assert res["status"] == "REJECTED" and "bascule de classe" in res["reason"] and cmd["action"] == "HOLD"
    res2, cmd2 = decide(stew, lim, cid=1, previous_class_id=1)
    assert res2["status"] == "SYN" and cmd2["action"] != "HOLD"


# ------------------------------------------------- 2. F1 / chariot / Z / S7
def test_f1_only_X_and_Z_move_in_B():
    A = rb.make_T(rb.rpy_to_R(.1, .2, .3), [-.3, .01, .02])
    moved = [bool(np.linalg.norm(tg.apply_f1_direction(A, i, 1e-3) - A) > 0) for i in range(6)]
    assert moved == [False, False, False, True, False, True]
    for i in (3, 5):
        d = tg.apply_f1_direction(A, i, 1e-3) - A
        assert np.allclose(d[:3, :3], 0) and np.count_nonzero(d[:3, 3]) == 1


def test_carriage_shift_is_left_multiplication():
    rng = np.random.default_rng(3)
    A, D = _rand_pose(rng), _rand_pose(rng)
    Gc, (M2, _) = tg.Tx(0.1645), tg.mount_M2(0.0, allow_sim=True)
    d = 0.007
    t0 = tg.compute_targets(A, D, Gc, M2)
    t1 = tg.compute_targets(tg.Tx(d) @ A, D, Gc, M2)
    assert np.allclose(t1["B_T_P_star"], tg.carriage_shifted(t0["B_T_P_star"], d))


def test_carriage_sign_and_split(stew, lim):
    res, cmd = decide(stew, lim, Et=(14, 0, 0), Er=(0, 0, 0))
    assert cmd["action"] == "CARRIAGE_X" and cmd["target"]["delta_X_B_m"] < 0       # +X d'erreur => chariot en -X
    res, cmd = decide(stew, lim, Et=(-14, 0, 0), Er=(0, 0, 0))
    assert cmd["target"]["delta_X_B_m"] > 0
    valid(res, RES_SCHEMA); valid(cmd, CMD_SCHEMA)


def test_small_error_keeps_carriage_still(stew, lim):
    res, cmd = decide(stew, lim)
    assert cmd["action"] == "P11" and cmd["advisory"]["split"]["d_m"] == 0.0


def test_s7_not_commissioned_forces_hold(stew, lim):
    res, cmd = decide(stew, lim, Et=(14, 0, 0), Er=(0, 0, 0), sim_assume_s7=False)
    assert cmd["action"] == "HOLD" and "S7" in cmd["reason"]
    assert cmd["advisory"]["proposed_delta_X_B_m"] < 0 and cmd["target"] is None


def test_fixed_Z_rejects_unreachable_without_manual_move(stew, lim):
    res, cmd = decide(stew, lim, Et=(0, 0, 30), Er=(0, 0, 0))
    assert cmd["action"] == "HOLD" and "Z fixe" in cmd["reason"] and cmd["target"] is None
    assert "manual_Z_m" not in cmd["advisory"] and not cmd["admissible"]


# ------------------------------------------------------------ 3. cinématique
def test_leg_geometry_matches_firmware(stew):
    L = rb.load_doc(ROOT / "config/limits.yaml")["fw_ik_mm_deg"]
    assert np.allclose(np.linalg.norm(stew.u, axis=1), math.hypot(L["A"], L["B"]) * 1e-3, atol=1e-9)
    assert np.allclose(stew.rod, L["L"] * 1e-3, atol=1e-6)
    r = stew.ik(stew.B_T_P_home)
    assert np.allclose(r["theta"], 0, atol=1e-9)


def test_ik_rod_length_exact_random(stew):
    rng = np.random.default_rng(4)
    for _ in range(20):
        P = stew.B_T_P_home @ rb.make_T(rb.rpy_to_R(*rng.uniform(-.05, .05, 3)), rng.uniform(-.004, .004, 3))
        r = stew.ik(P)
        assert r["reachable"] and np.abs(r["rod_err"]).max() < 1e-9


def test_firmware_sign_convention_roundtrip_and_x_sign_error(stew, lim):
    P = stew.B_T_P_home @ rb.make_T(rb.rpy_to_R(.01, -.02, .03), [.004, -.003, .005])
    cmd = adm.pose_to_firmware(P, stew.B_T_P_home)
    assert np.allclose(adm.firmware_to_pose(cmd, stew.B_T_P_home), P, atol=1e-12)
    assert cmd["X_m"] < 0 < P[0, 3] - stew.B_T_P_home[0, 3]                      # tr=[H-X,...] => X=-dx
    wrong = dict(cmd, X_m=-cmd["X_m"])                                            # erreur de signe X
    h_ok = adm.check_pose(stew, lim, P)["horn_deg"]
    h_bad = adm.check_pose(stew, lim, adm.firmware_to_pose(wrong, stew.B_T_P_home))["horn_deg"]
    assert max(abs(h_ok[s] - h_bad[s]) for s in adm.SERVOS) > 1.0


def test_ik_vs_firmware_single_axis_envelope(stew, lim):
    r = bm.ik_vs_firmware(stew, lim)
    for a, b in zip(r["firmware_plus"] + r["firmware_minus"], r["model_plus"] + r["model_minus"]):
        assert 0.6 * a < b < 1.1 * a                      # cohérence de conception, pas une validation


def test_singularity_and_limits_flagged(stew, lim):
    r = adm.check_pose(stew, lim, stew.B_T_P_home @ rb.make_T(np.eye(3), [0, 0, 0.040]))
    assert not r["feasible"] and r["reasons"]


def test_whole_trajectory_checked_P08_keepout(stew, lim):
    P_to = stew.B_T_P_home @ rb.make_T(np.eye(3), [-0.008, 0, 0])
    assert adm.check_trajectory(stew, lim, stew.B_T_P_home, P_to)["feasible"]
    mid = adm.interp_pose(stew.B_T_P_home, P_to, 0.5)
    p, q = stew.rods(stew.ik(mid)["theta"], mid)[4]                          # S2 : jambe 4 (zone jaune P08)
    found = None
    for s_ in np.linspace(0.05, 0.95, 19):
        c = p + (q - p) * s_
        lim2 = type(lim)(**{**lim.__dict__, "keepout_boxes_B": [[c - 0.0008, c + 0.0008]]})
        if adm.check_pose(stew, lim2, stew.B_T_P_home)["feasible"] and adm.check_pose(stew, lim2, P_to)["feasible"]:
            found = lim2
            break
    assert found is not None, "aucune boîte touchée seulement au milieu"
    # extrémités libres, milieu en collision : seul le test de trajectoire ENTIÈRE le voit
    r = adm.check_trajectory(stew, found, stew.B_T_P_home, P_to)
    assert not r["feasible"] and "exclusion" in r["first_violation"]["reasons"][0] and 0 < r["first_violation"]["step"] < 40


def test_no_isolated_servo_clipping(stew, lim):
    res, cmd = decide(stew, lim, Et=(0, 0, 30), Er=(0, 0, 0))
    assert cmd["target"] is None and cmd["action"] == "HOLD"               # aucune commande écrêtée


def test_S2_S3_permutation_detected(stew, lim):
    ok = {"S0": 0, "S1": 1, "S2": 2, "S3": 3, "S4": 4, "S5": 5}
    assert adm.channel_order_check(ok) == []
    swapped = dict(ok, S2=3, S3=2)
    assert len(adm.channel_order_check(swapped)) == 2
    res, cmd = decide(stew, lim, physical_channel_order=swapped)
    assert cmd["action"] == "HOLD" and "canaux" in cmd["reason"]
    res, cmd = decide(stew, lim, physical_channel_order=ok)
    assert cmd["action"] == "P11"
    # mapping permuté => horns par servo différents pour un mouvement asymétrique
    P = stew.B_T_P_home @ rb.make_T(rb.rpy_to_R(0, 0, .05), [0, .006, 0])
    h = adm.check_pose(stew, lim, P)["horn_deg"]
    lim_sw = type(lim)(**{**lim.__dict__, "mapping": {**lim.mapping, "S2": lim.mapping["S3"], "S3": lim.mapping["S2"]}})
    h2 = adm.check_pose(stew, lim_sw, P)["horn_deg"]
    assert abs(h["S2"] - h2["S2"]) > 0.1


def test_rod_rod_collision_flagged(stew, lim):
    lim2 = type(lim)(**{**lim.__dict__, "rod_rod_min_m": 0.05})
    r = adm.check_pose(stew, lim2, stew.B_T_P_home)
    assert not r["feasible"] and any("bielle-bielle" in x for x in r["reasons"])


# ------------------------------------------------------- 4. portes / observabilité
def test_observability_roll_degenerate(stew):
    g = adm.Gates()
    ok = adm.observability(bm.H_GOOD, g)
    assert ok["rank"] == 6 and ok["roll_discernible"] and abs(ok["condition"] - 1) < 1e-6
    bad = adm.observability(bm.H_ROLL0, g)
    assert bad["rank"] == 5 and not bad["roll_discernible"]
    with pytest.raises(rb.M2Error):
        adm.observability(np.full((6, 6), np.nan), g)


def test_roll_indiscernible_holds_unless_independent_constraint(stew, lim):
    res, cmd = decide(stew, lim, est=dict(H=bm.H_ROLL0))
    assert res["status"] == "REJECTED" and "roll indiscernible" in res["reason"] and cmd["action"] == "HOLD"
    res2, _ = decide(stew, lim, est=dict(H=bm.H_ROLL0), independent_roll_constraint=True)
    assert "roll indiscernible" not in res2["reason"]                       # rang/cond. restent bloquants


@pytest.mark.parametrize("over,needle", [
    (dict(stale=True), "périmées"), (dict(class_ok=False), "classes incompatibles"),
    (dict(iou_by_view={"Top": .9, "Side": .2}), "IoU"), (dict(visibility={"Top": .9, "Side": .1}), "occlusion"),
    (dict(residual_px={"F1_Top": 1, "F1_Side": 1, "F2_Top": 1, "F2_Side": 99}), "résidu"),
    (dict(stability={"mm": 9, "deg": 9}), "instable"), (dict(score_gap=0.0), "écart de score"),
    (dict(H=None), "observabilité")])
def test_estimate_gates_reject_with_reason(stew, lim, over, needle):
    res, cmd = decide(stew, lim, est=over)
    assert res["status"] == "REJECTED" and needle in res["reason"] and cmd["action"] == "HOLD"
    assert res["B_T_P"] is None and res["delta_t_B_m"] is None and res["refined"] is None   # null sur rejet
    valid(res, RES_SCHEMA); valid(cmd, CMD_SCHEMA)


def test_real_missing_data_hold():
    stew = adm.Stewart()
    hyp = bm.make_scenario(stew, 0, (2, -1, 1.5), (1, .5, .8))
    res, cmd = sp.decide_step(hyp, bm.est_ok(), pair_id="REAL_x", cal_id="c", source="REAL", now_ns=10**9, obs_ts_ns=10**9,
                              guard=adm.ClosedLoopGuard(), stew=stew, allow_sim=False)
    assert res["status"] == "REJECTED" and "manquante" in res["reason"] and cmd["action"] == "HOLD"
    valid(res, RES_SCHEMA); valid(cmd, CMD_SCHEMA)


def test_gate_conserves_failures_and_stale_in_result(stew, lim):
    res, _ = decide(stew, lim, est=dict(stale=True))
    assert res["reason"] and res["class_id"] == 0 and res["initial"] is not None


# ------------------------------------------------------- boucle fermée / commandes
def test_closed_loop_guard():
    g = adm.ClosedLoopGuard(max_iter=3)
    assert g.begin(100, 5.0, 1.0) is None
    g.motion_done(200)
    assert "non neuve" in g.begin(150, 4.0, 1.0)                              # observation antérieure au mouvement
    assert g.begin(300, 4.9, 1.0).startswith("non-progrès")
    assert g.begin(300, 2.0, 1.0) is None and g.begin(400, 1.5, 1.0) is None
    assert "limite d'itérations" in g.begin(500, 1.4, 1.0)
    g2 = adm.ClosedLoopGuard(max_iter=1)
    assert g2.begin(1, 9, 1) is None and "limite" in g2.begin(2, 3, 1)
    assert g2.begin(3, 0.5, 1) == "DONE"
    assert [adm.ClosedLoopGuard().next_sequence()] == [1]
    g3 = adm.ClosedLoopGuard(); assert [g3.next_sequence() for _ in range(3)] == [1, 2, 3]


def test_closed_loop_simulation_converges(stew, lim):
    r = bm.closed_loop(stew, lim, 0, 3)
    assert r["end"].startswith("DONE") and r["final_err_mm"] < 3 and r["final_err_deg"] < 5


def test_commands_expiry_motion_disabled_and_syn(stew, lim):
    res, cmd = decide(stew, lim)
    assert not lim.motion_enabled and "motion_enabled=false" in cmd["reason"]
    assert cmd["physical_emission_allowed"] is False and cmd["status"] == "SYN" and cmd["units"] == ["m", "rad"]
    h = adm.build_command(pair_id="p", cal_id="c", source="SYN", seq=2, now_ns=10, ttl_ns=5, action="P11", target={"x": 1},
                          reason="r", expired_check_ns=20)
    assert h["action"] == "HOLD" and h["reason"] == "commande expirée" and h["target"] is None
    f = adm.build_command(pair_id="p", cal_id="c", source="SYN", seq=3, now_ns=10, ttl_ns=5, action="P11", target={},
                          reason="r", force_hold="défaut/arrêt d'urgence/perte de liaison")
    assert f["action"] == "HOLD" and not f["admissible"]
    valid(h, CMD_SCHEMA); valid(f, CMD_SCHEMA)


def test_atomic_no_overwrite(tmp_path, stew, lim):
    res, cmd = decide(stew, lim)
    adm.write_run(tmp_path / "runs" / "x", J(res), J(cmd))
    with pytest.raises(rb.M2Error, match="existe déjà"):
        adm.write_run(tmp_path / "runs" / "x", J(res), J(cmd))


# --------------------------------------------------------------- schémas
def _examples():
    stew, lim = adm.Stewart(), adm.load_limits(allow_sim=True)
    r_ok, c_p11 = decide(stew, lim)
    _, c_car = decide(stew, lim, Et=(14, 0, 0), Er=(0, 0, 0))
    r_rej, c_hold = decide(stew, lim, est=dict(stale=True))
    return {"result.valid_syn": J(r_ok), "result.valid_rejected": J(r_rej), "command.valid_p11": J(c_p11),
            "command.valid_carriage": J(c_car), "command.valid_hold": J(c_hold)}


INVALID = {
    "result.invalid_rejected_with_pose": ("result.valid_rejected", lambda d: d.update(B_T_P=np.eye(4).tolist())),
    "result.invalid_syn_status_ok": ("result.valid_syn", lambda d: d.update(status="OK")),
    "result.invalid_matrix_last_row": ("result.valid_syn", lambda d: d["refined"]["B_T_F1"].__setitem__(3, [0, 0, 0, 2])),
    "result.invalid_bad_class": ("result.valid_syn", lambda d: d.update(class_id=7)),
    "command.invalid_hold_with_target": ("command.valid_hold", lambda d: d.update(target={"x": 1})),
    "command.invalid_hold_admissible": ("command.valid_hold", lambda d: d.update(admissible=True)),
    "command.invalid_physical_emission": ("command.valid_p11", lambda d: d.update(physical_emission_allowed=True)),
    "command.invalid_units": ("command.valid_p11", lambda d: d.update(units=["mm", "deg"])),
    "command.invalid_p11_no_horns": ("command.valid_p11", lambda d: d["target"].pop("horn_delta_deg_by_servo")),
    "command.invalid_negative_sequence": ("command.valid_p11", lambda d: d.update(sequence=-1)),
}


def test_schema_valid_examples_present():
    for name in ("result.valid_syn", "result.valid_rejected", "command.valid_p11", "command.valid_carriage", "command.valid_hold"):
        p = ROOT / "schemas/examples" / f"{name}.json"
        assert p.exists(), "python tests/test_m4.py --write-examples"
        jsonschema.Draft202012Validator(RES_SCHEMA if name.startswith("result") else CMD_SCHEMA).validate(json.loads(p.read_text()))


@pytest.mark.parametrize("name", sorted(INVALID))
def test_schema_invalid_examples(name):
    p = ROOT / "schemas/examples" / f"{name}.json"
    assert p.exists()
    with pytest.raises(jsonschema.ValidationError):
        jsonschema.Draft202012Validator(RES_SCHEMA if name.startswith("result") else CMD_SCHEMA).validate(json.loads(p.read_text()))


# ------------------------------------------------------------- C++ / GL / M3T
BUILD = ROOT / "build" / "replay"


@pytest.mark.skipif(not BUILD.exists(), reason="build/replay absent : cmake -S m3t -B build && cmake --build build")
def test_cpp_geometry_matches_python(tmp_path):
    stew = adm.Stewart()
    hyps = []
    for k, (mount, Et, Er) in enumerate([((0, 0), (2, -1, 1.5), (1, .5, .8)), ((20, 180), (-3, 2, 1), (3, -2, 5))]):
        h = bm.make_scenario(stew, 1, Et, Er, mount)
        hyps.append({"mount_deg": list(mount), "B_T_F1": h["B_T_F1"].tolist(), "B_T_F2": h["B_T_F2"].tolist(),
                     "score": 0.9, "iou_by_view": {"Top": .9, "Side": .9}, "visibility": {"Top": .9, "Side": .9}, "ambiguity": 0.1})
    f = tmp_path / "candidates.json"
    f.write_text(json.dumps({"class_id": 1, "hypotheses": hyps}))
    out = subprocess.run([str(BUILD), "--geometry", "--candidates", str(f), "--sim"], capture_output=True, text=True)
    assert out.returncode == 0, out.stderr
    cpp = json.loads(out.stdout)["hypotheses"]
    Gc = tg.load_golden(1, allow_sim=True).Gc
    for h, c in zip(hyps, cpp):
        M2, _ = tg.mount_M2(math.radians(h["mount_deg"][1]), allow_sim=True)
        A, D = np.array(h["B_T_F1"]), np.array(h["B_T_F2"])
        t = tg.compute_targets(A, D, Gc, M2)
        j = tg.jaw_poses(A, D, math.radians(h["mount_deg"][0]), M2)
        for key, ref in (("E", t["E"]), ("B_T_P", t["B_T_P"]), ("B_T_P_star", t["B_T_P_star"]),
                         ("B_T_pince1", j["B_T_pince1"]), ("B_T_pince2", j["B_T_pince2"])):
            assert np.allclose(np.array(c[key]), ref, atol=1e-12), key
        assert np.allclose(c["delta_t_B_m"], t["delta_t_B_m"], atol=1e-12)
        assert np.allclose(c["log_so3_E_rad"], t["log_so3_E_rad"], atol=1e-9)


@pytest.mark.skipif(not BUILD.exists(), reason="build/replay absent")
def test_cpp_refuses_real_data_and_missing_m3t(tmp_path):
    assert subprocess.run([str(BUILD), "--geometry", "--candidates", "x"], capture_output=True).returncode == 4
    assert subprocess.run([str(BUILD), "--refine", "--run", "x"], capture_output=True).returncode == 3


@pytest.mark.skipif(not BUILD.exists() or shutil.which("xvfb-run") is None, reason="build/replay ou xvfb-run absent")
def test_gl_depth_readback_software_renderer():
    """Contexte GL + lecture de profondeur sous Xvfb (llvmpipe, rendu LOGICIEL) : prépare M3T, ne prouve PAS le Jetson."""
    out = subprocess.run(["xvfb-run", "-a", str(BUILD), "--check-gl"], capture_output=True, text=True)
    assert out.returncode == 0, out.stderr
    d = json.loads(out.stdout)
    assert d["depth_readback_ok"] and abs(d["depth_min"] - 0.5) < 1e-3


@pytest.mark.parametrize("item", [
    "contexte graphique et lecture de profondeur sur Jetson (replay --check-gl sur la cible)",
    "compilation et exécution de m3t/replay.cpp contre vendor/m3t-kit épinglé (signatures, unités)",
    "perturbation F1 dans M3T : seules X et Z changent (Link à directions libres [0,0,0,1,0,1])",
    "8 itérations de référence vs mode adaptatif, mors de même couleur que l'os, arêtes coplanaires",
    "gains/pertes RGB avant/après M3T, couverture, p95, erreurs sur P11, temps cold/hot (data/SYN/wide/rgb)",
    "Gc réel par classe, M2 par montage, home mesuré, polarités et butées servos, collisions P08 réelles",
    "cible projet <3 mm et <5° avec référence indépendante sur captures réelles étalonnées"])
def test_real_or_m3t_trials_pending(item):
    pytest.skip("PENDING : " + item)


def write_examples():
    ex = ROOT / "schemas" / "examples"; ex.mkdir(parents=True, exist_ok=True)
    base = _examples()
    for n, d in base.items():
        (ex / f"{n}.json").write_text(json.dumps(d, indent=2) + "\n")
    for name, (src, mut) in INVALID.items():
        d = copy.deepcopy(base[src]); mut(d)
        (ex / f"{name}.json").write_text(json.dumps(d, indent=2) + "\n")
    print("exemples écrits dans", ex)


if __name__ == "__main__":
    if "--write-examples" in sys.argv:
        write_examples()
    else:
        sys.exit(pytest.main([__file__, "-v"]))
