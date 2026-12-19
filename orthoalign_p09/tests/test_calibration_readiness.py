"""Tests du vérificateur de disponibilité `tools/check_readiness.py`.

Toutes les fixtures sont temporaires et écrites en JSON (YAML 1.2 valide) : les tests ne
dépendent donc pas de PyYAML et ne lisent ni ne modifient les mesures réelles du projet.
Aucune valeur mesurée n'est inventée hors de ces fixtures de test.
"""
from __future__ import annotations

import hashlib
import json
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from tools import check_readiness as cr  # noqa: E402

TOP_DEVICE = "/dev/v4l/by-path/pci-0000:00:14.0-usb-0:2:1.0-video-index0"
SIDE_DEVICE = "/dev/v4l/by-path/pci-0000:00:14.0-usb-0:3:1.0-video-index0"
IDENTITY = [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]]
K_1080 = [[1400.0, 0.0, 960.0], [0.0, 1400.0, 540.0], [0.0, 0.0, 1.0]]
K_720 = [[900.0, 0.0, 640.0], [0.0, 900.0, 360.0], [0.0, 0.0, 1.0]]
D = [-0.03, 0.01, 0.0004, -0.0003, 0.0]


# ---------------------------------------------------------------- fixtures JSON
def _write(root: Path, rel: str, doc) -> Path:
    path = root / rel
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(doc), encoding="utf-8")
    return path


def _read(root: Path, rel: str):
    return json.loads((root / rel).read_text(encoding="utf-8"))


def _touch(root: Path, rel: str, data: bytes = b"") -> Path:
    path = root / rel
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(data)
    return path


def _images(dirpath: Path, names) -> None:
    dirpath.mkdir(parents=True, exist_ok=True)
    for name in names:
        (dirpath / name).write_bytes(b"")


def _intrinsics(role: str, camera_id: str) -> dict:
    return {
        "role": role, "camera_id": camera_id, "size_px": [1920, 1080],
        "K": K_1080, "D": D, "source": "REAL", "status": "MEASURED",
        "rms_px": 0.2, "n_fit_views": 25,
        "checks": {"enough_fit_views": True, "has_holdout": True, "edges_covered": True,
                   "fit_rms_le_0p5": True, "holdout_rms_le_0p5": True, "zone_edge_le_1": True},
        "holdout": {"n_views": 5, "rms_px": 0.25},
    }


def _make_ready(root: Path) -> Path:
    """Construit une fixture complète et cohérente (aucune mesure réelle)."""
    _write(root, cr.CAPTURE, {
        "top_device": TOP_DEVICE, "side_device": SIDE_DEVICE,
        "top_serial": None, "side_serial": None,
        "width": 1920, "height": 1080, "fourcc": "MJPG", "fps": 30,
        "controls": {
            "focus_automatic_continuous": 0, "focus_absolute": 30, "auto_exposure": 1,
            "exposure_time_absolute": 100, "gain": 80, "white_balance_automatic": 0,
            "white_balance_temperature": 5000, "exposure_dynamic_framerate": 0},
        "max_dt_ns": 300_000_000, "max_age_ns": 200_000_000, "max_jump_ns": 100_000_000,
        "sharpness_min": 50.0, "motion_max_px": 0.5,
    })
    # Template Nextronic tel que livré : profil/contrôles valides, seuils et devices null.
    _write(root, cr.CAPTURE_NEXTRONIC, {
        "profile": "nextronic", "top_device": None, "side_device": None,
        "top_serial": None, "side_serial": None,
        "width": 1280, "height": 720, "fourcc": "MJPG", "fps": 15,
        "controls": {"brightness": 128, "contrast": 128, "saturation": 128,
                     "hue": 128, "white_balance_automatic": 1},
        "purge_frames": 30, "stability_frames": 5,
        "max_dt_ns": None, "max_age_ns": None, "max_jump_ns": None,
        "sharpness_min": None, "motion_max_px": None,
    })
    _write(root, cr.TOP, _intrinsics("Top", TOP_DEVICE))
    _write(root, cr.SIDE, _intrinsics("Side", SIDE_DEVICE))
    top_pose = [[1, 0, 0, -0.3], [0, -1, 0, 0], [0, 0, -1, 0.35], [0, 0, 0, 1]]
    side_pose = [[1, 0, 0, -0.3], [0, 0, 1, -0.35], [0, -1, 0, 0], [0, 0, 0, 1]]
    _write(root, cr.RIG, {
        "schema_version": "1.0", "status": "VALIDATED", "source": "REAL",
        "physical_use_allowed": True, "fingerprint": "abc123def456",
        "calibration_id": "rigcal-abc123def456",
        "cameras": {
            "Top": {"camera_id": TOP_DEVICE, "size_px": [1920, 1080], "K": K_1080,
                    "D": D, "B_T_C": top_pose},
            "Side": {"camera_id": SIDE_DEVICE, "size_px": [1920, 1080], "K": K_1080,
                     "D": D, "B_T_C": side_pose},
        },
    })
    _write(root, cr.JIG, {"real": {
        "B_T_J_as_built": [[1, 0, 0, -0.28], [0, 1, 0, -0.116], [0, 0, 1, 0.045], [0, 0, 0, 1]],
        "J_T_faces_as_built": {
            "top": [[1, 0, 0, 0.005], [0, -1, 0, 0.064], [0, 0, -1, 0.0001], [0, 0, 0, 1]],
            "side": [[1, 0, 0, 0.01], [0, 0, 1, -0.0001], [0, -1, 0, -0.005], [0, 0, 0, 1]],
        },
        "printed_pitch": 0.01,
    }})
    for role in ("Top", "Side"):
        _images(root / "data/REAL" / role / "fit", [f"img{i:03d}.png" for i in range(cr.MIN_FIT)])
        _images(root / "data/REAL" / role / "holdout",
                [f"img{i:03d}.png" for i in range(cr.MIN_HOLDOUT)])
    _images(root / "data/REAL/jig", ["top.png", "side.png"])
    shots = {"calibration_id": "rigcal-abc123def456", "face": "top", "shots": []}
    for i in range(2):
        for role in ("Top", "Side"):
            _touch(root, f"data/REAL/validation/shot{i}_{role.lower()}.png")
        shots["shots"].append({
            "name": f"shot{i}",
            "images": {"Top": f"validation/shot{i}_top.png", "Side": f"validation/shot{i}_side.png"},
            "B_T_board": [[1, 0, 0, 0.0], [0, 1, 0, 0.0], [0, 0, 1, 0.1], [0, 0, 0, 1]],
        })
    _write(root, cr.SHOTS, shots)
    (root / "weights").mkdir(parents=True, exist_ok=True)
    (root / "weights" / "best.pt").write_bytes(b"")
    refine = _touch(root, cr.REFINE, b"#!/bin/sh\n")
    refine.chmod(0o755)
    _write(root, cr.CLASSES, {"classes": {"0": "transversale", "1": "oblique_30", "2": "chevron"}})
    _write(root, cr.MOUNTS, {
        "mounts_deg": [0, 180],
        "real": {
            "M2_per_reproducible_mount_and_class": {
                name: {"0": IDENTITY, "180": IDENTITY}
                for name in ("transversale", "oblique_30", "chevron")},
            "F1_mount_datum": {"reference": "measured"},
        },
    })
    _write(root, cr.GOLDEN, {
        "real_Gc": {
            name: {"F1_T_F2_at_approved_reduction":
                   [[1, 0, 0, 0.1645], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]],
                   "measured_gap_m": 0.0003, "uncertainty_m": 0.00005}
            for name in ("transversale", "oblique_30", "chevron")},
    })
    _write(root, cr.FRAMES, {
        "real": {"P_home_measured": [[1, 0, 0, -0.152], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]]},
    })
    _write(root, cr.CARRIAGE, {
        "CARRIAGE_MAX_MM": 10.0,
        "X": {"enabled": True, "channel": 6, "direction": "+X"},
        "Z": {"enabled": False, "fixed": True},
        "real": {
            "status": "MEASURED", "x_min_m": 0, "x_max_m": 0.01,
            "course_verified": True, "S7_channel_verified": True,
            "S7_us_to_x_table_both_directions": {
                "advance": [[950, 10.0], [1500, 0.0]],
                "return": [[950, 10.0], [1500, 0.0]]},
            "home_or_feedback": "measured", "repeatability_m": 0.0002,
            "braking_clearance_m": 0.001,
        },
    })
    _write(root, cr.LIMITS, {
        "motion_enabled": True,
        "real": {
            "status": "MEASURED",
            "measured_home_us_polarities_and_stops": {"S0": {"home_us": 1500, "polarity": 1}},
            "physical_channel_order": {"S0": 0, "S1": 1, "S2": 2, "S3": 3, "S4": 4,
                                       "S5": 5, "S7": 6},
            "collision_limits": {
                "keepout_boxes_B": [[[-0.01, -0.01, -0.01], [0.01, 0.01, 0.01]]],
                "rod_rod_min_m": 0.003},
            "settling_threshold": 0.05,
            "commissioned_control_envelope": {
                "x_mm": [-10, 10], "y_mm": [-10, 10], "z_mm": [-10, 10],
                "rx_deg": [-5, 5], "ry_deg": [-5, 5], "rz_deg": [-5, 5],
                "p08_checked": True, "firmware_axes_checked": True, "path_checked": True,
                "combined_checked": False,
            },
        },
    })
    _write(root, cr.WORKSPACE, {"real": {
        "coupled_collision_free_envelope": {"x": [-0.01, 0.01]},
        "P08_clearance_by_pair": {"transversale": 0.01},
        "carriage_clearance": 0.005, "path_margin": 0.002,
    }})
    return root


def _make_nextronic(root: Path) -> None:
    """Fait passer la fixture prête en profil Nextronic cohérent (1280x720, 15 i/s)."""
    cap = _read(root, cr.CAPTURE)
    cap.update(profile="nextronic", width=1280, height=720, fourcc="MJPG", fps=15,
               controls={"brightness": 128, "contrast": 128, "saturation": 128,
                         "hue": 128, "white_balance_automatic": 1})
    _write(root, cr.CAPTURE, cap)
    for rel in (cr.TOP, cr.SIDE):
        doc = _read(root, rel)
        doc["size_px"] = [1280, 720]
        doc["K"] = K_720
        _write(root, rel, doc)
    rig = _read(root, cr.RIG)
    for cam in rig["cameras"].values():
        cam["size_px"] = [1280, 720]
        cam["K"] = K_720
    _write(root, cr.RIG, rig)


@pytest.fixture
def ready(tmp_path: Path) -> Path:
    return _make_ready(tmp_path)


def _checks(report: dict) -> dict[str, dict]:
    return {c["id"]: c for c in report["vision"]["checks"] + report["movement"]["checks"]}


def _snapshot(root: Path) -> dict[str, tuple[int, int, str]]:
    return {
        str(path.relative_to(root)): (path.stat().st_size, path.stat().st_mtime_ns,
                                      hashlib.sha256(path.read_bytes()).hexdigest())
        for path in sorted(root.rglob("*")) if path.is_file()
    }


# ------------------------------------------------------------------------ tests
def test_ready_fixture_passes_every_required_check(ready):
    report = cr.run_checks(ready)
    checks = _checks(report)
    assert report["measurement_ready"] is True
    assert report["movement_config_ready"] is True
    assert report["movement_ready"] is True
    assert report["exit_code"] == 0
    assert report["profiles"]["active"] == "standard"
    assert report["profiles"]["nextronic_template"]["present"] is True
    assert report["profiles"]["nextronic_template"]["thresholds_set"] is False
    for check in report["vision"]["checks"] + report["movement"]["checks"]:
        if check["required"]:
            assert check["status"] == "READY", check
    # Le template Nextronic null n'est pas prêt en tant que tel, mais reste optionnel
    # tant que le profil standard est le profil actif.
    assert checks["capture.nextronic"]["required"] is False
    assert checks["capture.nextronic"]["status"] == "HOLD"
    assert "non requis" in checks["capture.nextronic"]["detail"]


def test_empty_project_reports_missing_without_crashing(tmp_path):
    report = cr.run_checks(tmp_path)
    checks = _checks(report)
    assert report["measurement_ready"] is False
    assert report["movement_ready"] is False
    assert report["exit_code"] == 1
    assert checks["capture.file"]["status"] == "MISSING"
    assert checks["intrinsics.top"]["status"] == "MISSING"
    assert checks["rig"]["status"] == "MISSING"
    assert checks["data.fit"]["status"] == "MISSING"
    assert checks["data.shots"]["status"] == "MISSING"
    assert checks["weights"]["status"] == "MISSING"
    assert checks["build.refine"]["status"] == "MISSING"
    assert checks["frames.home"]["status"] == "MISSING"
    assert checks["limits.motion_enabled"]["status"] == "MISSING"
    assert all(c["status"] != "READY" for c in checks.values() if c["required"])


@pytest.mark.parametrize("key,value,expected", [
    ("max_age_ns", None, "HOLD"),
    ("max_jump_ns", -5, "INVALID"),
    ("sharpness_min", 0, "INVALID"),
])
def test_capture_thresholds_must_be_non_null_and_positive(ready, key, value, expected):
    cap = _read(ready, cr.CAPTURE)
    cap[key] = value
    _write(ready, cr.CAPTURE, cap)
    report = cr.run_checks(ready)
    check = _checks(report)["capture.thresholds"]
    assert check["status"] == expected
    assert key in check["detail"]
    assert report["measurement_ready"] is False
    assert report["exit_code"] == 1
    # La configuration de mouvement reste prête, mais un mouvement réel exige la mesure.
    assert report["movement_config_ready"] is True
    assert report["movement_ready"] is False


def test_nextronic_profile_ready_when_fully_configured(ready):
    _make_nextronic(ready)
    report = cr.run_checks(ready)
    checks = _checks(report)
    assert report["profiles"]["active"] == "nextronic"
    assert report["profiles"]["nextronic_active_thresholds_set"] is True
    assert checks["capture.profile"]["status"] == "READY"
    assert checks["capture.controls"]["status"] == "READY"
    assert checks["capture.nextronic"]["required"] is True
    assert checks["capture.nextronic"]["status"] == "READY"
    assert report["measurement_ready"] is True
    assert report["exit_code"] == 0


def test_nextronic_active_null_threshold_and_bad_controls_block(ready):
    _make_nextronic(ready)
    cap = _read(ready, cr.CAPTURE)
    cap["max_jump_ns"] = None
    cap["controls"].pop("hue")
    cap["controls"]["gamma"] = 100
    _write(ready, cr.CAPTURE, cap)
    report = cr.run_checks(ready)
    checks = _checks(report)
    assert checks["capture.thresholds"]["status"] == "HOLD"
    assert checks["capture.nextronic"]["status"] == "HOLD"
    assert checks["capture.controls"]["status"] == "INVALID"
    assert "hue" in checks["capture.controls"]["detail"]
    assert "gamma" in checks["capture.controls"]["detail"]
    assert report["measurement_ready"] is False
    assert report["exit_code"] == 1


def test_capture_devices_and_profile_are_validated(ready):
    cap = _read(ready, cr.CAPTURE)
    cap["top_device"] = None
    cap["profile"] = "inconnu"
    _write(ready, cr.CAPTURE, cap)
    report = cr.run_checks(ready)
    checks = _checks(report)
    assert checks["capture.devices"]["status"] == "HOLD"
    assert checks["capture.profile"]["status"] == "INVALID"
    assert report["measurement_ready"] is False


def test_intrinsics_must_be_measured_and_plausible(ready):
    top = _read(ready, cr.TOP)
    top["source"] = "SYN"
    top["status"] = "SYN"
    top["K"][0][0] = -1.0
    _write(ready, cr.TOP, top)
    report = cr.run_checks(ready)
    check = _checks(report)["intrinsics.top"]
    assert check["status"] == "INVALID"
    assert "SYN" in check["detail"]
    assert "K" in check["detail"]
    assert report["measurement_ready"] is False


def test_image_counts_jig_and_shots_are_checked(ready):
    (ready / "data/REAL/Top/fit/img000.png").unlink()
    (ready / "data/REAL/Side/holdout/img000.png").unlink()
    (ready / "data/REAL/jig/side.png").unlink()
    (ready / "data/REAL/validation/shot0_top.png").unlink()
    report = cr.run_checks(ready)
    checks = _checks(report)
    assert checks["data.fit"]["status"] == "MISSING"
    assert "Top fit=24/25" in checks["data.fit"]["detail"]
    assert checks["data.holdout"]["status"] == "MISSING"
    assert "Side holdout=4/5" in checks["data.holdout"]["detail"]
    assert checks["data.jig"]["status"] == "MISSING"
    assert "Side" in checks["data.jig"]["detail"]
    assert checks["data.shots"]["status"] == "INVALID"
    assert "shot0" in checks["data.shots"]["detail"]
    assert report["measurement_ready"] is False


def test_jig_real_fields_must_be_present(ready):
    jig = _read(ready, cr.JIG)
    jig["real"]["B_T_J_as_built"] = None
    jig["real"]["printed_pitch"] = None
    _write(ready, cr.JIG, jig)
    report = cr.run_checks(ready)
    check = _checks(report)["jig"]
    assert check["status"] == "HOLD"
    assert "B_T_J_as_built" in check["detail"]
    assert "printed_pitch" in check["detail"]
    assert report["measurement_ready"] is False


def test_rig_must_be_validated_real_and_complete(ready):
    rig = _read(ready, cr.RIG)
    k_top = rig["cameras"]["Top"]["K"]
    rig.update(status="MEASURED_UNVALIDATED", physical_use_allowed=False)
    rig["cameras"]["Top"]["K"] = None
    _write(ready, cr.RIG, rig)
    report = cr.run_checks(ready)
    check = _checks(report)["rig"]
    assert check["status"] == "HOLD"
    assert "VALIDATED" in check["detail"]
    assert "physical_use_allowed=false" in check["detail"]
    assert "cameras.Top.K" in check["detail"]
    assert report["measurement_ready"] is False

    # Une calibration SYN ne peut jamais servir de rig réel.
    rig["cameras"]["Top"]["K"] = k_top
    rig.update(status="VALIDATED", physical_use_allowed=True, source="SYN")
    _write(ready, cr.RIG, rig)
    check = _checks(cr.run_checks(ready))["rig"]
    assert check["status"] == "INVALID"
    assert "SYN" in check["detail"]


def test_weights_exactly_one_and_refine_present(ready):
    (ready / "weights/model.onnx").write_bytes(b"")
    report = cr.run_checks(ready)
    assert _checks(report)["weights"]["status"] == "INVALID"
    assert report["measurement_ready"] is False

    (ready / "weights/model.onnx").unlink()
    (ready / "build/refine").unlink()
    report = cr.run_checks(ready)
    assert _checks(report)["weights"]["status"] == "READY"
    assert _checks(report)["build.refine"]["status"] == "MISSING"
    assert report["measurement_ready"] is False

    (ready / "weights/best.pt").unlink()
    assert _checks(cr.run_checks(ready))["weights"]["status"] == "MISSING"


def test_movement_gates_are_reported_separately_from_exit_code(ready):
    limits = _read(ready, cr.LIMITS)
    limits["motion_enabled"] = False
    limits["real"]["commissioned_control_envelope"]["p08_checked"] = False
    _write(ready, cr.LIMITS, limits)
    frames = _read(ready, cr.FRAMES)
    frames["real"]["P_home_measured"] = None
    _write(ready, cr.FRAMES, frames)
    carriage = _read(ready, cr.CARRIAGE)
    carriage["real"].update(course_verified=False, x_max_m=None)
    _write(ready, cr.CARRIAGE, carriage)
    workspace = _read(ready, cr.WORKSPACE)
    workspace["real"]["path_margin"] = None
    _write(ready, cr.WORKSPACE, workspace)

    report = cr.run_checks(ready)
    checks = _checks(report)
    # Les mesures restent prêtes : le code de sortie ne dépend que d'elles.
    assert report["measurement_ready"] is True
    assert report["exit_code"] == 0
    # Le mouvement exige à la fois sa configuration et la chaîne de mesure.
    assert report["movement_config_ready"] is False
    assert report["movement_ready"] is False
    assert report["movement"]["prerequisites_ready"] is True
    assert checks["limits.motion_enabled"]["status"] == "HOLD"
    assert checks["limits.real"]["status"] == "HOLD"
    assert checks["frames.home"]["status"] == "HOLD"
    assert checks["carriage.course"]["status"] == "HOLD"
    assert checks["workspace.real"]["status"] == "HOLD"


def test_checks_are_read_only(ready):
    before = _snapshot(ready)
    report = cr.run_checks(ready)
    assert report["read_only"] is True
    assert _snapshot(ready) == before


def test_cli_json_human_and_exit_codes(ready, tmp_path, capsys):
    rc = cr.main(["--root", str(ready), "--json"])
    payload = json.loads(capsys.readouterr().out)
    assert rc == 0 and payload["exit_code"] == 0 and payload["measurement_ready"] is True

    rc = cr.main(["--root", str(ready)])
    text = capsys.readouterr().out
    assert rc == 0
    assert "Mesures (vision)" in text and "Mouvement (servos)" in text
    assert "Mesures (vision) — PRÊT" in text
    assert "Mouvement (servos) : PRÊT" in text

    empty = tmp_path / "empty"
    empty.mkdir()
    rc = cr.main(["--root", str(empty), "--json"])
    payload = json.loads(capsys.readouterr().out)
    assert rc == 1 and payload["measurement_ready"] is False
    assert payload["vision"]["blockers"]

    rc = cr.main(["--root", str(tmp_path / "absent")])
    captured = capsys.readouterr()
    assert rc == 2 and "introuvable" in captured.err
