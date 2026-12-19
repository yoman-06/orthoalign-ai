"""Tests du pont mesure réelle -> twin (sans ROS, sans pipeline)."""
from __future__ import annotations

import json
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from orthoalign_core import measurement_bridge as mb  # noqa: E402

EXAMPLES = ROOT.parents[1] / "orthoalign_p09" / "schemas" / "examples"


def _load_example(name: str) -> dict:
    return json.loads((EXAMPLES / name).read_text())


def _make_run(tmp_path: Path, result: dict, command: dict,
              diagnostic: dict | None = None, candidates: dict | None = None,
              pair: dict | None = None, name: str = "20261218_120000_test") -> Path:
    run = tmp_path / name
    run.mkdir(parents=True, exist_ok=True)
    (run / "result.json").write_text(json.dumps(result))
    (run / "command.json").write_text(json.dumps(command))
    if diagnostic is not None:
        (run / "diagnostic.json").write_text(json.dumps(diagnostic))
    if candidates is not None:
        (run / "candidates.json").write_text(json.dumps(candidates))
    if pair is not None:
        (run / "pair.json").write_text(json.dumps(pair))
    return run


def _p11_fixture() -> tuple[dict, dict]:
    result = _load_example("result.valid_syn.json")
    result["status"] = "OK"
    result["source"] = "REAL"
    command = _load_example("command.valid_p11.json")
    command["status"] = "PROPOSAL"
    command["source"] = "REAL"
    command["admissible"] = True
    return result, command


def test_p11_plan_is_ready_and_maps_real_values(tmp_path):
    result, command = _p11_fixture()
    run = _make_run(tmp_path, result, command,
                    candidates={"hypotheses": [{"mount_deg": [0, 180]}]})
    measurement = mb.evaluate_run(run, session_id="S-1", plan_id="P-REAL-1")

    assert measurement["plan_ready"] is True
    assert measurement["status"] == "PROPOSAL"
    assert measurement["action"] == "P11"
    assert measurement["plan_status"] == "PENDING"
    plan = measurement["plan"]
    assert plan["kind"] == "orthoalign_real_plan"
    assert plan["mode"] == "real"
    assert plan["source"] == "REAL"
    assert plan["source_label"] == "MESURE RÉELLE"
    assert plan["mount_roll_deg"] == 180
    assert plan["plan_id"] == "P-REAL-1"
    assert plan["session_id"] == "S-1"
    assert plan["class_name"] == "transversale"
    assert plan["admissible"] is True

    # Positions absolues de la plateforme, en mm et degrés.
    assert plan["current_position"]["x"] == pytest.approx(-152.0)
    assert plan["target_position"]["x"] == pytest.approx(-149.9997, abs=1e-3)
    assert plan["target_position"]["roll"] == pytest.approx(1.0, abs=1e-3)
    # Mouvement = delta M4 (m -> mm), pas le mouvement du chariot.
    assert plan["proposed_movement"]["delta_x"] == pytest.approx(2.000271, abs=1e-5)
    assert plan["proposed_movement"]["delta_yaw"] == pytest.approx(0.8, abs=1e-3)
    assert plan["carriage_x_mm"] == 0.0
    # Deltas servos dans l'ordre S0..S5.
    assert plan["servo_horn_delta_deg"][0] == pytest.approx(5.4178908, abs=1e-5)
    assert plan["servo_deltas"]["S5"] == pytest.approx(-18.8825796, abs=1e-5)
    assert plan["steps"] == []
    assert plan["platform_horn_angles_valid"] is True
    assert plan["poses_available"] is True


def test_wf2_payload_for_ready_plan(tmp_path):
    result, command = _p11_fixture()
    run = _make_run(tmp_path, result, command)
    measurement = mb.evaluate_run(run, session_id="S-1", plan_id="P-REAL-1")
    payload = mb.build_wf2_payload(measurement, timestamp="2026-12-18T12:00:00Z")

    assert payload["event"] == "CORRECTION_PLAN_PENDING"
    assert payload["session_id"] == "S-1"
    assert payload["plan_id"] == "P-REAL-1"
    assert payload["plan_status"] == "PENDING"
    assert payload["mode"] == "real"
    assert payload["source"] == "REAL"
    assert payload["action"] == "P11"
    assert payload["servo_deltas"]["S0"] == pytest.approx(5.4178908, abs=1e-5)
    assert payload["target_position"]["x"] == pytest.approx(-149.9997, abs=1e-3)


def test_carriage_plan_uses_carriage_delta(tmp_path):
    result = _load_example("result.valid_syn.json")
    result["status"] = "OK"
    result["source"] = "REAL"
    command = _load_example("command.valid_carriage.json")
    command["status"] = "PROPOSAL"
    command["source"] = "REAL"
    command["admissible"] = True
    run = _make_run(tmp_path, result, command)
    measurement = mb.evaluate_run(run)

    assert measurement["plan_ready"] is True
    assert measurement["action"] == "CARRIAGE_X"
    plan = measurement["plan"]
    assert plan["carriage_x_mm"] == pytest.approx(-10.0)
    assert plan["proposed_movement"]["delta_x"] == pytest.approx(-10.0)
    assert plan["proposed_movement"]["delta_y"] == 0.0
    assert plan["servo_horn_delta_deg"] == []
    assert plan["servo_deltas"] == {}
    assert plan["platform_horn_angles_valid"] is False


def test_hold_is_not_a_ready_plan(tmp_path):
    result = _load_example("result.valid_rejected.json")
    command = _load_example("command.valid_hold.json")
    run = _make_run(tmp_path, result, command)
    measurement = mb.evaluate_run(run)

    assert measurement["plan_ready"] is False
    assert measurement["admissible"] is False
    assert measurement["action"] == "HOLD"
    assert measurement["plan_status"] == "REJECTED"
    assert measurement["reason"] == "données périmées"
    plan = measurement["plan"]
    assert plan["admissible"] is False
    assert plan["plan_status"] == "REJECTED"
    assert plan["proposed_movement"] == {
        "delta_x": 0.0, "delta_y": 0.0, "delta_z": 0.0,
        "delta_yaw": 0.0, "delta_pitch": 0.0, "delta_roll": 0.0,
    }
    assert plan["servo_horn_delta_deg"] == []
    with pytest.raises(mb.MeasurementBridgeError):
        mb.build_wf2_payload(measurement)


def test_real_hold_with_diagnostic_still_exposes_reason_and_limits(tmp_path):
    result = _load_example("result.valid_syn.json")
    result["status"] = "REJECTED"
    result["source"] = "REAL"
    result["pair_id"] = "P-REAL"
    result["B_T_P"] = None
    result["B_T_P_star"] = None
    result["delta_t_B_m"] = None
    result["delta_R_B"] = None
    result["reason"] = "conditionnement trop élevé"
    command = _load_example("command.valid_hold.json")
    command["pair_id"] = "P-REAL"
    command["source"] = "REAL"
    command["reason"] = "conditionnement trop élevé"
    diagnostic = {
        "diagnostic_xyz_mm_rpy_deg": [1.0, 2.0, 3.0, 0.1, 0.2, 0.3],
        "targets": {"B_T_P": None, "B_T_P_star": None},
    }
    run = _make_run(tmp_path, result, command, diagnostic=diagnostic)
    measurement = mb.evaluate_run(run)

    assert measurement["plan_ready"] is False
    assert measurement["plan_status"] == "REJECTED"
    assert measurement["diagnostic"]["delta_xyz_mm_rpy_deg"] == [1.0, 2.0, 3.0, 0.1, 0.2, 0.3]
    assert measurement["plan"]["poses_available"] is False
    assert measurement["plan"]["current_position"]["x"] == 0.0


def test_ok_without_poses_is_not_executable(tmp_path):
    result, command = _p11_fixture()
    result["B_T_P"] = None
    result["B_T_P_star"] = None
    run = _make_run(tmp_path, result, command)
    measurement = mb.evaluate_run(run)

    assert measurement["plan_ready"] is False
    assert measurement["action"] == "P11"
    assert measurement["plan"]["poses_available"] is False
    assert measurement["plan"]["plan_status"] == "HOLD"


def test_pair_id_mismatch_is_rejected(tmp_path):
    result, command = _p11_fixture()
    command["pair_id"] = "AUTRE-PAIR"
    run = _make_run(tmp_path, result, command)
    with pytest.raises(mb.MeasurementBridgeError):
        mb.evaluate_run(run)


def test_missing_artifacts_are_explicit(tmp_path):
    run = tmp_path / "empty"
    run.mkdir()
    with pytest.raises(mb.MeasurementBridgeError):
        mb.load_artifacts(run)


def test_latest_run_selection(tmp_path):
    r1, c1 = _p11_fixture()
    _make_run(tmp_path, r1, c1, name="20261218_100000_first")
    _make_run(tmp_path, r1, c1, name="20261218_110000_second")
    assert mb.resolve_run_dir(None, tmp_path).name == "20261218_110000_second"
    assert mb.resolve_run_dir("20261218_100000_first", tmp_path).name == "20261218_100000_first"


def test_cli_json_and_require_plan(tmp_path, capsys):
    result, command = _p11_fixture()
    run = _make_run(tmp_path, result, command)
    assert mb.main(["--run-dir", str(run), "--json"]) == 0
    payload = json.loads(capsys.readouterr().out)
    assert payload["plan_ready"] is True

    r2 = _load_example("result.valid_rejected.json")
    c2 = _load_example("command.valid_hold.json")
    hold = _make_run(tmp_path, r2, c2, name="20261218_120001_hold")
    assert mb.main(["--run-dir", str(hold), "--require-plan"]) == 3
    capsys.readouterr()
