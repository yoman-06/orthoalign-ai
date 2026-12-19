"""Tests du plan de simulation : scénario historique et fracture aléatoire."""
from __future__ import annotations

import json
import subprocess
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
SCRIPT = ROOT / "tools" / "sim_plan.py"


def _run(*args: str) -> dict:
    proc = subprocess.run(
        [sys.executable, str(SCRIPT), "--compact", *args],
        cwd=ROOT, capture_output=True, text=True, timeout=60,
    )
    assert proc.returncode == 0, proc.stderr
    return json.loads(proc.stdout)


def test_default_scenario_keeps_home_target_and_animation():
    plan = _run()
    assert plan["kind"] == "orthoalign_simulation_plan"
    assert plan["scenario"] == "transversale_home_to_gap_0p30mm"
    assert plan["random_fracture"] is False
    assert plan["initial_gap_mm"] == pytest.approx(13.018258, abs=1e-5)
    assert plan["final_gap_mm"] == pytest.approx(0.30, abs=1e-6)
    assert plan["carriage_x_mm"] == pytest.approx(8.0, abs=1e-6)
    assert plan["initial_transforms"]["T01"] == [
        [1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0],
    ]
    assert [s["action"] for s in plan["steps"]] == ["CARRIAGE_X", "P11"]
    # La plateforme finale se déplace de -4.718258 mm en X (le chariot de 8 mm).
    t02 = plan["steps"][1]["transforms"]["T02"]
    assert t02[0][3] == pytest.approx(-0.004718258, abs=1e-9)


def test_random_fracture_is_deterministic_and_realigned():
    p1 = _run("--random", "--seed", "42")
    p2 = _run("--random", "--seed", "42")
    assert p1 == p2
    assert p1["random_fracture"] is True
    assert p1["fracture_seed"] == 42
    assert p1["scenario"].endswith("seed_42")
    assert p1["initial_gap_mm"] > 0.3
    assert p1["final_gap_mm"] == pytest.approx(0.30, abs=1e-6)
    assert p1["verification"]["rel_final_error_mm"] < 1e-6
    assert p1["verification"]["rel_final_error_deg"] < 1e-6
    assert p1["platform_horn_angles_valid"] is True
    assert len(p1["servo_horn_delta_deg"]) == 6
    # La fracture initiale diffère du scénario home et le plan final n'est pas trivial.
    assert p1["initial_gap_mm"] != pytest.approx(13.018258, abs=1e-3)
    assert p1["initial_transforms"]["T02"] != p1["initial_transforms"]["T01"]
    assert p1["initial_transforms"]["T02"] != [
        [1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0],
    ]


def test_multiple_random_seeds_all_converge_to_target_gap():
    gaps = []
    for seed in (1, 7, 42, 2026, 99999):
        plan = _run("--random", "--seed", str(seed))
        assert plan["random_fracture"] is True
        assert plan["final_gap_mm"] == pytest.approx(0.30, abs=1e-6)
        assert plan["platform_horn_angles_valid"] is True
        gaps.append(plan["initial_gap_mm"])
    assert len(set(round(g, 3) for g in gaps)) > 1


def test_random_fracture_can_use_the_carriage_before_platform():
    plan = _run("--random", "--seed", "0")
    assert plan["random_fracture"] is True
    assert plan["carriage_initial_x_mm"] == pytest.approx(5.095693, abs=1e-5)
    assert plan["carriage_x_mm"] == pytest.approx(7.999693, abs=1e-5)
    assert plan["carriage_delta_x_mm"] == pytest.approx(2.904, abs=1e-3)
    assert plan["final_gap_mm"] == pytest.approx(0.30, abs=1e-6)
    assert any(step["action"] == "CARRIAGE_X" for step in plan["steps_plan"])
    assert plan["steps"][0]["transforms"]["T01"][0][3] == pytest.approx(0.007999693, abs=1e-9)


def test_random_without_seed_returns_a_seed_and_plan_ready_to_validate():
    plan = _run("--random")
    assert plan["random_fracture"] is True
    assert isinstance(plan["fracture_seed"], int)
    assert plan["final_gap_mm"] == pytest.approx(0.30, abs=1e-6)
    assert plan["current_position"] != plan["target_position"]
    assert plan["initial"]["B_T_P"] != plan["final"]["B_T_P"]
    assert set(plan["initial_transforms"]) >= {"T01", "T02", "P11", "Palonnier_translation", "P06"}
