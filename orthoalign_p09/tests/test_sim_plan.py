"""Tests du plan de simulation de repli (sans fracture aléatoire)."""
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
    assert plan["fracture_seed"] is None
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


def test_random_fracture_option_is_removed():
    proc = subprocess.run(
        [sys.executable, str(SCRIPT), "--compact", "--random"],
        cwd=ROOT, capture_output=True, text=True, timeout=30,
    )
    assert proc.returncode != 0
    assert "unrecognized arguments" in proc.stderr.lower() or "random" in proc.stderr.lower()
