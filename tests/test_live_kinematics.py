"""Enveloppe OA6-P09, retour IK et comparaison aux hôtes C++ OA6."""
from __future__ import annotations

import shutil
import subprocess
from pathlib import Path

import pytest

from orthoalign_live.kinematics import (check_path, encode_error, preview_pwm,
                                         scaled_pose, valid_pose, validate_test_poses,
                                         validate_trajectory)
from orthoalign_live.pose_bank import load_poses

ROOT = Path(__file__).resolve().parents[1]


@pytest.mark.parametrize("percent", [30, 65, 100])
def test_all_test_poses_and_trajectories_are_valid(percent):
    poses, tests = load_poses()
    ok, reason = validate_test_poses(percent, tests)
    assert ok, reason
    assert all(validate_trajectory(pose, percent)["valid"] for pose in poses)


def test_return_trajectory_is_absolute_inverse_order():
    poses, _ = load_poses()
    plan = validate_trajectory(poses[0], 30)
    target = scaled_pose(poses[0], 30)
    axial = [target[0], 0.0, 0.0, 0.0, 0.0, 0.0]
    assert plan["forward"] == [[0.0] * 6, axial, list(target)]
    assert plan["return"] == [list(target), axial, [0.0] * 6]
    assert plan["forward"][-1] == plan["return"][0]
    assert plan["valid"] is True
    assert plan["ik_preview"] is not None
    assert len(plan["ik_preview"]["delta_deg"]) == 6


def test_safety_envelope_rejects_bad_targets():
    assert not valid_pose([8.0, 0, 0, 0, 0, 0])
    assert not valid_pose([0, 0, 0, 0, 0, 4.0])
    assert not valid_pose([-1, 0.8, 0, 0, 0, 0])
    assert not valid_pose([0, 0, 0, 0, 0, float("nan")])
    assert encode_error([3.5, 0, 0, 0, 0, 0]) is None
    assert not check_path([0] * 6, [7, 11, 0, 0, 0, 0])[0]


def test_pwm_preview_is_derived_from_reference_nvs():
    pwm = preview_pwm((0.0, 0.0, 0.0, 0.0, 0.0, 0.0))
    assert len(pwm["ticks"]) == 6
    assert len(pwm["us"]) == 6
    assert all(550 <= value <= 2450 for value in pwm["us"])
    assert "non envoyee" in pwm["source"]


def _compile(name: str) -> Path:
    compiler = shutil.which("g++")
    if compiler is None:
        pytest.skip("g++ absent : hôte firmware non compilé")
    binary = Path("/tmp") / f"orthoalign_oa6_{name}"
    subprocess.run([
        compiler, "-std=c++17", "-O2",
        f"-I{ROOT / 'orthoalign_p09/firmware/OA6_P09'}",
        f"-I{ROOT / 'tests/firmware_oa5/stubs'}",
        str(ROOT / "tests/firmware_oa6" / f"{name}.cpp"), "-o", str(binary),
    ], check=True, capture_output=True, text=True, cwd=ROOT)
    return binary


def test_against_compiled_oa6_firmware_oracle():
    oracle = _compile("test6")
    poses, tests = load_poses()
    rows = []
    expected = []
    for percent in (30, 65, 100):
        for pose in list(tests) + list(poses):
            scaled = scaled_pose(pose, percent)
            rows.append(" ".join(f"{value:.4f}" for value in scaled))
            expected.append(valid_pose(scaled))
    result = subprocess.run([str(oracle)], input="\n".join(rows) + "\n", text=True,
                            capture_output=True, check=True)
    oracle_values = [line.split()[0] == "1" for line in result.stdout.splitlines()]
    assert len(oracle_values) == len(expected) == 126
    assert oracle_values == expected


def test_oa6_host_combo_and_watchdog():
    cycle = _compile("cycle")
    # Le cycle C++ teste 12 autotests, COMBO, rail, STOP et le watchdog.
    subprocess.run([str(cycle)], check=True, capture_output=True, text=True, cwd=ROOT)
    environment = {"WATCH": "1", **{key: value for key, value in __import__("os").environ.items()
                                     if key != "WATCH"}}
    subprocess.run([str(cycle)], check=True, capture_output=True, text=True, cwd=ROOT,
                   env=environment)
