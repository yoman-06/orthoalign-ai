"""Transformations 3D : groupes GLB, chaîne chariot/S7 et bielles connectées."""
from __future__ import annotations

import math

import numpy as np
import pytest

from orthoalign_live.calibration import S7Calibration
from orthoalign_live.kinematics import scaled_pose
from orthoalign_live.pose_bank import load_poses
from orthoalign_live.visual import (CARRIAGE_GROUP, S7_HORN_NAMES, S7_LINK_NAME,
                                     VisualModel)


def _apply(matrix: np.ndarray, point: np.ndarray) -> np.ndarray:
    return matrix[:3, :3] @ point + matrix[:3, 3]


def test_transforms_exist_for_all_thirty_poses_at_every_amplitude():
    visual = VisualModel()
    poses, _ = load_poses()
    names = visual.group_names()
    assert "T01" in names["chariot"] and "P11" in names["plateforme"]
    assert "T02" in names["plateforme"]
    for pose in poses:
        for percent in (30, 65, 100):
            for rail, direction in ((180.0, "return"), (120.0, "approach")):
                result = visual.transforms(scaled_pose(pose, percent), rail, direction)
                matrices = result["transforms"]
                assert len(matrices) >= 70
                assert set(["T01", "T02", "P11", "P06", "P07_chariot",
                            "Palonnier_translation"]).issubset(matrices)
                for name, matrix in matrices.items():
                    array = np.asarray(matrix, dtype=float)
                    assert array.shape == (4, 4), name
                    assert np.isfinite(array).all(), name
                    assert np.allclose(array[3], [0, 0, 0, 1]), name


def test_platform_rods_stay_attached_to_ball_joints():
    visual = VisualModel()
    ctx = visual.ctx
    q = scaled_pose(load_poses()[0][0], 30)
    mechanism = visual.cad._mechanism(q, ctx)
    current = mechanism["visual"]
    rows = ctx["rows"]
    home_platform = ctx["W_T_P_home"]
    for leg in range(6):
        horn_home = rows[leg, 2, :] * 1e-3
        ball_home = rows[leg, 3, :] * 1e-3
        ball_now = _apply(current["platform_xform"], ball_home)
        horn_now = _apply(current["horn_xforms"][leg], horn_home)
        rod = current["rod_xforms"][leg]
        assert np.linalg.norm(_apply(rod, ball_home) - ball_now) < 1e-9
        assert np.linalg.norm(_apply(rod, horn_home) - horn_now) < 1e-9
        # La distance bielle reste égale à la distance CAO.
        assert np.linalg.norm(ball_now - horn_now) == pytest.approx(
            np.linalg.norm(ball_home - horn_home), abs=1e-9)


def test_s7_link_and_horn_follow_the_calibrated_gap():
    visual = VisualModel()
    q = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    for rail, direction in ((120.0, "approach"), (180.0, "return")):
        result = visual.transforms(q, rail, direction)
        cal = S7Calibration.load()
        assert result["carriage_x_mm"] == pytest.approx(cal.carriage_delta_mm(rail, direction))
        carriage = np.asarray(result["transforms"]["T01"])
        assert carriage[0, 3] == pytest.approx((cal.nominal_cad_gap_mm - cal.gap(rail, direction)) * 1e-3)
        # P06 relie la coulisse C7 à la rotule du palonnier H7.
        link = np.asarray(result["transforms"][S7_LINK_NAME])
        assert np.isfinite(link).all()
        assert result["s7_link_cur_mm"] == pytest.approx(result["s7_link_home_mm"], abs=1e-4)
        for name in S7_HORN_NAMES:
            assert name in result["transforms"]
        # Aucun contact volontaire : jamais un jeu nul.
        assert result["s7_gap_mm"] >= 3.0


def test_carriage_translation_is_rigid_and_homogeneous():
    visual = VisualModel()
    result = visual.transforms((0, 0, 0, 0, 0, 0), 120, "approach")
    for name in CARRIAGE_GROUP:
        matrix = np.asarray(result["transforms"][name], dtype=float)
        assert matrix[0, 3] == pytest.approx(0.010)
        assert np.allclose(matrix[:3, :3], np.eye(3))
        assert np.allclose(matrix[:3, 1:3], np.array([[0, 0], [1, 0], [0, 1]]))
    assert result["s7_alpha_deg"] > 0
    assert math.isfinite(result["platform_theta_deg"][0])
