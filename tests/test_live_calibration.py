"""Calibration S7 : table réelle, hystérésis et absence de contact."""
from __future__ import annotations

import pytest

from orthoalign_live.calibration import CalibrationError, S7Calibration


def test_table_has_13_physical_points_and_both_directions():
    cal = S7Calibration.load()
    assert len(cal.samples) == 13
    assert cal.min_deg == 120 and cal.max_deg == 180
    assert cal.near_reference_deg == 120 and cal.park_reference_deg == 180
    assert cal.min_gap_mm == 3.0
    assert cal.gap(120) == 3.0 and cal.gap(180) == 20.0
    assert cal.gap(180, "return") == 19.0
    for sample in cal.samples:
        assert cal.gap(sample.angle_deg, "approach") == pytest.approx(sample.approach_mm)
        assert cal.gap(sample.angle_deg, "return") == pytest.approx(sample.return_mm)


def test_non_linear_interpolation_and_hysteresis():
    cal = S7Calibration.load()
    assert cal.gap(172.5, "approach") == pytest.approx(17.5)
    assert cal.gap(172.5, "return") == pytest.approx(17.5)
    assert cal.gap(147.5, "approach") == pytest.approx(10.5)
    assert cal.gap(147.5, "return") == pytest.approx(9.5)
    # Une baisse d'angle est l'approche, une hausse est le retour.
    assert cal.gap_for_transition(180, 120) == pytest.approx(3.0)
    assert cal.gap_for_transition(120, 180) == pytest.approx(19.0)
    assert cal.gap_for_transition(150, 120) == pytest.approx(3.0)
    assert cal.gap_for_transition(120, 150) == pytest.approx(10.0)


def test_mechanical_gap_never_zero_and_course_mapping():
    cal = S7Calibration.load()
    assert cal.gap(120) > 0
    assert cal.gap(180, "return") > 0
    for angle in (120, 130, 140, 150, 160, 170, 180):
        assert cal.carriage_delta_mm(angle) == pytest.approx(13.0 - cal.gap(angle))
    assert cal.rail_ticks(120) == 362
    assert cal.rail_ticks(180) == 491
    assert 211 <= cal.rail_ticks(150) <= 491


def test_out_of_range_is_refused():
    cal = S7Calibration.load()
    for angle in (119.9, 180.1, float("nan")):
        with pytest.raises(CalibrationError):
            cal.gap(angle)


def test_missing_table_is_explicit(tmp_path):
    with pytest.raises(CalibrationError):
        S7Calibration.load(tmp_path / "absent.json")
