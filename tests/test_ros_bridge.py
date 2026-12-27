"""Pont ROS 2 : conversions SI, télémétrie et absence de commande."""
from __future__ import annotations

import math

import pytest

from orthoalign_live.ros_bridge import json_message, q_to_si, ticks_to_us


def test_pose_conversion_mm_deg_to_si():
    result = q_to_si([3.5, -2.0, 1.0, 4.0, 0.78, -1.5])
    assert result is not None
    assert result[:3] == pytest.approx((0.0035, -0.002, 0.001))
    assert result[3:] == pytest.approx((math.radians(4.0), math.radians(0.78), math.radians(-1.5)))


def test_invalid_pose_is_not_invented():
    assert q_to_si(None) is None
    assert q_to_si([0, 0, 0, 0, 0, float("nan")]) is None
    assert q_to_si([0, 0, 0, 0, 0]) is None


def test_servo_ticks_to_pwm():
    values = ticks_to_us([211, 491, 300, 300, 300, 300, 300])
    assert values is not None
    assert values[0] == pytest.approx(211 * 20000 / 4096, abs=1e-3)
    assert values[-1] == pytest.approx(300 * 20000 / 4096, abs=1e-3)
    assert ticks_to_us([0] * 6) is None


def test_json_payload_is_strict_and_has_no_nan():
    text = json_message({"angle": 120, "gap_mm": 3.0, "mesure": None})
    assert "NaN" not in text
    with pytest.raises(ValueError):
        json_message({"angle": float("nan")})
