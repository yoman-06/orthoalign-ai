#!/usr/bin/env python3
"""Tests de pipeline_adapter (aucun ROS, aucun pipeline lance).

    python3 tools/test_pipeline_adapter.py
"""
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src/orthoalign_core"))

from orthoalign_core import pipeline_adapter as pa  # noqa: E402

PIPE = Path("/home/sa3d/ortho-pipeline")
TEMPLATE = PIPE / "data/demo/demo/pair.json"
IMAGES = {"Top": PIPE / "data/demo/demo/test_0001_top.jpg",
          "Side": PIPE / "data/demo/demo/test_0001_side.jpg"}
REJECTED = Path("/tmp/pipe_result_rejected.json")


def test_image_size():
    assert pa._image_size(IMAGES["Top"]) == (960, 540)
    print("  ok   taille lue sans PIL (960x540)")


def test_prepare_run():
    out = Path("/tmp/ortho_pair_test")
    pair_json = pa.prepare_run(out, TEMPLATE, IMAGES, "ROS_TEST_001", root=PIPE, stamp_ns=42)
    doc = json.loads(pair_json.read_text())
    assert doc["pair_id"] == "ROS_TEST_001"
    assert doc["views"]["Top"]["image"] == "data/demo/demo/test_0001_top.jpg"
    assert doc["views"]["Top"]["size_px"] == [960, 540]
    assert doc["views"]["Side"]["timestamp_ns"] == 42
    # K / D / B_T_C viennent du modele et ne doivent pas bouger
    ref = json.loads(TEMPLATE.read_text())
    assert doc["views"]["Top"]["K"] == ref["views"]["Top"]["K"]
    assert doc["views"]["Top"]["B_T_C"] == ref["views"]["Top"]["B_T_C"]
    print("  ok   pair.json construit, etalonnage conserve")


def test_rejected():
    result = json.loads(REJECTED.read_text())
    fields, reason = pa.result_to_error(result)
    assert fields is None and "HOLD" in reason
    print("  ok   HOLD -> pas d'erreur publiee, raison conservee")


def test_ok():
    result = {"status": "OK",
              "delta_t_B_m": [0.002, -0.001, 0.0005],
              "delta_R_B": [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]}
    fields, reason = pa.result_to_error(result, px_per_m=1000.0)
    assert reason == ""
    assert abs(fields["surge_px"] - 2.0) < 1e-9
    assert abs(fields["sway_px"] + 1.0) < 1e-9
    assert abs(fields["heave_px"] - 0.5) < 1e-9
    assert all(abs(fields[k]) < 1e-12 for k in ("roll_rad", "pitch_rad", "yaw_rad"))
    print("  ok   OK -> metres convertis en pixels")


def test_ok_rotation():
    import math
    # yaw de 90 deg : Rz(pi/2)
    c, s = 0.0, 1.0
    result = {"status": "OK", "delta_t_B_m": [0, 0, 0],
              "delta_R_B": [[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]]}
    fields, _ = pa.result_to_error(result)
    assert abs(fields["yaw_rad"] - math.pi / 2) < 1e-9
    assert abs(fields["roll_rad"]) < 1e-9 and abs(fields["pitch_rad"]) < 1e-9
    print("  ok   rotation -> rpy (Rz.Ry.Rx)")


def main():
    tests = [test_image_size, test_prepare_run, test_rejected, test_ok, test_ok_rotation]
    if not TEMPLATE.is_file() or not REJECTED.is_file():
        print("pipeline du collegue absent : tests sautes")
        return 0
    failed = 0
    for test in tests:
        try:
            test()
        except AssertionError as exc:
            failed += 1
            print(f"  FAIL {test.__name__} : {exc}")
    print()
    print("tous les tests passent" if not failed else f"{failed} test(s) en echec")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
