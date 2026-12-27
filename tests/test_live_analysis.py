"""Analyse SEG + OpenCV sur les images de démonstration du dépôt (sans caméra)."""
from __future__ import annotations

import cv2
import pytest

from orthoalign_live.accelerate import SegmentationRuntime
from orthoalign_live.analysis import analyze
from orthoalign_live.performance import DEMO


@pytest.mark.skipif(not (DEMO / "test_0001_top.jpg").is_file(), reason="images de démonstration absentes")
def test_seg_and_opencv_measure_a_pair_in_both_views():
    runtime = SegmentationRuntime()
    try:
        status = runtime.preload(warmup=False)
        assert status["ready"], status.get("error")
        for view in ("TOP", "SIDE"):
            image = cv2.imread(str(DEMO / f"test_0001_{view.lower()}.jpg"))
            assert image is not None
            outcome = analyze(image, image, view, runtime)
            assert outcome.valid, outcome.message
            assert outcome.features and len(outcome.features) == 3
            assert len(outcome.tips) == 2
            assert outcome.confidence is not None and outcome.confidence > 0.5
            assert outcome.as_dict()["s"] == outcome.features
            assert outcome.as_dict()["method"] == "SEG+OpenCV"
            assert "px" in outcome.message and "angle" in outcome.message
            assert "vis" not in outcome.message.lower()
        import numpy as np
        blank = np.zeros((540, 960, 3), dtype=np.uint8)
        missing = analyze(blank, blank, "TOP", runtime)
        assert missing.valid is False
        assert missing.method in ("mesure invalide", "SEG+OpenCV partiel")
        assert "Paire absente" in missing.message or "Masque partiel" in missing.message
    finally:
        runtime.close()
