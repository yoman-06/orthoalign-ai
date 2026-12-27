"""Cycle opérateur OA6-P09, critères dédiés et protections, sans matériel."""
from __future__ import annotations

import threading
import time

import numpy as np
import pytest

from orthoalign_live.firmware import BenchLinkError
from orthoalign_live.synthetic import SyntheticController, SyntheticLink


class Heartbeat:
    def __init__(self, controller, interval=0.1):
        self.controller = controller
        self.interval = interval
        self.stop_event = threading.Event()
        self.thread = threading.Thread(target=self._run, daemon=True)

    def start(self):
        self.controller.touch()
        self.thread.start()
        return self

    def _run(self):
        while not self.stop_event.wait(self.interval):
            self.controller.touch()

    def stop(self):
        self.stop_event.set()
        self.thread.join(timeout=1.0)


def wait_phase(controller, targets, timeout=30):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        status = controller.status()
        if status["phase"] in targets:
            return status
        if status["phase"] == "STOP" and "STOP" not in targets:
            raise AssertionError(f"STOP inattendu : {status['error']} / {status['note']}")
        time.sleep(0.01)
    raise AssertionError(f"phase {controller.status()['phase']} au lieu de {targets}")


def send(controller, command, **payload):
    controller.touch()
    status = controller.status()
    ok, message = controller.launch(command, {"ok": True, "g": status["generation"], **payload})
    assert ok, message


def make_feature(view, gap, t01x=430.0, t02x=510.0, *, lateral=0.0, angle=0.0,
                 slope_t01=0.0, slope_t02=0.0, valid=True):
    return {
        "view": view, "valid": valid, "message": "mesure de test",
        "s": [float(gap), float(lateral), float(angle)],
        "tips": [[float(t01x), 270.0], [float(t02x), 270.0]],
        "axes": [{"fragment": "T01", "slope": float(slope_t01), "intercept": 270.0},
                 {"fragment": "T02", "slope": float(slope_t02), "intercept": 270.0}],
        "confidence": 0.95, "classes": [0, 0],
    }


def features(gap, t01x=430.0, t02x=510.0, **kwargs):
    return [make_feature("TOP", gap, t01x, t02x, **kwargs),
            make_feature("SIDE", gap, t01x, t02x, **kwargs)]


class Feeder:
    """Séquence de mesures : None = échec de détection, sinon paramètres."""
    def __init__(self, controller, items):
        self.controller = controller
        self.items = list(items)
        self.index = 0

    def __call__(self):
        item = self.items[min(self.index, len(self.items) - 1)]
        self.index += 1
        if item is None:
            self.controller.features = [
                {"view": view, "valid": False, "s": None, "message": "Paire absente"}
                for view in ("TOP", "SIDE")
            ]
            return None
        self.controller.features = features(**item)
        return np.asarray([self.controller.features[0]["s"],
                           self.controller.features[1]["s"]], dtype=float)


def prepare_references(controller):
    controller.base_features = features(10.0, 500.0, 510.0)
    controller.park_features = features(80.0, 430.0, 510.0)
    controller.base = np.asarray([[10.0, 0.0, 0.0], [10.0, 0.0, 0.0]])
    controller.park = np.asarray([[80.0, 0.0, 0.0], [80.0, 0.0, 0.0]])


def test_full_cycle_and_second_cycle_without_rearm(tmp_path):
    controller = SyntheticController(logs_root=tmp_path, fast=True)
    controller.start()
    beat = Heartbeat(controller).start()
    try:
        status = controller.status()
        assert status["synthetic"] is True
        assert status["protocol"] == "OA6-P09"
        assert status["primary_action"]["label"] == "Armer"
        assert len(controller.poses.tests) == 12
        assert controller.launch("arm", {"ok": False})[0] is False
        stale_generation = controller.launch("arm", {"ok": True, "g": 999})
        assert stale_generation[0] is False
        assert "périmé" in stale_generation[1]

        obsolete = controller.launch("arm", {"ok": True, "pct": 100, "g": status["generation"]})
        assert obsolete[0] is False and "Client obsolète" in obsolete[1]

        send(controller, "arm")
        ready = wait_phase(controller, {"READY"})
        assert ready["armed"] is True
        assert ready["q"] == [0.0] * 6
        assert ready["rail"] == 180.0
        assert ready["campaign"]["base_measured"] and ready["campaign"]["park_measured"]
        assert ready["primary_action"]["label"] == "Fracture"
        assert ready["measurement_checks"]

        send(controller, "simulate")
        out = wait_phase(controller, {"OUT"})
        first_index = out["target_index"]
        assert out["target"] is not None
        assert out["trajectory"]["valid"] is True
        assert out["trajectory"]["forward"][0] == [0.0] * 6
        assert out["trajectory"]["forward"][-1] == out["target"]
        assert out["trajectory"]["return"][0] == out["target"]
        assert out["trajectory"]["return"][-1] == [0.0] * 6
        assert out["trajectory"]["return"][1] == [out["target"][0], 0.0, 0.0, 0.0, 0.0, 0.0]
        assert out["trajectory"]["return"] != [[-value for value in out["target"]]]
        assert out["primary_action"]["label"] == "Valider"
        assert out["features"] and all(item["valid"] for item in out["features"])
        assert all(item.get("step") == "Fracture" for item in out["features"])

        send(controller, "return")
        near = wait_phase(controller, {"NEAR"})
        assert near["armed"] is True
        assert near["q"] == [0.0] * 6
        assert near["rail"] == 120.0
        assert near["campaign"]["cycles"] == 1
        assert near["primary_action"]["label"] == "Fracture"
        assert near["residual"] is not None and near["residual"]["available"] is True
        # Aucun réarmement : le cycle suivant part directement de NEAR.
        send(controller, "simulate")
        second = wait_phase(controller, {"OUT"})
        assert second["target_index"] != first_index
        send(controller, "return")
        final = wait_phase(controller, {"NEAR"})
        assert final["campaign"]["cycles"] == 2
        assert final["armed"] is True
        assert final["residual"] is not None

        telemetry = controller.telemetry()
        assert telemetry["source"] == "SYNTHETIC_TEST"
        assert telemetry["schema"] == "orthoalign.live.telemetry.v1"
        assert telemetry["commanded_transform"] is not None
        assert "P11" in telemetry["commanded_transform"]["transforms"]
        assert telemetry["synthetic_notice"]

        controller.request_stop()
        stopped = controller.status()
        assert stopped["phase"] == "STOP"
        assert stopped["primary_action"] is None
        assert controller.launch("arm", {"ok": True})[0] is False
    finally:
        beat.stop()
        controller.close()


def test_heartbeat_camera_and_busy_protections(tmp_path):
    controller = SyntheticController(logs_root=tmp_path, fast=True)
    controller.start()
    try:
        with pytest.raises(BenchLinkError, match="déconnecté"):
            controller.check()
        controller.touch()
        controller.check()
        controller.cameras.live = lambda: False  # type: ignore[method-assign]
        with pytest.raises(BenchLinkError, match="caméras"):
            controller.check()
        controller.cameras.live = lambda: True  # type: ignore[method-assign]
        controller.touch()
        assert controller.busy.acquire(False)
        try:
            ok, message = controller.launch("arm", {"ok": True})
            assert ok is False and "opération en cours" in message
        finally:
            controller.busy.release()
        controller.vision.status = lambda: {"ready": False, "backend": "test"}  # type: ignore[method-assign]
        ok, message = controller.launch("arm", {"ok": True})
        assert ok is False and "modèle" in message
    finally:
        controller.close()


def test_retraction_median_accepts_noisy_but_rejects_camera_and_mask_errors(tmp_path):
    controller = SyntheticController(logs_root=tmp_path, fast=True)
    beat = Heartbeat(controller).start()
    prepare_references(controller)
    noisy = [
        {"gap": 80.1, "t01x": 430.2, "t02x": 509.9},
        {"gap": 79.9, "t01x": 429.8, "t02x": 510.1},
        {"gap": 80.0, "t01x": 430.0, "t02x": 510.0},
    ]
    controller._measure = Feeder(controller, noisy)  # type: ignore[method-assign]
    result = controller._observe("Retrait")
    assert result is not None
    assert controller.features[0]["step"] == "Retrait"
    assert controller.features[0]["aggregated"] == 3

    controller._measure = Feeder(controller,  # type: ignore[method-assign]
                                 [{"gap": 82.0, "t01x": 440.0, "t02x": 522.0}])
    assert controller._observe("Retrait") is None
    assert "T02" in controller.note

    controller._measure = Feeder(controller,  # type: ignore[method-assign]
                                 [{"gap": 80.0, "t01x": 430.0, "t02x": 510.0,
                                   "slope_t01": 0.30}])
    assert controller._observe("Retrait") is None
    assert "axe T01" in controller.note
    beat.stop()
    controller.close()


def test_median_rejects_one_outlier_and_final_residual_never_blocks(tmp_path):
    controller = SyntheticController(logs_root=tmp_path, fast=True)
    beat = Heartbeat(controller).start()
    prepare_references(controller)
    controller._measure = Feeder(controller, [  # type: ignore[method-assign]
        {"gap": 80.0, "t01x": 430.0},
        {"gap": 200.0, "t01x": 310.0},
        {"gap": 80.0, "t01x": 430.0},
    ])
    result = controller._observe("Retrait")
    assert result is not None
    assert controller.features[0]["aggregated"] in (2, 3)

    original = controller._observe
    def fake_observe(kind):
        if kind != "Bilan":
            return original(kind)
        controller.features = features(10.0, 500.0, 510.0, lateral=7.0, angle=4.0)
        return np.asarray([[10.0, 7.0, 4.0], [10.0, 7.0, 4.0]])
    controller._observe = fake_observe  # type: ignore[method-assign]
    phase = controller._final()
    assert phase == "NEAR"
    assert controller.residual is not None and controller.residual["available"]
    assert controller.residual["views"][0]["delta"]["lateral_px"] == pytest.approx(7.0)
    assert controller.residual["views"][0]["delta"]["angle_deg"] == pytest.approx(4.0)
    beat.stop()
    controller.close()


def test_missing_detection_and_frozen_view_are_refused(tmp_path):
    controller = SyntheticController(logs_root=tmp_path, fast=True)
    beat = Heartbeat(controller).start()
    controller._measure = Feeder(controller, [None])  # type: ignore[method-assign]
    assert controller._observe("Fracture") is None
    assert "Masque" in controller.note or "Paire" in controller.note
    beat.stop()
    controller.close()

    frozen = SyntheticController(logs_root=tmp_path / "frozen", fast=True)
    frozen.start()
    frozen_beat = Heartbeat(frozen).start()
    try:
        frozen.phase = "READY"
        frozen.armed = True
        frozen.rail = 180.0
        def no_frame():
            raise RuntimeError("vue figée")
        frozen.cameras.snapshot = no_frame  # type: ignore[method-assign]
        frozen.touch()
        ok, message = frozen.launch("simulate", {"ok": True, "g": frozen.status()["generation"]})
        assert ok, message
        stopped = wait_phase(frozen, {"STOP"})
        assert "figée" in stopped["note"]
    finally:
        frozen_beat.stop()
        frozen.close()


def test_guard_and_stop_protect_an_armed_bank(tmp_path):
    controller = SyntheticController(logs_root=tmp_path, fast=True)
    controller.start()
    beat = Heartbeat(controller).start()
    try:
        send(controller, "arm")
        wait_phase(controller, {"READY"})
        beat.stop()
        stopped = wait_phase(controller, {"STOP"}, timeout=8)
        assert "heartbeat" in stopped["note"] or "Liaison perdue" in stopped["note"]
    finally:
        beat.stop()
        controller.close()


def test_synthetic_combo_requires_home_and_rail():
    poses = []
    link = SyntheticLink(on_pose=lambda q, ticks, rail: poses.append(list(q)),
                         step_delay=0, rail_delay=0, combo_delay=0, steps=2)
    link.open()
    link.armed = True
    with pytest.raises(BenchLinkError, match="HOME"):
        link.q = np.ones(6)
        link.move((0.0,) * 6, combo=True)
    with pytest.raises(BenchLinkError, match="rail"):
        link.q = np.zeros(6)
        link.rail = 120.0
        link.move((0.0,) * 6, combo=True)
    poses.clear()
    link.rail = 180.0
    link.q = np.zeros(6)
    result = link.move((0.0,) * 6, combo=True)
    assert result.tolist() == [0.0] * 6
    assert len(poses) == 241
    assert poses[-1] == [0.0] * 6


def test_three_presets_freeze_reload_and_resume(tmp_path):
    import json
    from orthoalign_live.pose_bank import DEFAULT_PRESETS

    controller = SyntheticController(logs_root=tmp_path, fast=True)
    config = tmp_path / "presets.json"
    controller.poses.presets_path = config
    doc = json.loads(DEFAULT_PRESETS.read_text())
    config.write_text(json.dumps(doc))
    controller.start()
    beat = Heartbeat(controller).start()
    try:
        send(controller, "arm")
        assert wait_phase(controller, {"READY"})["campaign"]["total"] == 3
        config.write_text("{}")
        assert not controller.launch("simulate", {"ok": True})[0]
        assert controller.phase == "READY" and controller.poses.remaining() == 3
        ids = []
        for cycle in range(3):
            for row in doc["fractures"]:
                row["alignment"] = [0.1, row["id"] / 10, 0, cycle / 10, 0, 0]
            config.write_text(json.dumps(doc))
            send(controller, "simulate")
            status = wait_phase(controller, {"OUT"})
            preset = status["campaign"]["preset"]
            ids.append(preset["id"])
            assert preset == doc["fractures"][preset["id"] - 1]
            assert status["target"] == preset["fracture"]
            assert status["trajectory"]["return"][-1] == preset["alignment"]
            config.write_text("{}")
            observe = controller._observe
            if cycle == 0:
                controller._observe = lambda kind: None
            send(controller, "return")
            if cycle == 0:
                assert wait_phase(controller, {"REST"})["rail"] == 180
                controller._observe = observe
                send(controller, "resume")
            final = wait_phase(controller, {"NEAR"})
            assert final["q"] == pytest.approx(preset["alignment"])
            assert final["rail"] == 120
            assert controller.poses.history()[-1]["return"][-1] == preset["alignment"]
        assert sorted(ids) == [1, 2, 3]
    finally:
        beat.stop()
        controller.close()
