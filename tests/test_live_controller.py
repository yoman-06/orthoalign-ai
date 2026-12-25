"""Cycle opérateur OA5-S7B en simulation explicite, sans matériel."""
from __future__ import annotations

import threading
import time

import numpy as np
import pytest

from orthoalign_live.firmware import BenchLinkError
from orthoalign_live.synthetic import SyntheticController


class Heartbeat:
    def __init__(self, controller, interval=0.1):
        self.controller = controller
        self.interval = interval
        self.stop_event = threading.Event()
        self.thread = threading.Thread(target=self._run, daemon=True)

    def start(self):
        self.thread.start()
        return self

    def _run(self):
        while not self.stop_event.wait(self.interval):
            self.controller.touch()

    def stop(self):
        self.stop_event.set()
        self.thread.join(timeout=1.0)


def wait_phase(controller, targets, timeout=15):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        status = controller.status()
        if status["phase"] in targets:
            return status
        if status["phase"] == "STOP":
            raise AssertionError(f"STOP inattendu : {status['error']} / {status['note']}")
        time.sleep(0.01)
    raise AssertionError(f"phase {controller.status()['phase']} au lieu de {targets}")


def send(controller, command, **payload):
    controller.touch()
    status = controller.status()
    ok, message = controller.launch(command, {"ok": True, "g": status["generation"], **payload})
    assert ok, message


def test_full_cycle_and_second_cycle_without_rearm(tmp_path):
    controller = SyntheticController(logs_root=tmp_path, fast=True)
    controller.start()
    beat = Heartbeat(controller).start()
    try:
        status = controller.status()
        assert status["synthetic"] is True
        assert status["protocol"] == "OA5-S7B"
        assert status["primary_action"]["label"] == "Armer"
        assert controller.launch("arm", {"ok": False, "pct": 30})[0] is False
        stale_generation = controller.launch("arm", {"ok": True, "pct": 30, "g": 999})
        assert stale_generation[0] is False
        assert "périmé" in stale_generation[1]

        send(controller, "arm", pct=30)
        ready = wait_phase(controller, {"READY"})
        assert ready["armed"] is True
        assert ready["q"] == [0.0] * 6
        assert ready["rail"] == 180.0
        assert ready["campaign"]["base_measured"] and ready["campaign"]["park_measured"]
        assert ready["primary_action"]["label"] == "Simuler une fracture"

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
        assert out["primary_action"]["label"] == "Valider le retour IK"
        assert out["features"] and all(item["valid"] for item in out["features"])

        send(controller, "return")
        near = wait_phase(controller, {"NEAR"})
        assert near["armed"] is True
        assert near["q"] == [0.0] * 6
        assert near["rail"] == 120.0
        assert near["campaign"]["cycles"] == 1
        assert near["primary_action"]["label"] == "Simuler une fracture"
        # Aucun réarmement : le cycle suivant part directement de NEAR.
        send(controller, "simulate")
        second = wait_phase(controller, {"OUT"})
        assert second["target_index"] != first_index
        send(controller, "return")
        final = wait_phase(controller, {"NEAR"})
        assert final["campaign"]["cycles"] == 2
        assert final["armed"] is True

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
        assert controller.launch("arm", {"ok": True, "pct": 30})[0] is False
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
            ok, message = controller.launch("arm", {"ok": True, "pct": 30})
            assert ok is False and "opération en cours" in message
        finally:
            controller.busy.release()
        controller.vision.status = lambda: {"ready": False, "backend": "test"}  # type: ignore[method-assign]
        ok, message = controller.launch("arm", {"ok": True, "pct": 30})
        assert ok is False and "modèle" in message
    finally:
        controller.close()


def test_unstable_detection_requires_two_concordant_measures(tmp_path):
    controller = SyntheticController(logs_root=tmp_path, fast=True)
    controller.touch()
    reference = np.array([[10.0, 0.0, 0.0], [10.0, 0.0, 0.0]])
    shifted = np.array([[60.0, 20.0, 5.0], [60.0, 20.0, 5.0]])
    calls = {"n": 0}

    def sequence(values):
        def measure():
            value = values[min(calls["n"], len(values) - 1)]
            calls["n"] += 1
            return value
        return measure

    controller._measure = sequence([None, reference, reference])  # type: ignore[method-assign]
    assert np.allclose(controller._observe("Proximité"), reference)
    calls["n"] = 0
    controller._measure = sequence([shifted, shifted, shifted, shifted])  # type: ignore[method-assign]
    controller.base = reference
    assert controller._observe("Proximité") is None
    calls["n"] = 0
    controller.park = np.array([[80.0, 0.0, 0.0], [80.0, 0.0, 0.0]])
    controller._measure = sequence([controller.park, shifted, controller.park, controller.park])  # type: ignore[method-assign]
    assert np.allclose(controller._observe("Retrait"), controller.park)
    controller.close()
