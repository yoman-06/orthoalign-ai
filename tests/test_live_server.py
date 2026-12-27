"""API du contrôleur : dashboard, images, télémétrie, STOP et erreurs."""
from __future__ import annotations

import threading
import time

import pytest

from orthoalign_live.server import create_app
from orthoalign_live.synthetic import SyntheticController


def wait_phase(client, targets, timeout=15):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        status = client.get("/api/status").get_json()
        if status["phase"] in targets:
            return status
        if status["phase"] == "STOP":
            raise AssertionError(status["note"])
        time.sleep(0.01)
    raise AssertionError(client.get("/api/status").get_json()["phase"])


def test_dashboard_routes_and_action_guards(tmp_path):
    controller = SyntheticController(logs_root=tmp_path, fast=True)
    controller.start()
    stop = threading.Event()

    def beat():
        while not stop.wait(0.1):
            controller.touch()

    threading.Thread(target=beat, daemon=True).start()
    app = create_app(controller)
    client = app.test_client()
    try:
        status = client.get("/api/status").get_json()
        assert status["server"] == "orthoalign_live"
        assert status["synthetic"] is True
        assert status["primary_action"]["label"] == "Armer"
        assert status["devices"]["TOP"] == "SYNTHETIC-TOP"
        assert status["protocol"] == "OA6-P09"
        generation = status["generation"]

        missing_confirm = client.post("/api/action/arm", json={"ok": False, "g": generation})
        assert missing_confirm.status_code == 409
        stale = client.post("/api/action/arm", json={"ok": True, "g": generation - 1})
        assert stale.status_code == 409
        obsolete = client.post("/api/action/arm", json={"ok": True, "pct": 30, "g": generation})
        assert obsolete.status_code == 409 and "Client obsolète" in obsolete.get_json()["error"]

        launched = client.post("/api/action/arm", json={"ok": True, "g": generation,
                                                          "cls": 0, "verified": False})
        assert launched.status_code == 200 and launched.get_json()["ok"] is True
        ready = wait_phase(client, {"READY"})
        assert ready["armed"] is True

        live = client.get("/p09/live/0")
        assert live.status_code == 200 and live.content_type == "image/jpeg"
        annotated = client.get("/p09/ai/1")
        assert annotated.status_code == 200 and annotated.content_type == "image/jpeg"
        assert client.get("/api/cameras/0/live.jpg").status_code == 200

        telemetry = client.get("/api/telemetry")
        assert telemetry.status_code == 200
        payload = telemetry.get_json()
        assert payload["schema"] == "orthoalign.live.telemetry.v1"
        assert payload["sequence"] >= 1
        assert payload["source"] == "SYNTHETIC_TEST"
        assert payload["synthetic_notice"]

        health = client.get("/api/health").get_json()
        assert health["ok"] is True and health["synthetic"] is True
        assert health["protocol"] == "OA6-P09"
        assert client.get("/unknown-route").status_code == 404
        assert client.get("/stop").get_json()["ignored"] is True

        launched = client.post("/api/action/simulate", json={"ok": True,
                                                               "g": ready["generation"]})
        assert launched.status_code == 200
        out = wait_phase(client, {"OUT"})
        assert out["trajectory"]["valid"] is True
        returned = client.post("/api/action/return", json={"ok": True, "g": out["generation"]})
        assert returned.status_code == 200
        wait_phase(client, {"NEAR"})

        stopped = client.post("/api/action/stop")
        assert stopped.status_code == 200 and controller.status()["phase"] == "STOP"
        rejected = client.post("/api/action/arm", json={"ok": True,
                                                         "g": controller.status()["generation"]})
        assert rejected.status_code == 409
    finally:
        stop.set()
        controller.close()


def test_stop_endpoint_is_available_even_without_json(tmp_path):
    controller = SyntheticController(logs_root=tmp_path, fast=True)
    controller.start()
    app = create_app(controller)
    client = app.test_client()
    try:
        assert client.post("/api/action/stop").status_code == 200
        assert client.post("/api/system/stop").status_code == 200
        assert controller.status()["phase"] == "STOP"
        assert controller.status()["stop"] is True
    finally:
        controller.close()


def test_stop_endpoint_is_available_while_busy(tmp_path):
    controller = SyntheticController(logs_root=tmp_path, fast=True)
    controller.start()
    app = create_app(controller)
    client = app.test_client()
    try:
        generation = client.get("/api/status").get_json()["generation"]
        assert controller.busy.acquire(False)
        try:
            stopped = client.post("/api/action/stop", json={})
            assert stopped.status_code == 200
            assert controller.status()["phase"] == "STOP"
        finally:
            controller.busy.release()
        assert controller.status()["stop"] is True
        assert generation >= 0
    finally:
        controller.close()


def test_runtime_wiring_without_hardware(tmp_path, monkeypatch):
    from orthoalign_live.server import build_runtime
    from orthoalign_live.synthetic import SyntheticCameras, SyntheticVision
    monkeypatch.setattr("orthoalign_live.devices.detect_serial", lambda: {"device": None})
    monkeypatch.setattr("orthoalign_live.controller.LiveController._start_model_preload", lambda self: None)
    controller = build_runtime(logs_root=tmp_path, camera_pair=SyntheticCameras(), vision=SyntheticVision())
    assert controller.poses is None
    assert controller.status()["campaign"]["target_pose_source"] == "range6"
    assert controller.phase == "OFF" and not controller.link.connected
