"""Use the supplied dispatcher and synthetic images. No serial I/O or webhooks."""
import threading

import numpy as np
import pytest

from orthoalign_live.range6 import load_demo
from orthoalign_live.server import create_app
from orthoalign_live.synthetic import SyntheticController
from orthoalign_live.workflows import Workflows

HEADERS = {"Origin": "http://127.0.0.1:5173", "X-Session": "a" * 32}
EVENT = "/api/range6/event"


@pytest.fixture
def bench(tmp_path, monkeypatch):
    controller = SyntheticController(logs_root=tmp_path, fast=True)
    controller.workflows = Workflows(urls={})
    cams = controller.cameras
    cams.width, cams.height, cams.fps = 960, 540, 15
    cams.stop = cams.close
    demo = load_demo()
    monkeypatch.setattr("range6.app.demo.ROOT", tmp_path)
    monkeypatch.setattr("range6.app.banc.ROOT", tmp_path)
    monkeypatch.setattr(demo, "init_models", lambda d: setattr(d, "ready", True))
    monkeypatch.setattr(demo, "open", lambda d: pytest.fail("serial must stay closed"))
    monkeypatch.setattr(demo, "initial", lambda d: "READY")
    monkeypatch.setattr(demo, "home", lambda d: "READY")

    def fracture(d):
        d.q = np.array([2., 1., 0., 0., 0., 0.])
        d.rail = 180
        return "OUT"

    def align(d):
        d.worst = np.ones((2, 3))
        d.q = np.zeros(6)
        d.rail = 120
        return "FIN"

    def measure(d, *_args):
        d.tips = np.ones((2, 3))
        d.offsets = np.zeros((2, 3))
        return np.zeros(6)

    monkeypatch.setattr(demo, "measure", measure)
    monkeypatch.setattr("range6.app.tracking.Observer.detect", lambda eye: None)
    monkeypatch.setattr(demo, "simulate", fracture)
    monkeypatch.setattr(demo, "series", align)
    client = create_app(controller).test_client()
    assert client.post("/api/profile/range6", headers=HEADERS).status_code == 409
    controller.synthetic = False  # Only the dispatch gate. All devices remain doubles.
    assert client.post("/api/profile/range6", headers=HEADERS).status_code == 200
    try:
        yield controller, client
    finally:
        controller.close()


def post(client, action, gen, ok=False):
    return client.post(EVENT, headers=HEADERS, json={"a": action, "g": gen, "ok": ok})


def complete(client, d, action, expected):
    gen = d.gen
    assert post(client, action, gen, True).status_code == 200
    assert d.busy.acquire(timeout=2)
    d.busy.release()
    assert d.phase == expected
    assert post(client, action, gen, True).status_code == 409


def test_switch_and_isolation(bench):
    c, client = bench
    d = c.range6.demo
    assert client.get("/api/status").json["alignment_profile"] == "range6"
    assert client.post(EVENT, json={"a": "beat"}).status_code == 403
    for key, value in (("Origin", "https://example.com"), ("Host", "example.com"), ("X-Session", "b"*32)):
        assert client.post(EVENT, headers={**HEADERS, key:value}, json={"a": "beat"}).status_code >= 400
    assert post(client, "arm", d.gen, True).status_code == 409
    assert client.post("/api/action/session", json={}).status_code == 409
    assert client.post("/api/profile/preset", headers=HEADERS).status_code == 404
    assert client.get("/p09/status").json["alignment_profile"] == "range6"


def test_range_cycle_and_expiry(bench):
    c, client = bench
    d = c.range6.demo
    assert post(client, "session", d.gen).status_code == 200
    assert client.post("/api/profile/preset", headers=HEADERS).status_code == 404
    assert client.get("/p09/live/0").status_code == 200
    assert client.get("/p09/live/1").status_code == 200
    old_gen = d.gen
    d.beat -= 4
    assert post(client, "arm", old_gen, True).status_code == 409
    assert post(client, "beat", 0).json["gen"] != old_gen
    assert d.busy.acquire(timeout=2)  # Automatic camera preview completes before arm.
    d.busy.release()
    assert post(client, "arm", old_gen, True).status_code == 409
    assert post(client, "arm", d.gen).status_code == 409
    complete(client, d, "arm", "READY")
    assert post(client, "simulate", d.gen).status_code == 409
    complete(client, d, "simulate", "OUT")
    assert c.workflows.plan["current_position"]
    assert c.telemetry()["commanded_transform"]
    first_plan = c.workflows.plan["plan_id"]
    complete(client, d, "reject", "OUT")
    assert c.workflows.plan["plan_id"] != first_plan
    assert "image_residual_px" in c.workflows.plan
    complete(client, d, "correct", "FIN")
    assert c.workflows.decision == "VALIDATE" and not c.workflows.active
    complete(client, d, "home", "READY")


def test_stop_busy_and_disconnect(bench):
    c, client = bench
    d = c.range6.demo
    assert post(client, "session", d.gen).status_code == 200
    gate = threading.Event()
    d.initial = lambda: gate.wait(2) and "READY"
    try:
        assert post(client, "arm", d.gen, True).json["phase"] == "BUSY"
        assert post(client, "arm", d.gen, True).status_code == 409
        assert client.post("/api/action/stop").json["ok"]
        assert d.abort.is_set()
    finally:
        gate.set()
    assert d.busy.acquire(timeout=2)
    d.busy.release()
    assert post(client, "beat", 0).json["phase"] == "STOP"
    assert post(client, "arm", d.gen, True).status_code == 409
    assert not c.workflows.active


def test_stop_before_arm_returns_to_session_start(bench):
    c, client = bench
    d = c.range6.demo
    assert post(client, "session", d.gen).status_code == 200
    assert client.post("/api/action/stop").json["ok"]
    assert c.range6.demo is None and not c.workflows.active
    assert c.phase == "OFF" and not c.abort.is_set()
    assert client.post("/api/profile/range6", headers=HEADERS).status_code == 200
    assert c.range6.demo.gen != d.gen
    assert post(client, "arm", d.gen, True).status_code == 409


def test_expired_operator_during_motion_latches_stop(bench):
    c, client = bench
    d = c.range6.demo
    assert post(client, "session", d.gen).status_code == 200
    d.armed = True
    d.beat -= 4
    assert post(client, "beat", 0).json["phase"] == "STOP"
    assert post(client, "arm", d.gen, True).status_code == 409
