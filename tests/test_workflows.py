"""Workflow contract, transport and operator decisions. No devices or internet."""
import threading
import time
import json
from unittest.mock import Mock

import pytest

from orthoalign_live.server import create_app
from orthoalign_live.synthetic import SyntheticController
from orthoalign_live.workflows import CHANNELS, Workflows, callback_app


@pytest.fixture
def flow(monkeypatch):
    sent = []
    def post(url, json, **kwargs):
        sent.append((url, json))
        return Mock(status_code=202, json=lambda: {})
    monkeypatch.setattr("orthoalign_live.workflows.requests.post", post)
    wf = Workflows(urls={k: k for k in CHANNELS})
    yield wf, sent
    wf.close()


def test_wf1_callbacks_and_resume(flow):
    wf, sent = flow
    client = callback_app(wf, "token").test_client()
    url = "/api/webhook/wf1"
    headers = {"Authorization": "Bearer token"}
    def receive(**fields):
        return client.post(url, headers=headers, json=dict(session_id="ORTHO-001", **fields)).status_code
    assert client.post("/api/action/arm", json={"ok": True}).status_code == 404
    assert client.post(url, json={}).status_code == 403
    wf.start()
    cams = [{"role": role, "connected": True, "frames": 40, "fps_measured": 14.8,
             "age_s": 0.02} for role in ["TOP", "SIDE"]]
    wf.observe({"cameras": cams})
    wf.outbox.join()
    assert len(sent) == 1 and sent[0][1]["event_type"] == "SESSION_STARTED"
    assert receive(event_type="SESSION_STARTED", session_status="INITIALIZED") == 200
    for role in wf.streams:
        wf.streams[role]["tick"] -= 4
    cams[0]["frames"] += 4
    wf.observe({"cameras": cams})
    cams[1]["age_s"] = 2
    wf.observe({"cameras": cams})
    wf.observe({"cameras": cams})
    assert receive(event_type="ACQUISITION_ERROR", stream_id="VIDEO-002", error_id="ERR-1",
                   stream_status="ERROR") == 200
    cams[1]["age_s"] = .02
    wf.observe({"cameras": cams})
    wf.outbox.join()
    assert [d["event_type"] for _, d in sent[1:]] == ["ACQUISITION_STARTED"] * 2 + [
        "ACQUISITION_UPDATED"] * 2 + ["ACQUISITION_ERROR", "ACQUISITION_RESUMED"]
    assert sent[3][1]["frames_received"] == 4
    assert sent[-1][1]["error_id"] == "ERR-1"
    assert wf.status()["acquisition"]["SIDE"]["stream_status"] == "ERROR"
    assert receive(event_type="ACQUISITION_RESUMED", stream_id="VIDEO-002", error_id="old") == 409
    assert receive(event_type="ACQUISITION_RESUMED", stream_id="VIDEO-002", error_id="ERR-1",
                   acquisition_status="RESUMED", stream_status="ACTIVE") == 200
    assert wf.status()["acquisition"]["SIDE"]["acquisition_status"] == "RESUMED"
    assert not wf.receive("WF1", {"session_id": "old", "session_status": "COMPLETED"})
    wf.finish("CANCELLED")
    assert receive(session_status="COMPLETED", acquisition_status="COMPLETED") == 200
    assert wf.status()["session"]["session_status"] == "COMPLETED"


def test_single_callback_route(flow):
    wf, sent = flow
    client = callback_app(wf).test_client()
    wf.start()
    def reply(**values):
        return client.post("/api/webhook", json=[dict(session_id="s", **values)]).status_code
    assert reply(event_type="SESSION_STARTED", session_status="INITIALIZED") == 200
    wf.propose([0] * 6, [1] * 6)
    plan = dict(wf.plan, session_id="s")
    assert reply(payload=dict(event="CORRECTION_PLAN_PENDING", plan=plan)) == 200
    assert reply(event="FINAL_VALIDATION", final_status="OK") == 409
    wf.decide("VALIDATE")
    wf.finish("SUCCESS", [1] * 6)
    assert reply(event="RECALCULATION_REQUEST", failed_axes=[{"axis": "X"}]) == 200
    assert wf.status()["validation"]["RECALCULATION_REQUEST"]["failed_axes"][0]["axis"] == "X"
    assert reply(session_status="COMPLETED") == 200
    assert not wf.active


def test_decision_never_triggers_motion_from_webhook(flow):
    wf, sent = flow
    wf.start()
    assert wf.receive("WF1", dict(event_type="SESSION_STARTED", session_id="s", session_status="INITIALIZED"))
    wf.propose([1, 2, 3, 0, 0, 0], [0] * 6)
    plan = wf.status()["plan"]
    assert plan["proposed_movement"]["delta_y"] == -2
    assert wf.receive("WF2", dict(payload=dict(event="CORRECTION_PLAN_PENDING",
                                              plan=dict(plan, session_id="s"))))
    assert wf.receive("WF2_TWIN", dict(session_id="s", plan_id=plan["plan_id"],
                                      event="HUMAN_DECISION", decision="VALIDATE"))
    assert wf.decision == ""
    wf.decide("VALIDATE")
    wf.finish("SUCCESS", [0] * 6)
    wf.outbox.join()
    assert [channel for channel, _ in sent] == ["WF1", "WF2", "WF2_TWIN", "WF3", "WF1", "WF4"]
    assert sent[3][1]["actual_position"] is None
    assert sent[-1][1]["event"] == "FINAL_CORRECTION_COMPLETED"
    assert wf.receive("WF3", dict(session_id="s", event="FINAL_VALIDATION", final_status="OK"))
    assert wf.status()["validation"]["FINAL_VALIDATION"]["final_status"] == "OK"


def test_reject_remeasures_and_cancel_locks(tmp_path):
    controller = SyntheticController(logs_root=tmp_path, fast=True)
    controller.workflows = Workflows(synthetic=True, urls={})
    controller.start()
    client = create_app(controller).test_client()
    done = threading.Event()

    def beat():
        while not done.wait(.1):
            controller.touch()

    threading.Thread(target=beat, daemon=True).start()

    def status():
        return client.get("/api/status").get_json()

    def send(command, **fields):
        return client.post("/api/action/" + command, json=dict(g=status()["generation"],
                           ok=True, **fields)).status_code

    def wait(phase):
        until = time.monotonic() + 30
        while time.monotonic() < until:
            data = status()
            if not data["busy"] and data["phase"] == phase:
                return data
            time.sleep(.04)
        pytest.fail(str(data["note"]))

    try:
        assert send("arm") == 409
        assert send("session") == 200
        assert send("arm") == 200
        wait("READY")
        assert send("simulate") == 200
        first = wait("OUT")
        old_id = first["workflows"]["plan"]["plan_id"]
        assert send("reject", plan_id=old_id) == 200
        second = wait("OUT")
        assert second["workflows"]["plan"]["plan_id"] != old_id
        assert second["q"] == first["q"] and second["rail"] == first["rail"]
        assert send("return", plan_id=old_id) == 409
        assert send("cancel") == 200
        stopped = status()
        assert stopped["phase"] == "STOP" and not stopped["workflows"]["active"]
        assert stopped["workflows"]["decision"] == "CANCEL"
        assert controller.link.raw_stopped
    finally:
        done.set()
        controller.close()


def test_session_jsonl_isolated_and_persistent(tmp_path, monkeypatch):
    from orthoalign_live.workflows import SessionStore
    sent = []
    monkeypatch.setattr("orthoalign_live.workflows.requests.post",
                        lambda url, json, **kw: sent.append(json) or Mock(status_code=202, json=lambda: {}))
    store = SessionStore(tmp_path / "sessions")
    for sid in ("HAFSA-001", "HAFSA-002"):
        wf = Workflows(urls={"WF1": "mock"}, store=store)
        wf.start()
        wf.outbox.join()
        start_payload = sent.pop()
        start_payload["session_id"] = sid
        assert wf.receive("WF1", dict(event_type="SESSION_STARTED", session_id=sid,
                                      session_status="INITIALIZED"))
        wf.propose([0] * 6, [1] * 6)
        wf.finish("CANCELLED")
        wf.outbox.join()
        wf.close()
        path = tmp_path / "sessions" / f"{wf.session_id}.jsonl"
        rows = [json.loads(line) for line in path.read_text().splitlines()]
        assert rows[0]["payload"]["event_type"] == "SESSION_STARTED"
        assert rows and all(row["payload"].get("session_id", sid) == sid for row in rows)
        assert any(row["direction"] == "incoming" and
                   row["payload"]["session_status"] == "INITIALIZED" for row in rows)
    assert len(list((tmp_path / "sessions").glob("ORTHO-????????-*.jsonl"))) == 2


def test_restart_acquisition_after_operator_stop_and_firmware_fault(tmp_path):
    controller = SyntheticController(logs_root=tmp_path, fast=True)
    controller.workflows = Workflows(synthetic=True, urls={})
    client = create_app(controller).test_client()
    post = lambda action: client.post("/api/action/" + action, json={})
    try:
        assert post("session").status_code == 200
        first = controller.workflows.session_id
        assert post("stop").status_code == 200
        assert controller.phase == "OFF" and not controller.workflows.active
        assert not controller.link.raw_stopped
        assert post("session").status_code == 200
        assert controller.workflows.session_id != first
        controller.request_stop("OA6 FAULT")
        assert post("session").status_code == 200
        assert controller.workflows.active and controller.abort.is_set()
        assert client.post("/api/action/arm", json={"ok": True}).status_code == 409
        assert post("stop").status_code == 200
        assert not controller.workflows.active and controller.last_error == "OA6 FAULT"
    finally:
        controller.close()


def test_reduced_wf1_callback_payloads():
    from orthoalign_live.workflows import Workflows, callback_app
    wf = Workflows(urls={})
    try:
        wf.active = True
        client = callback_app(wf).test_client()
        session = dict(session_id="ORTHO-REDUCED-1", session_status="INITIALIZED",
                       acquisition_status="NOT_STARTED", start_timestamp="2026-12-27T13:00:00Z")
        assert client.post("/api/webhook", json=session).status_code == 200
        base = dict(session_id=session["session_id"], stream_id="VIDEO-001")
        payloads = [
            dict(acquisition_status="STARTED", stream_status="ACTIVE", started_at="2026-12-27T13:00:01Z"),
            dict(stream_status="ACTIVE", frames_received=30, fps=30, quality_status="VALID"),
            dict(stream_status="ERROR", error_type="STREAM_INTERRUPTED", error_status="OPEN",
                 error_message="Interrupted", error_timestamp="2026-12-27T13:00:03Z"),
            dict(stream_status="ACTIVE", acquisition_status="RESUMED", frames_received=60,
                 error_status="RESOLVED", resumed_at="2026-12-27T13:00:04Z"),
        ]
        for payload in payloads:
            assert client.post("/api/webhook", json={**base, **payload}).status_code == 200
        assert wf.acquisition["TOP"]["event_type"] == "ACQUISITION_RESUMED"
        assert client.post("/api/webhook", json={**session, "session_id": "STALE"}).status_code == 409
        wf.active = False
        assert client.post("/api/webhook", json={**base, "session_status": "COMPLETED",
                                               "completion_status": "SUCCESS"}).status_code == 200
    finally:
        wf.close()


def test_reused_remote_id_maps_to_unique_local_sessions(flow):
    from orthoalign_live.workflows import stamp
    wf, sent = flow
    local_ids = []
    old_plan = None
    for _ in range(2):
        wf.start()
        payload = dict(event_type="SESSION_STARTED", session_id="SAME-WF1-ID",
                       session_status="INITIALIZED", start_timestamp=stamp())
        assert wf.receive("WF1", payload)
        local_ids.append(wf.session_id)
        assert wf.receive("WF1", payload)
        assert wf.session_id == local_ids[-1]
        assert wf.session["session_id"] == local_ids[-1]
        wf.propose([0] * 6, [1] * 6)
        if old_plan:
            assert not wf.receive("WF2", dict(event="CORRECTION_PLAN_PENDING",
                                             session_id="SAME-WF1-ID", plan_id=old_plan))
        old_plan = wf.plan["plan_id"]
        assert wf.receive("WF2", dict(event="CORRECTION_PLAN_PENDING",
                                     session_id="SAME-WF1-ID", plan_id=old_plan))
        assert wf.reply_plan["session_id"] == local_ids[-1]
        wf.finish("CANCELLED")
        wf.outbox.join()
    assert len(set(local_ids)) == 2
    assert all(payload["session_id"] == "SAME-WF1-ID"
               for _, payload in sent if "session_id" in payload)
