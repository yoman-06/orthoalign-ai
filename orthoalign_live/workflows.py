"""WF1–WF4 for the OA6 controller. No hardware access or command callbacks."""
from __future__ import annotations

import copy
import hmac
import os
import queue
import threading
import json
import time
import uuid
from datetime import datetime, timezone

import requests
from flask import Flask, jsonify, request

CHANNELS = ("WF1", "WF2", "WF2_TWIN", "WF3", "WF4")
AXES = ("x", "y", "z", "roll", "pitch", "yaw")
COMMENTS = {"VALIDATE": "Correction plan approved", "REJECT": "Correction plan rejected",
            "CANCEL": "Correction cancelled by operator"}


def stamp(at=None):
    return datetime.fromtimestamp(time.time() if at is None else at, timezone.utc).isoformat(
        timespec="milliseconds").replace("+00:00", "Z")


def position(q):
    return {axis: float(v) for axis, v in zip(AXES, q)}


class SessionStore:
    """Append-only JSONL audit trail, grouped by session ID."""
    def __init__(self, root):
        from pathlib import Path
        self.root = Path(root)
        self.root.mkdir(parents=True, exist_ok=True)
        self.lock = threading.Lock()

    def reserve(self, prefix):
        numbers = [path.stem[len(prefix):] for path in self.root.glob(prefix + "*.jsonl")]
        number = max((int(n) for n in numbers if n.isascii() and n.isdecimal()), default=0) + 1
        while True:
            session_id = f"{prefix}{number:03d}"
            try:
                (self.root / f"{session_id}.jsonl").touch(exist_ok=False)
                return session_id
            except FileExistsError:
                number += 1

    def append(self, session_id, record):
        safe_id = "".join(c for c in session_id if c.isalnum() or c in "-_")
        if not safe_id:
            raise ValueError("session_id invalide")
        path = self.root / f"{safe_id}.jsonl"
        line = json.dumps(record, ensure_ascii=False, separators=(",", ":"), allow_nan=False)
        with self.lock, path.open("a", encoding="utf-8") as handle:
            handle.write(line + "\n")
            handle.flush()
            os.fsync(handle.fileno())


class Workflows:
    def __init__(self, synthetic=False, urls=None, store=None):
        self.synthetic = synthetic
        self.store = store
        prefix = "ORTHO_TEST_WEBHOOK_" if synthetic else "ORTHO_WEBHOOK_"
        self.urls = urls if urls is not None else {k: os.getenv(prefix + k, "") for k in CHANNELS}
        self.lock = threading.RLock()
        self.outbox = queue.Queue()
        self.active = False
        self.session_id = ""
        self.workflow_session_id = ""
        self.session_requested_at = ""
        self.local_counter = 0
        self.audit_id = ""
        self.require_start_timestamp = False
        self.plan = None
        self.error = ""
        self.session = {}
        self.acquisition = {}
        self.validation = {}
        self.reply_plan = {}
        self.decision = ""
        self.pending = []
        self.streams = {}
        self.queued_updates = set()
        self.worker = threading.Thread(target=self._deliver, daemon=True, name="oa-workflows")
        self.worker.start()

    def local_session_id(self):
        prefix = datetime.now(timezone.utc).strftime("ORTHO-%Y%m%d-")
        if self.store:
            return self.store.reserve(prefix)
        self.local_counter += 1
        return f"{prefix}{self.local_counter:03d}"

    def close(self):
        self.outbox.put(None)
        self.worker.join(timeout=5)

    def _deliver(self):
        # One ordered writer. Neither the serial loop nor STOP waits for HTTP.
        while True:
            job = self.outbox.get()
            try:
                if job is None:
                    return
                wf, payload = job
                try:
                    reply = requests.post(self.urls[wf], json=payload, timeout=(2, 4),
                                          allow_redirects=False)
                    if not 200 <= reply.status_code < 300:
                        raise ValueError(f"HTTP {reply.status_code} · {reply.text[:300]}")
                    try:
                        data = reply.json()
                    except ValueError:
                        continue
                    # The webhook response acknowledges delivery. Results arrive via ngrok.
                    if isinstance(data, dict) and (data.get("event_type") or data.get("event") or data.get("payload")):
                        self.receive(wf, data)
                except (requests.RequestException, ValueError) as exc:
                    with self.lock:
                        self.error = f"{wf} · {exc} · envoi non confirmé"
                finally:
                    if payload.get("event_type") == "ACQUISITION_UPDATED":
                        with self.lock:
                            self.queued_updates.discard((payload["session_id"], payload["stream_id"]))
            finally:
                self.outbox.task_done()

    def _send(self, wf, **body):
        if not self.urls.get(wf):
            return
        body.setdefault("timestamp", stamp())
        if body.get("event_type") != "SESSION_STARTED":
            if not self.session_id:
                # WF1 assigns the ID. Keep just the most recent update per stream.
                if body.get("event_type") == "ACQUISITION_UPDATED":
                    self.pending = [(k, v) for k, v in self.pending if not (
                        v.get("event_type") == "ACQUISITION_UPDATED" and
                        v.get("stream_id") == body["stream_id"])]
                self.pending.append((wf, body))
                return
            body["session_id"] = self.workflow_session_id or self.session_id
        session_id = self.audit_id or self.session_id
        if session_id:
            self._persist(session_id, "outgoing", wf, body)
        if body.get("event_type") == "ACQUISITION_UPDATED":
            key = (body["session_id"], body["stream_id"])
            if key in self.queued_updates:
                return
            self.queued_updates.add(key)
        self.outbox.put((wf, body))

    def _persist(self, session_id, direction, workflow, payload):
        if self.store:
            self.store.append(session_id, dict(direction=direction, workflow=workflow,
                                               recorded_at=stamp(), payload=payload))

    def start(self):
        with self.lock:
            if self.active:
                raise ValueError("Session déjà ouverte")
            if self.pending:
                # The previous local session ended before WF1 assigned a remote ID.
                # Retain its undelivered payloads in that session's audit file.
                for channel, payload in self.pending:
                    self._persist(self.audit_id, "undelivered", channel, payload)
                self.pending.clear()
                self.require_start_timestamp = True
            self.active = True
            self.error = self.decision = ""
            self.session, self.acquisition, self.validation, self.reply_plan = {}, {}, {}, {}
            self.plan = None
            self.streams = {}
            self.audit_id = self.local_session_id()
            self.session_id = "" if self.urls.get("WF1") else self.audit_id
            self.workflow_session_id = ""
            self.session_requested_at = stamp()
            self._send("WF1", event_type="SESSION_STARTED", source="digital_twin",
                       device_id="ESP32-001", timestamp=self.session_requested_at)

    def observe(self, cameras):
        with self.lock:
            if not self.active:
                return
            now = time.monotonic()
            for camera in cameras.get("cameras", []):
                role = camera["role"]
                num = "001" if role == "TOP" else "002"
                base = dict(stream_id="VIDEO-" + num, device_id="CAM-" + num, source="camera_node")
                count = int(camera["frames"])
                st = self.streams.setdefault(role, dict(initial=count, started=False,
                    lost=False, last=None, frames=0, tick=now, error_id=None))
                st["frames"] = max(0, count - st["initial"])
                age = camera.get("age_s")
                live = camera["connected"] and (self.synthetic or (age is not None and age < .75))
                if not live:
                    if st["started"] and not st["lost"]:
                        st.update(lost=True, error_id=None)
                        self._send("WF1", **base, event_type="ACQUISITION_ERROR", stream_status="ERROR",
                                   error_type="STREAM_INTERRUPTED", last_frame_timestamp=st["last"],
                                   message="Video stream interrupted")
                    continue
                st["last"] = stamp(time.time() - (age or 0))
                if not st["started"]:
                    self._send("WF1", **base, event_type="ACQUISITION_STARTED", stream_status="ACTIVE")
                    st.update(started=True, tick=now)
                elif st["lost"]:
                    if not st["error_id"] and self.urls.get("WF1"):
                        continue
                    self._send("WF1", **base, event_type="ACQUISITION_RESUMED", stream_status="ACTIVE",
                               frames_received=st["frames"], error_id=st["error_id"], message="Video stream resumed")
                    st.update(lost=False, tick=now)
                elif now - st["tick"] >= 3:
                    self._send("WF1", **base, event_type="ACQUISITION_UPDATED", stream_status="ACTIVE",
                               frames_received=st["frames"], fps=camera["fps_measured"],
                               last_frame_timestamp=st["last"])
                    st["tick"] = now

    def acquisition_click(self, cameras):
        with self.lock:
            if not self.active:
                raise ValueError("Démarrer la session avant l’acquisition")
            for stream in self.streams.values():
                stream["tick"] = 0
            self.observe(cameras)

    def propose(self, current, target, residual=None):
        with self.lock:
            if not self.active:
                return
            start, end = position(current), position(target)
            self.plan = dict(plan_id="PLAN-" + uuid.uuid4().hex[:12], plan_status="PENDING",
                             current_position=start, target_position=end,
                             proposed_movement={"delta_" + k: round(end[k] - start[k], 5) for k in AXES})
            if residual is not None:
                self.plan["image_residual_px"] = residual
            self.decision = ""
            self.reply_plan = {}
            self._send("WF2", **self.plan)

    def decide(self, decision):
        with self.lock:
            if not self.active or not self.plan or self.decision:
                return
            self.decision = decision
            self._send("WF2_TWIN", event="HUMAN_DECISION", plan_id=self.plan["plan_id"],
                       decision=decision, operator_id="OP-01", comment=COMMENTS[decision])

    def finish(self, result, q=None, residual=None):
        with self.lock:
            if not self.active:
                return
            self.active = False
            final = result == "SUCCESS" and self.plan and self.decision == "VALIDATE"
            if final:
                # The 6D state is the twin's pose. OA6 has no encoder feedback.
                data = dict(plan_id=self.plan["plan_id"], cycle_id=1, position_unit="mm",
                            angle_unit="deg", coordinate_frame="oa6_home",
                            position_source="SYNTHETIC" if self.synthetic else "DIGITAL_TWIN_COMMAND",
                            actual_position=position(q) if self.synthetic else None,
                            commanded_position=position(q), image_residual=residual)
                self._send("WF3", event="FINAL_MEASUREMENTS", **data)
            self._send("WF1", event_type="SESSION_COMPLETED", source="digital_twin",
                       stream_id="VIDEO-001", device_id="ESP32-001", stream_status="STOPPED",
                       total_frames_received=sum(st["frames"] for st in self.streams.values()),
                       end_timestamp=stamp(), completion_status=result)
            if final:
                movement = self.plan["proposed_movement"]
                if isinstance(residual, dict) and residual.get("profile") == "range6":
                    # The closed loop may finish at an offset from nominal HOME.
                    start = self.plan["current_position"]
                    movement = {"delta_" + k: round(data["commanded_position"][k] - start[k], 5) for k in AXES}
                self._send("WF4", event="FINAL_CORRECTION_COMPLETED", **data,
                           target_position=self.plan["target_position"],
                           commanded_movement=movement, execution_status="COMPLETED")

    def receive(self, wf, data):
        """Accept only observations. Even HUMAN_DECISION never invokes the controller."""
        if isinstance(data, list) and len(data) == 1:
            data = data[0]
        if not isinstance(data, dict) or data.get("success") is False or data.get("valid") is False:
            return False
        body = data.get("payload", data)
        if not isinstance(body, dict) or body.get("success") is False or body.get("valid") is False:
            return False
        event = body.get("event_type") or body.get("event")
        # The reduced WF1 payloads in Digital Twin Data Flow omit event_type.
        if not event and (wf is None or wf == "WF1"):
            if body.get("session_status") == "COMPLETED":
                event = "SESSION_COMPLETED"
            elif body.get("session_status") == "INITIALIZED" and body.get("start_timestamp"):
                event = "SESSION_STARTED"
            elif body.get("stream_id"):
                if body.get("error_status") == "OPEN" or body.get("error_type"):
                    event = "ACQUISITION_ERROR"
                if body.get("acquisition_status") == "RESUMED" or body.get("error_status") == "RESOLVED":
                    event = "ACQUISITION_RESUMED"
                elif "quality_status" in body or "fps" in body:
                    event = "ACQUISITION_UPDATED"
                elif not event and body.get("acquisition_status") == "STARTED":
                    event = "ACQUISITION_STARTED"
            if event:
                body = dict(body, event_type=event)
        item = body.get("plan", body)
        if not isinstance(item, dict):
            return False
        sid = item.get("session_id")
        if not isinstance(sid, str) or not sid:
            return False
        with self.lock:
            if wf is None:
                if event in ("HUMAN_DECISION", "CORRECTION_PLAN_PENDING"):
                    wf = "WF2"
                elif event in ("FINAL_VALIDATION", "RECALCULATION_REQUEST"):
                    wf = "WF3"
                elif event == "FINAL_CORRECTION_COMPLETED":
                    wf = "WF4"
                else:
                    wf = "WF1"
            if wf == "WF1" and event == "SESSION_STARTED":
                if sid == self.workflow_session_id and self.session:
                    return body.get("start_timestamp") == self.session.get("start_timestamp")
                if self.session_id or not (self.active or self.pending):
                    return False
                if not body.get("session_status") or body.get("validation_status", "VALID") != "VALID":
                    return False
                started = body.get("start_timestamp")
                if self.require_start_timestamp and started != self.session_requested_at:
                    return False
                if started and self.session_requested_at:
                    try:
                        received_at = datetime.fromisoformat(started.replace("Z", "+00:00"))
                        requested_at = datetime.fromisoformat(self.session_requested_at.replace("Z", "+00:00"))
                        if received_at.timestamp() < requested_at.timestamp() - 1:
                            return False
                    except (ValueError, TypeError, AttributeError):
                        return False
                self.require_start_timestamp = False
                self.workflow_session_id = sid
                self.session_id = self.audit_id or self.local_session_id()
                self.session = dict(body, session_id=self.session_id)
                self.error = ""
                self._persist(self.session_id, "incoming", wf, body)
                for channel, payload in self.pending:
                    self._send(channel, **payload)
                self.pending.clear()
                return True
            if sid != (self.workflow_session_id or self.session_id):
                return False
            body = copy.deepcopy(body)
            body["session_id"] = self.session_id
            item = body.get("plan", body)
            item["session_id"] = self.session_id
            sid = self.session_id
            if wf == "WF1":
                if event == "SESSION_COMPLETED" or body.get("session_status") == "COMPLETED":
                    if self.active:
                        return False
                    self.session.update(body)
                    self._persist(sid, "incoming", wf, body)
                    return True
                if event not in ("ACQUISITION_STARTED", "ACQUISITION_UPDATED",
                                 "ACQUISITION_ERROR", "ACQUISITION_RESUMED"):
                    return False
                stream = body.get("stream_id")
                if stream not in ("VIDEO-001", "VIDEO-002"):
                    return False
                role = "TOP" if stream == "VIDEO-001" else "SIDE"
                fields = self.acquisition.setdefault(role, {})
                if fields.get("error_status") == "RESOLVED" and event == "ACQUISITION_ERROR" and (
                        fields.get("error_id") == body.get("error_id")):
                    return False
                if event == "ACQUISITION_ERROR" and role in self.streams:
                    self.streams[role]["error_id"] = body.get("error_id")
                if event == "ACQUISITION_RESUMED" and fields.get("error_id") != body.get("error_id"):
                    return False
                fields.update(body)
                self._persist(sid, "incoming", wf, body)
                return True
            if not self.plan or item.get("plan_id", self.plan["plan_id"]) != self.plan["plan_id"]:
                return False
            if wf in ("WF2", "WF2_TWIN") and event in ("CORRECTION_PLAN_PENDING", "HUMAN_DECISION"):
                if item.get("plan_id") != self.plan["plan_id"]:
                    return False
                if event == "CORRECTION_PLAN_PENDING":
                    self.reply_plan.update(item, event=event)
                else:
                    self.reply_plan["decision"] = item.get("decision")
                self._persist(sid, "incoming", wf, body)
                return True
            if wf in ("WF3", "WF4") and event in ("FINAL_VALIDATION", "RECALCULATION_REQUEST",
                                                  "FINAL_CORRECTION_COMPLETED"):
                if self.active or self.decision != "VALIDATE":
                    return False
                self.validation[event] = body.copy()
                self._persist(sid, "incoming", wf, body)
                return True
            return False

    def status(self):
        with self.lock:
            return copy.deepcopy(dict(active=self.active, session_id=self.session_id,
                missing=[k for k in CHANNELS if not self.urls.get(k)], error=self.error,
                session=self.session, acquisition=self.acquisition, plan=self.plan,
                decision=self.decision, reply_plan=self.reply_plan, validation=self.validation))


def callback_app(workflows, token=""):
    """Dedicated loopback listener for ngrok. No status, cameras or action routes."""
    app = Flask("oa_callbacks", static_folder=None)
    app.config["MAX_CONTENT_LENGTH"] = 65536

    @app.post("/api/webhook", strict_slashes=False)
    @app.post("/api/webhook/<wf>", strict_slashes=False)
    def callback(wf=None):
        if token and not hmac.compare_digest(request.headers.get("Authorization", "").encode(), ("Bearer " + token).encode()):
            return jsonify(received=False), 403
        channel = wf.upper().replace("-", "_") if wf else None
        if channel is not None and channel not in CHANNELS:
            return jsonify(received=False), 404
        accepted = workflows.receive(channel, request.get_json(silent=True))
        if not accepted:
            return jsonify(received=False, wf=wf, error=workflows.status()["error"] or
                           "Réponse incompatible avec la session ou le plan attendu"), 409
        return jsonify(received=True, wf=wf), 200
    return app
