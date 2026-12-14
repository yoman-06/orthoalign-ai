#!/usr/bin/env python3
"""wf_sim — simule les webhooks F-Automation (WF1..WF4) en local.

Reçoit les entrees du gateway (ex. SESSION_STARTED) et renvoie les sorties
documentees dans workflow output.pdf. Sert a developper le digital twin et le
gateway sans dependre de Hafsa.

    python3 tools/wf_sim.py --port 8765
    # puis le gateway pointe vers http://localhost:8765/webhook/wf1

    # Pour tester le mode rappel (Hafsa POSTe vers nous) :
    python3 tools/wf_sim.py --port 8765 --callback http://localhost:8000/api/webhook/wf1
"""
import argparse
import json
import threading
from datetime import datetime, timezone
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import requests

LOCK = threading.Lock()
COUNTER = {"n": 0}


def now_iso():
    return datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%S.%f")[:-3] + "Z"


def next_session_id():
    with LOCK:
        COUNTER["n"] += 1
        stamp = datetime.now(timezone.utc).strftime("%Y%m%d")
        return f"ORTHO-{stamp}-{COUNTER['n']:03d}"


def wf1_output(payload):
    """Sortie WF1 documentee, selon l'evenement recu."""
    event = payload.get("event_type", "")
    session_id = payload.get("session_id") or next_session_id()
    if event == "SESSION_STARTED":
        return {
            "session_id": session_id,
            "event_type": "SESSION_STARTED",
            "source": payload.get("source", "physical_button"),
            "device_id": payload.get("device_id", "ESP32-001"),
            "start_timestamp": payload.get("timestamp", now_iso()),
            "session_status": "INITIALIZED",
            "acquisition_status": "NOT_STARTED",
            "created_at": now_iso(),
            "validation_status": "VALID",
            "validation_message": "Session data validated successfully",
        }
    if event == "ACQUISITION_STARTED":
        return {"valid": True, "session_id": session_id,
                "stream_id": payload.get("stream_id", "VIDEO-001"),
                "event_type": "ACQUISITION_STARTED",
                "device_id": payload.get("device_id", "CAM-001"),
                "source": payload.get("source", "camera_node"),
                "acquisition_status": "STARTED", "stream_status": "ACTIVE",
                "started_at": payload.get("timestamp", now_iso())}
    if event == "ACQUISITION_UPDATED":
        return {"session_id": session_id, "stream_id": payload.get("stream_id", "VIDEO-001"),
                "event_type": "ACQUISITION_UPDATED", "stream_status": "ACTIVE",
                "frames_received": payload.get("frames_received", 0),
                "fps": payload.get("fps", 30),
                "last_frame_timestamp": payload.get("last_frame_timestamp", now_iso()),
                "quality_status": "VALID", "quality_issues": [], "analyzed_at": now_iso()}
    if event == "ACQUISITION_ERROR":
        return {"valid": True, "event_type": "ACQUISITION_ERROR",
                "error_id": "ERR-" + session_id + "-1", "session_id": session_id,
                "stream_id": payload.get("stream_id", "VIDEO-001"),
                "error_type": payload.get("error_type", "STREAM_INTERRUPTED"),
                "stream_status": "ERROR",
                "error_message": payload.get("error_message", payload.get("message", "Video stream interrupted")),
                "last_frame_timestamp": payload.get("last_frame_timestamp", now_iso()),
                "error_timestamp": now_iso(), "error_status": "OPEN"}
    if event == "ACQUISITION_RESUMED":
        return {"valid": True, "event_id": "ERR-" + session_id + "-1",
                "session_id": session_id, "stream_id": payload.get("stream_id", "VIDEO-001"),
                "event_type": "ACQUISITION_RESUMED", "stream_status": "ACTIVE",
                "acquisition_status": "RESUMED",
                "frames_received": payload.get("frames_received", 0),
                "resume_message": "Video stream resumed", "resumed_at": now_iso(),
                "error_status": "RESOLVED"}
    if event == "SESSION_COMPLETED":
        return {"valid": True, "session_id": session_id, "session_status": "COMPLETED",
                "acquisition_status": "COMPLETED", "stream_id": "VIDEO-001",
                "stream_status": "STOPPED",
                "total_frames_received": payload.get("total_frames_received", 0),
                "completion_status": "SUCCESS",
                "end_timestamp": payload.get("end_timestamp", now_iso()),
                "updated_at": now_iso()}
    return {"valid": True, "event_type": event, "session_id": session_id,
            "note": "evenement non modelise dans le simulateur"}


# WF2..WF4 : sorties documentees, declenchees par les evenements correspondants.
def wf2_output(payload):
    if payload.get("event") == "HUMAN_DECISION":
        decision = payload.get("decision", "VALIDATE")
        return {"success": True, "status": "VALID",
                "message": "Human decision validated successfully",
                "event": "HUMAN_DECISION",
                "session_id": payload.get("session_id", "ORTHO-001"),
                "plan_id": payload.get("plan_id", "PLAN-001"),
                "decision": decision,
                "operator_id": payload.get("operator_id", "OP-01"),
                "timestamp": payload.get("timestamp", now_iso()),
                "comment": payload.get("comment", "Decision " + decision + " from API")}
    # plan en attente
    return {"success": True, "destination": "DIGITAL_TWIN",
            "payload": {"event": "CORRECTION_PLAN_PENDING", "source": "FUSION_AI",
                        "timestamp": now_iso(),
                        "validation": {"success": True, "status": "VALID",
                                       "message": "Correction plan validated successfully"},
                        "plan": payload.get("plan", {})}}


def wf3_output(payload):
    return {"success": True, "event": "FINAL_VALIDATION",
            "session_id": payload.get("session_id", "ORTHO-001"),
            "final_status": "OK", "results": [], "measurements": [],
            "failed_axes": [], "timestamp": now_iso(),
            "message": "All measurements are within saturation limits"}


def wf4_output(payload):
    return {"success": True, "event": "FINAL_CORRECTION_COMPLETED",
            "session_id": payload.get("session_id", "ORTHO-001"),
            "plan_id": payload.get("plan_id", "PLAN-001"),
            "execution_status": payload.get("execution_status", "COMPLETED"),
            "timestamp": now_iso()}


HANDLERS = {"wf1": wf1_output, "wf2": wf2_output, "wf3": wf3_output, "wf4": wf4_output}
CALLBACK = {"url": None}


class Handler(BaseHTTPRequestHandler):
    def log_message(self, fmt, *args):
        pass

    def do_POST(self):
        length = int(self.headers.get("Content-Length", "0"))
        raw = self.rfile.read(length).decode("utf-8", "replace")
        try:
            payload = json.loads(raw or "{}")
        except ValueError:
            payload = {"raw": raw}

        wf = self.path.rstrip("/").split("/")[-1]
        print(f"\n[ENTREE {wf}] {json.dumps(payload)[:400]}", flush=True)
        script = HANDLERS.get(wf)
        if script is None:
            self._send(404, {"error": "workflow inconnu", "path": self.path})
            return
        output = script(payload)
        print(f"[SORTIE {wf}] {json.dumps(output)[:400]}", flush=True)

        if CALLBACK["url"]:
            try:
                requests.post(CALLBACK["url"], json=output, timeout=3)
                print(f"[RAPPEL] envoye vers {CALLBACK['url']}", flush=True)
            except requests.RequestException as exc:
                print(f"[RAPPEL] echec : {exc}", flush=True)
        self._send(200, output)

    def do_GET(self):
        if self.path.rstrip("/") == "/health":
            self._send(200, {"status": "ok"})
        else:
            self._send(404, {"error": "not found"})

    def _send(self, code, obj):
        body = json.dumps(obj).encode()
        self.send_response(code)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--callback", default=None,
                        help="URL appelee par le simulateur comme le ferait Hafsa")
    args = parser.parse_args()
    CALLBACK["url"] = args.callback
    server = ThreadingHTTPServer(("0.0.0.0", args.port), Handler)
    print(f"wf_sim sur http://localhost:{args.port}  (webhooks /webhook/wf1..wf4)")
    if args.callback:
        print(f"mode rappel : les sorties sont POSTees vers {args.callback}")
    server.serve_forever()


if __name__ == "__main__":
    main()
