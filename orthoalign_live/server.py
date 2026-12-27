"""Serveur du contrôleur intégré OrthoAlign (Jetson).

Routes principales :
  GET  /api/status, /p09/status          état et heartbeat du Digital Twin
  GET  /api/diagnostic                    diagnostic sans mouvement
  POST /api/action/<session|arm|simulate|return|reject|cancel|resume|measure|swap|stop>
  GET  /api/telemetry                    télémétrie JSON
  GET  /telemetry/stream                 Server-Sent Events (secours sans WebSocket)
  GET  /p09/live/<0|1>, /p09/ai/<0|1>     images 960x540 (jamais le raw 2K)
  GET  /frame                            flux TOP pour l'écran mural du Digital Twin
  WS   ws://ORTHO_WS_HOST:ORTHO_WS_PORT/ws  télémétrie lecture seule

Ce serveur est l'unique propriétaire du port série et des deux caméras. Il
n'ouvre pas de moteur de rendu et n'héberge pas une seconde application 3D.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import os
import signal
import sys
import threading
import time
from pathlib import Path
from typing import Any, Dict, Iterable, Mapping, Optional

import cv2 as cv
from flask import Flask, Response, jsonify, request, stream_with_context
from flask_cors import CORS

from .accelerate import MODEL_PATH, SegmentationRuntime
from .calibration import S7Calibration
from .cameras import CameraPair
from .controller import LiveController, SAFETY_NOTE, iso_now
from .devices import detect_serial
from .hardware_lock import HardwareBusy, HardwareLease
from .telemetry_ws import TelemetryWebSocket
from .visual import VisualModel
from .workflows import SessionStore, Workflows, callback_app

ROOT = Path(__file__).resolve().parent.parent


def load_env_file(path: Path) -> None:
    """Charge un fichier KEY=VALUE sans écraser les variables déjà définies."""
    try:
        lines = path.read_text(encoding="utf-8").splitlines()
    except OSError:
        return
    for raw in lines:
        line = raw.strip()
        if not line or line.startswith("#") or "=" not in line:
            continue
        key, value = line.split("=", 1)
        key = key.strip()
        value = value.strip().strip('"').strip("'")
        if key and value:
            os.environ.setdefault(key, value)


def configure_environment() -> None:
    load_env_file(ROOT / ".env")
    load_env_file(ROOT / "config" / "banc.env")
    load_env_file(ROOT / "config" / "workflows.env")
    os.environ.setdefault("ORT_DISABLE_TELEMETRY", "1")
    os.environ.setdefault("OMP_NUM_THREADS", "1")
    os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
    os.environ.setdefault("MKL_NUM_THREADS", "1")
    os.environ.setdefault("PYTHONUNBUFFERED", "1")
    cv.setNumThreads(1)


def model_sha256(path: Path = MODEL_PATH) -> str:
    try:
        return hashlib.sha256(path.read_bytes()).hexdigest()
    except OSError:
        return ""


def create_app(controller: LiveController, *, ws_status: Optional[Dict[str, Any]] = None,
               cors_origins: str = "*") -> Flask:
    app = Flask(__name__)
    app.config["JSON_SORT_KEYS"] = False
    CORS(app, resources={r"/*": {"origins": [item.strip() for item in cors_origins.split(",")]
                                  if cors_origins else "*"}})
    app.extensions["orthoalign_controller"] = controller
    app.extensions["orthoalign_ws"] = ws_status or {}

    def _json_object(max_length: int = 16384) -> Dict[str, Any]:
        length = int(request.headers.get("Content-Length", "0") or 0)
        if length > max_length:
            raise ValueError("corps de requête trop grand")
        data = request.get_json(silent=True)
        return data if isinstance(data, dict) else {}

    @app.after_request
    def _headers(response: Response) -> Response:
        response.headers.setdefault("Cache-Control", "no-store")
        response.headers.setdefault("X-Content-Type-Options", "nosniff")
        return response

    @app.post("/api/profile/<mode>")
    @app.post("/api/range6/event", defaults={"mode": "event"})
    def range_profile(mode):
        # Commands originate from the Windows Twin over its loopback SSH tunnel.
        origin = request.headers.get("Origin")
        if (request.remote_addr != "127.0.0.1" or request.host.split(":")[0] not in ("127.0.0.1", "localhost")
                or origin not in ("http://127.0.0.1:5173", "http://localhost:5173")):
            return jsonify(error="Origine du Twin refusée"), 403
        owner = request.headers.get("X-Session", "")
        if not (32 <= len(owner) <= 80 and owner.isascii() and owner.isalnum()):
            return jsonify(error="Session opérateur absente"), 403
        try:
            if mode == "event":
                return jsonify(controller.range6.event(_json_object(), owner))
            if mode not in ("preset", "range6"):
                return jsonify(error="Profil inconnu"), 404
            controller.range6.select(mode, owner)
            return jsonify(mode=mode)
        except Exception as exc:
            return jsonify(error=str(exc)), 409

    @app.post("/api/workflows/acquisition")
    def acquisition_event():
        try:
            if controller.workflows is None:
                raise ValueError("Workflows indisponibles")
            controller.workflows.acquisition_click(controller._camera_status())
            return jsonify(ok=True)
        except ValueError as exc:
            return jsonify(error=str(exc)), 409

    @app.get("/api/health")
    def health() -> Response:
        status = controller.status()
        return jsonify({
            "ok": True,
            "service": "orthoalign_live",
            "protocol": "OA6-P09",
            "synthetic": controller.synthetic,
            "phase": status.get("phase"),
            "models_ready": status.get("models"),
            "cameras_live": status.get("live"),
            "ws": ws_status or {},
            "stamp": iso_now(),
        })

    @app.get("/api/version")
    def version() -> Response:
        return jsonify({
            "service": "orthoalign_live",
            "schema": "orthoalign.live.telemetry.v1",
            "api_version": 1,
            "model": str(MODEL_PATH),
            "model_sha256": model_sha256(),
            "synthetic": controller.synthetic,
            "python": sys.version.split()[0],
            "protocol": "OA6-P09",
            "hardware_owner": "ce processus",
        })

    @app.get("/api/status")
    @app.get("/p09/status")
    def status() -> Response:
        controller.touch()
        return jsonify(controller.status())

    @app.get("/api/diagnostic")
    def diagnostic() -> Response:
        return jsonify(controller.diagnostic())

    @app.get("/api/telemetry")
    def telemetry() -> Response:
        return Response(json.dumps(controller.telemetry(), ensure_ascii=False, allow_nan=False),
                        mimetype="application/json")

    @app.get("/telemetry")
    def telemetry_alias() -> Response:
        return Response(json.dumps(controller.telemetry(), ensure_ascii=False, allow_nan=False),
                        mimetype="application/json")

    @app.get("/telemetry/stream")
    def telemetry_stream() -> Response:
        def generate() -> Iterable[str]:
            next_at = time.monotonic()
            while True:
                try:
                    payload = json.dumps(controller.telemetry(), ensure_ascii=False, allow_nan=False,
                                         separators=(",", ":"))
                    controller.touch()
                    yield f"id: {time.time_ns()}\ndata: {payload}\n\n"
                except GeneratorExit:
                    return
                except Exception as exc:  # noqa: BLE001
                    yield "event: error\ndata: " + json.dumps({"message": str(exc)}) + "\n\n"
                next_at += 0.1
                delay = next_at - time.monotonic()
                if delay > 0:
                    time.sleep(delay)
                else:
                    next_at = time.monotonic()
        response = Response(stream_with_context(generate()), mimetype="text/event-stream")
        response.headers["Cache-Control"] = "no-cache"
        response.headers["X-Accel-Buffering"] = "no"
        response.headers["Connection"] = "keep-alive"
        return response

    @app.route("/api/action/<path:action>", methods=["POST", "OPTIONS"])
    @app.route("/p09/action/<path:action>", methods=["POST", "OPTIONS"])
    def action(action: str) -> Response:
        if request.method == "OPTIONS":
            return ("", 204)
        aliases = {"undo": "return", "simulate_fracture": "simulate", "fracture": "simulate"}
        command = aliases.get(action, action)
        if command == "stop":
            controller.operator_stop()
            return jsonify(ok=True, action="stop")
        try:
            payload = _json_object()
        except ValueError as exc:
            return jsonify(error=str(exc)), 400
        if command == "beat":
            controller.touch()
            return jsonify(ok=True, action="beat")
        ok, message = controller.launch(command, payload)
        if not ok:
            return jsonify(ok=False, error=message), 409
        return jsonify(ok=True, action=command, generation=controller.status().get("generation"))

    @app.post("/api/stop")
    @app.post("/p09/stop")
    @app.post("/api/system/stop")
    def stop() -> Response:
        controller.request_stop("STOP opérateur")
        return jsonify(ok=True)

    def _image_response(image: Optional[bytes], fallback: str = "Image indisponible") -> Response:
        if image is None:
            return Response(fallback, status=503, mimetype="text/plain")
        return Response(image, mimetype="image/jpeg")

    @app.get("/p09/live/<int:index>")
    @app.get("/api/cameras/<int:index>/live.jpg")
    def camera_live(index: int) -> Response:
        if index not in (0, 1):
            return jsonify(error="index invalide"), 404
        return _image_response(controller.image_bytes(index, annotated=False))

    @app.get("/p09/ai/<int:index>")
    @app.get("/api/cameras/<int:index>/annotated.jpg")
    def camera_annotated(index: int) -> Response:
        if index not in (0, 1):
            return jsonify(error="index invalide"), 404
        return _image_response(controller.image_bytes(index, annotated=True),
                               "Analyse indisponible")

    @app.get("/frame")
    def frame() -> Response:
        return _image_response(controller.image_bytes(0, annotated=True))

    @app.get("/stop")
    def stop_alias() -> Response:
        # Ancien endpoint du twin : il ne doit jamais arrêter le contrôleur
        # matériel ni les caméras. Le STOP est une action explicite.
        return jsonify(ok=True, ignored=True, message="utiliser POST /api/action/stop")

    @app.get("/")
    def root() -> Response:
        return jsonify({
            "service": "OrthoAlign live",
            "hardware": "OA6-P09",
            "note": "Interface principale : Digital Twin original. "
                    "Aucune commande moteur sans confirmation opérateur.",
            "endpoints": ["/api/status", "/api/action/arm", "/api/action/simulate",
                          "/api/action/return", "/api/action/stop", "/telemetry/stream"],
        })

    @app.errorhandler(404)
    def not_found(_error: Any) -> Response:
        return jsonify(error="route inconnue"), 404

    return app


def build_runtime(*, logs_root: Optional[Path] = None, camera_pair: Optional[Any] = None,
                  vision: Optional[Any] = None, synthetic: bool = False) -> LiveController:
    """Construit le contrôleur réel (ou un contrôleur injecté en test)."""
    calibration = S7Calibration.load()
    visual = VisualModel(calibration)
    cameras = camera_pair if camera_pair is not None else CameraPair(auto_start=False)
    runtime = vision if vision is not None else SegmentationRuntime()
    controller = LiveController(
        cameras=cameras, vision=runtime, calibration=calibration, visual=visual,
        logs_root=logs_root, synthetic=synthetic,
    )
    return controller


# --------------------------------------------------------------------------- point d'entrée
def main(argv: Optional[list[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="Contrôleur OrthoAlign live OA6-P09")
    parser.add_argument("--host", default=os.environ.get("ORTHO_API_HOST", "127.0.0.1"))
    parser.add_argument("--port", type=int, default=int(os.environ.get("ORTHO_API_PORT", "5000")))
    parser.add_argument("--ws-host", default=os.environ.get("ORTHO_WS_HOST", "127.0.0.1"))
    parser.add_argument("--ws-port", type=int, default=int(os.environ.get("ORTHO_WS_PORT", "8765")))
    parser.add_argument("--no-ws", action="store_true")
    parser.add_argument("--synthetic", action="store_true", help="télémétrie de test, aucun matériel")
    args = parser.parse_args(argv)
    configure_environment()
    logs = ROOT / "logs"
    logs.mkdir(parents=True, exist_ok=True)

    callbacks = None
    owner: Optional[HardwareLease] = None
    if not args.synthetic:
        owner = HardwareLease("hardware")
        try:
            owner.acquire()
        except HardwareBusy as exc:
            print(str(exc), file=sys.stderr)
            print("Arrêt : un autre contrôleur OrthoAlign utilise déjà le matériel.", file=sys.stderr)
            return 1

    controller: Optional[LiveController] = None
    ws: Optional[TelemetryWebSocket] = None
    try:
        if args.synthetic:
            from .synthetic import SyntheticController
            controller = SyntheticController(logs_root=logs)
            print("MODE SYNTHÉTIQUE EXPLICITE · aucun port série ni caméra physique", flush=True)
        else:
            model_hash = model_sha256()
            print(f"Modèle SEG : {MODEL_PATH} ({model_hash[:16]}…)", flush=True)
            cameras = CameraPair(auto_start=False)
            vision = SegmentationRuntime()
            controller = build_runtime(camera_pair=cameras, vision=vision, logs_root=logs)
        from werkzeug.serving import make_server
        controller.workflows = Workflows(
            synthetic=args.synthetic,
            store=SessionStore(os.getenv("ORTHO_SESSION_STORE", str(ROOT / "logs" / "sessions"))),
        )
        callback_port = int(os.environ.get("ORTHO_CALLBACK_PORT", "8000"))
        callbacks = make_server("127.0.0.1", callback_port,
                                callback_app(controller.workflows, os.getenv("ORTHO_CALLBACK_TOKEN", "")),
                                threaded=True)
        threading.Thread(target=callbacks.serve_forever, daemon=True, name="oa-callbacks").start()
        print(f"WF1–4 · callbacks uniquement : http://127.0.0.1:{callback_port}/api/webhook/<wf>")
        if args.no_ws:
            ws_status: Dict[str, Any] = {"enabled": False}
        else:
            ws = TelemetryWebSocket(controller.telemetry, host=args.ws_host, port=args.ws_port,
                                    allowed_origins=os.environ.get("ORTHO_CORS_ORIGINS", "*"),
                                    touch=controller.touch)
            enabled = ws.start()
            ws_status = {"enabled": bool(enabled), "host": args.ws_host, "port": args.ws_port,
                         "path": "/ws", "error": ws.error}
            if not enabled:
                print(f"WebSocket indisponible ({ws.error}) · SSE disponible sur /telemetry/stream",
                      flush=True)
        app = create_app(controller, ws_status=ws_status,
                         cors_origins=os.environ.get("ORTHO_CORS_ORIGINS", "*"))
        controller.start()
        if not args.synthetic and controller.cameras is not None:
            print("Caméras :", controller.cameras.status().get("devices"), flush=True)
            print("ESP32 :", detect_serial(), flush=True)
            print("Calibration S7 :", controller.calibration.source, flush=True)
        server = make_server(args.host, args.port, app, threaded=True)
        print("=" * 68, flush=True)
        print(f"OrthoAlign live · source={'SYNTHETIC_TEST' if args.synthetic else 'OA6-P09'}", flush=True)
        print(f"API   http://{args.host}:{args.port}/api/status", flush=True)
        print(f"WS    ws://{args.ws_host}:{args.ws_port}/ws", flush=True)
        print(f"SSE   http://{args.host}:{args.port}/telemetry/stream", flush=True)
        print("Digital Twin original : configurer VITE_P09_SERVER vers cette API.", flush=True)
        print(f"STOP  POST http://{args.host}:{args.port}/api/action/stop", flush=True)
        print(SAFETY_NOTE, flush=True)
        print("=" * 68, flush=True)

        def _signal_handler(_signum: int, _frame: Any) -> None:
            try:
                controller.request_stop("Signal d'arrêt système")
            finally:
                threading.Thread(target=server.shutdown, daemon=True).start()

        signal.signal(signal.SIGTERM, _signal_handler)
        signal.signal(signal.SIGINT, _signal_handler)
        server.serve_forever()
        return 0
    except KeyboardInterrupt:
        return 0
    finally:
        if controller is not None:
            controller.close()
        if callbacks is not None:
            callbacks.shutdown()
            callbacks.server_close()
        if ws is not None:
            ws.stop()
        if owner is not None:
            owner.release()


if __name__ == "__main__":
    raise SystemExit(main())
