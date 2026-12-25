"""Serveur du digital twin : flux caméra + banc P09 hybride.

Remplace l'ancien serveur YOLO (best.pt). Il expose :
  GET  /frame                 flux mural (TOP + SEG/POSE)
  GET  /stop                  arrête la capture (sans envoyer STOP au banc)
  GET  /p09/status            état complet du banc (heartbeat inclus)
  GET  /p09/live/<0|1>        image brute TOP/SIDE
  GET  /p09/ai/<0|1>          image annotée SEG + POSE
  POST /p09/action/<cmd>      vision, arm, probe, home, auto, reference, cal,
                              estimate, align, approach, stop
Le banc exige les mêmes confirmations que le dashboard P09 d'origine : case
« banc vérifié » pour toute action, case « X+ vérifié » pour les mouvements
suivants, et un heartbeat du dashboard pour les commandes série.
"""
from __future__ import annotations

import json
import os
import sys
import threading
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import cv2 as cv
import numpy as np
from flask import Flask, Response, jsonify, request
from flask_cors import CORS

from hybrid_bench import vision
from hybrid_bench import devices as devices_mod
from hybrid_bench import cad
from hybrid_bench.station import Cameras, Station, require
from orthoalign_live.hardware_lock import HardwareBusy, HardwareLease

# Ancien contrôleur SEG+POSE P09_REAL : il partage le verrou exclusif du
# contrôleur intégré. Un seul des deux processus peut ouvrir le banc.
_HARDWARE_LEASE = HardwareLease("hardware")
try:
    _HARDWARE_LEASE.acquire()
except HardwareBusy as exc:
    raise SystemExit(f"{exc}\nArrêt de l'ancien serveur hybride : utiliser START_JETSON.sh.")
print("Ancien serveur hybride P09_REAL · verrou matériel exclusif acquis", flush=True)

ROOT = Path(__file__).resolve().parent
ACTIONS = {"vision", "arm", "probe", "home", "auto", "reference", "cal",
           "estimate", "align", "approach", "stop"}
MOTION_WITH_VERIFIED = {"auto", "reference", "cal", "approach", "align"}
AI_REQUIRED = {"vision", "reference", "cal", "approach", "align", "estimate"}
JPEG_QUALITY = 82

app = Flask(__name__)
CORS(app)

_devices = devices_mod.resolve()
_cams = Cameras(_devices)
_station = Station(_cams)
_state_lock = threading.Lock()
_probe_ok = [False]
_preview_jpeg = None
_preview_lock = threading.Lock()
_last_preview = 0.0
_models_ready = [False]
_panel_until = 0.0


def _update_probe(cmd):
    if cmd == "probe" and _station.phase == "VÉRIFIER X+":
        _probe_ok[0] = True


def _jpeg(image, quality=JPEG_QUALITY):
    ok, buf = cv.imencode(".jpg", image, [cv.IMWRITE_JPEG_QUALITY, quality])
    return buf.tobytes() if ok else b""


def _placeholder(text="En attente"):
    img = np.zeros((540, 960, 3), np.uint8)
    cv.putText(img, text, (330, 280), 0, 1, (190, 210, 215), 2, cv.LINE_AA)
    return img


def _preview_loop():
    """Aperçu continu : SEG+POSE sur TOP (mural) et SIDE si le panneau P09 est actif."""
    global _preview_jpeg
    while True:
        if not _cams.enabled or _station.busy.locked():
            time.sleep(0.08)
            continue
        count = 2 if time.monotonic() < _panel_until else 1
        detections = [None, None]
        for i in range(count):
            frame = _cams.data[i]
            if not frame:
                continue
            try:
                _, image, _ = frame
                if _models_ready[0]:
                    annotated, seg, pose = vision.inspect(image)
                    detections[i] = (seg, pose)
                else:
                    annotated = image
                _cams.overlay[i] = annotated
                if i == 0:
                    with _preview_lock:
                        _preview_jpeg = _jpeg(annotated)
            except Exception as exc:  # noqa: BLE001
                print("Erreur aperçu :", exc, flush=True)
                time.sleep(0.4)
        if (count == 2 and detections[0] is not None and detections[1] is not None
                and not _station.busy.locked() and _station.J is not None
                and _station.ref is not None):
            try:
                pair = np.array([vision.features(detections[0][0], detections[0][1], _station.cls),
                                 vision.features(detections[1][0], detections[1][1], _station.cls)])
                _station.update_visual_pose(pair, force=False)
            except Exception:
                pass
        time.sleep(max(0.05, float(os.environ.get("PREVIEW_INTERVAL", "0.15"))))


@app.route("/frame")
def frame():
    _cams.start()
    with _preview_lock:
        data = _preview_jpeg
    if data is None:
        if not _cams.data[0]:
            return "Caméra en démarrage", 503
        return Response(_jpeg(_cams.data[0][1]), mimetype="image/jpeg")
    return Response(data, mimetype="image/jpeg")


@app.route("/stop")
def stop():
    _cams.stop()
    global _preview_jpeg
    with _preview_lock:
        _preview_jpeg = None
    return "ok"


@app.route("/p09/status")
def p09_status():
    global _panel_until
    _station.beat = time.monotonic()
    _panel_until = time.monotonic() + 2.0
    _cams.start()
    ready = vision.models_ready()
    _models_ready[0] = ready
    payload = _station.status()
    payload.update(probe_ok=_probe_ok[0], beat=_station.beat)
    return jsonify(payload)


@app.route("/p09/live/<int:index>")
def p09_live(index):
    global _panel_until
    if index not in (0, 1):
        return "index invalide", 404
    _panel_until = time.monotonic() + 2.0
    _cams.start()
    frame = _cams.data[index]
    if not frame:
        return Response(_jpeg(_placeholder("En attente")), mimetype="image/jpeg")
    return Response(_jpeg(frame[1]), mimetype="image/jpeg")


@app.route("/p09/ai/<int:index>")
def p09_ai(index):
    global _panel_until
    if index not in (0, 1):
        return "index invalide", 404
    _panel_until = time.monotonic() + 2.0
    _cams.start()
    image = _cams.overlay[index]
    if image is None and _models_ready[0] and _cams.data[index]:
        try:
            image, _, _ = vision.inspect(_cams.data[index][1])
            _cams.overlay[index] = image
        except Exception:
            image = None
    if image is None:
        image = _cams.data[index][1] if _cams.data[index] else _placeholder()
    return Response(_jpeg(image), mimetype="image/jpeg")


def _action_payload(cmd):
    try:
        length = int(request.headers.get("Content-Length", "0"))
        require(0 < length < 4096, "Taille")
        data = json.loads(request.data.decode("utf-8"))
    except Exception:
        return None, "JSON invalide"
    return data, None


@app.route("/p09/action/<cmd>", methods=["POST", "OPTIONS"])
def p09_action(cmd):
    if request.method == "OPTIONS":
        return ("", 204)
    if cmd not in ACTIONS:
        return jsonify(error="Action inconnue"), 400
    _station.beat = time.monotonic()
    _cams.start()
    if cmd == "stop":
        _station.stop()
        return jsonify(ok=True)
    data, err = _action_payload(cmd)
    if err:
        return jsonify(error=err), 400
    try:
        cls = int(data.get("cls", 0))
        pct = int(data.get("pct", 30))
        require(cls in range(3) and pct in (30, 60, 85, 98), "Options")
        require(not _station.abort.is_set(), "STOP verrouillé")
        if cmd not in ("vision", "estimate"):
            require(data.get("ok") is True, "Confirmer le banc")
        if cmd in MOTION_WITH_VERIFIED:
            require(data.get("verified") is True and _probe_ok[0],
                    "Contrôler X+ puis HOME")
        if cmd in AI_REQUIRED:
            require(vision.models_ready(), "Modèles absents")
        acquired = _station.busy.acquire(False)
        require(acquired, "Action en cours")
        def work():
            _station.execute(cmd, cls)
            _update_probe(cmd)
        try:
            threading.Thread(target=work, daemon=True).start()
        except Exception:
            if acquired:
                _station.busy.release()
            raise
        return jsonify(ok=True, action=cmd)
    except Exception as exc:  # noqa: BLE001
        return jsonify(error=str(exc)), 400


@app.route("/p09/alignment-plan")
def p09_alignment_plan():
    """Plan 3D du réalignement réel courant (os mesuré -> home, plateforme -> -offset)."""
    q = np.zeros(6) if _station.q is None else np.asarray(_station.q, float)
    offset = np.zeros(6) if _station.bone_offset is None else np.asarray(_station.bone_offset, float)
    try:
        return jsonify(cad.build_live_plan(q, offset, class_id=_station.cls))
    except Exception as exc:  # noqa: BLE001
        return jsonify(error=str(exc)), 400


@app.route("/p09/stop", methods=["POST"])
def p09_stop():
    _station.stop()
    return jsonify(ok=True)


@app.route("/p09/calibration")
def p09_calibration():
    return jsonify(probe_ok=_probe_ok[0], models=vision.models_ready(),
                   devices=_devices)


def _bootstrap():
    _models_ready[0] = vision.models_ready()
    threading.Thread(target=_preview_loop, daemon=True).start()
    print("Banc P09 hybride :", _devices, flush=True)
    print("Modèles SEG/POSE :", "OK" if _models_ready[0] else "ABSENTS", flush=True)


_bootstrap()

if __name__ == "__main__":
    app.run(host=os.environ.get("P09_HOST", "127.0.0.1"),
            port=int(os.environ.get("P09_PORT", "5000")), threaded=True)
