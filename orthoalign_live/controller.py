"""Contrôleur unique de la campagne OA6-P09.

Ce processus est le seul propriétaire de l'ESP32 et des deux caméras. Il porte
le cycle opérateur de trois fractures préréglées, la calibration S7 mémorisée et l'analyse
SEG + OpenCV. Les autres services (ROS 2, WebSocket, Digital Twin) ne font que
lire son état ou lui adresser des demandes validées.
"""
from __future__ import annotations

import copy
import json
import math
import os
import threading
import time
import uuid
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Callable, Dict, List, Mapping, Optional, Sequence, Tuple

import numpy as np

from .analysis import AnalysisOutcome, analyze
from .calibration import S7Calibration
from .firmware import BenchLinkError, OA5Link, require
from .kinematics import (check_path, near_home, scaled_pose, validate_test_poses,
                         validate_trajectory, valid_pose)
from .pose_bank import DEFAULT_PRESETS, PoseBank, Preset
from .visual import VisualModel

AXES = ("X", "Y", "Z", "Roulis", "Tangage", "Lacet")
ZERO = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
PERCENTAGES = (100,)
# Bruit d'acquisition tolérable pour rejeter une valeur aberrante (pas une
# tolérance d'alignement) : écart, latéral, angle projeté.
SAMPLE_STABILITY = np.array([8.0, 6.0, 2.5])
RETRACT_MIN_GAP_PX = 3.0
T01_MIN_MOVEMENT_PX = 3.0
T02_MAX_DRIFT_PX = 3.0
MAX_AXIS_SLOPE_DRIFT = 0.15
PHASE_ACTIONS: Dict[str, List[Tuple[str, str, bool]]] = {
    "OFF": [("arm", "Armer", True)],
    "READY": [("simulate", "Fracture", True)],
    "NEAR": [("simulate", "Fracture", True)],
    "MASK": [("measure", "Reprendre la mesure", False)],
    "OUT": [("return", "Valider", True)],
    "CHECK": [("measure", "Revoir sans mouvement", False)],
    "BASE": [("measure", "Mesurer puis reculer S7", False)],
    "REST": [("resume", "Vérifier puis approcher S7", True)],
    "FINAL": [("measure", "Vérifier le retour", False)],
    "STOP": [],
    "BUSY": [],
}
SAFETY_NOTE = ("STOP logiciel : consignes figées si la liaison le permet, couple résiduel possible. "
               "Utiliser l'arrêt d'urgence matériel en cas de danger. Inspecter avant tout redémarrage.")


def iso_now() -> str:
    return datetime.now(timezone.utc).isoformat(timespec="milliseconds").replace("+00:00", "Z")


def stamp_ns() -> int:
    return time.time_ns()


def _json_safe(value: Any) -> Any:
    if isinstance(value, dict):
        return {str(key): _json_safe(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [_json_safe(item) for item in value]
    if isinstance(value, np.ndarray):
        return value.tolist()
    if isinstance(value, (np.floating,)):
        item = float(value)
        return item if math.isfinite(item) else None
    if isinstance(value, (np.integer,)):
        return int(value)
    if isinstance(value, float):
        return value if math.isfinite(value) else None
    if isinstance(value, (np.bool_,)):
        return bool(value)
    return value


class LiveController:
    def __init__(self, *, cameras: Any, vision: Any, poses: Optional[PoseBank] = None,
                 calibration: Optional[S7Calibration] = None,
                 visual: Optional[VisualModel] = None,
                 link: Optional[OA5Link] = None,
                 logs_root: Optional[Path | str] = None,
                 preload_models: bool = True,
                 synthetic: bool = False) -> None:
        from .range6 import RangeProfile
        self.range6 = RangeProfile(self)
        self.workflows = None
        self.cameras = cameras
        self.vision = vision
        self.calibration = calibration or S7Calibration.load()
        self.preset: Optional[Preset] = None
        self.visual = visual or VisualModel(self.calibration)
        self.synthetic = bool(synthetic)
        self.logs_root = Path(logs_root) if logs_root else Path(__file__).resolve().parent.parent / "logs"
        state_file = "presets_oa6_synthetic.json" if synthetic else "presets_oa6.json"
        self.poses = poses or (PoseBank(presets_path=DEFAULT_PRESETS,
                                       state_path=self.logs_root / state_file) if synthetic else None)
        if link is None:
            from .devices import detect_serial
            device = detect_serial().get("device") or None
            link = OA5Link(device, check=self._require_live_conditions, on_pose=self._on_pose,
                           on_log=self._log_event)
        self.link = link
        self.phase = "OFF"
        self.note = "Vérifier la zone, l'arrêt d'urgence et la position initiale du rail"
        self.armed = False
        self.busy = threading.Lock()
        self.abort = threading.Event()
        self.q: Optional[np.ndarray] = None
        self.ticks: Optional[List[int]] = None
        self.rail_ticks: Optional[int] = None
        self.rail: Optional[float] = None
        self.rail_direction = "return"
        self.rail_target: Optional[float] = None
        self.percent = 100
        self.target: Optional[np.ndarray] = None
        self.target_index: Optional[int] = None
        self.features: List[Dict[str, Any]] = []
        self.analysis_stamp: Optional[float] = None
        self.base: Optional[np.ndarray] = None
        self.park: Optional[np.ndarray] = None
        self.base_features: List[Dict[str, Any]] = []
        self.park_features: List[Dict[str, Any]] = []
        self.residual: Optional[Dict[str, Any]] = None
        self.target_observations: Optional[np.ndarray] = None
        self.cycles = int(self.poses.status().get("cycles", 0)) if self.poses else 0
        self.action = ""
        self.trajectory: Optional[Dict[str, Any]] = None
        self.last_error = ""
        self.decision_checks: List[Dict[str, Any]] = []
        self.reverse = False
        self._state_lock = threading.RLock()
        self._session_lock = threading.Lock()
        self._busy_error = ""
        self._generation = 0
        self._beat = 0.0
        self._beat_lock = threading.Lock()
        self._telemetry_seq = 0
        self._telemetry_lock = threading.Lock()
        self._started = 0.0
        self._exit = threading.Event()
        self._guard: Optional[threading.Thread] = None
        self._last_pose_at = 0.0
        self._last_services: Dict[str, Any] = {}
        self._model_thread: Optional[threading.Thread] = None
        self.session_id = "oa5-" + time.strftime("%Y%m%d-%H%M%S") + "-" + uuid.uuid4().hex[:6]
        if preload_models:
            self._start_model_preload()

    # ------------------------------------------------------------------ journal
    def _log_event(self, message: str) -> None:
        try:
            self.logs_root.mkdir(parents=True, exist_ok=True)
            with (self.logs_root / "live_events.log").open("a", encoding="utf-8") as handle:
                handle.write(f"{time.strftime('%Y-%m-%d %H:%M:%S')} {message}\n")
        except OSError:
            pass
        print(message, flush=True)

    def _set_note(self, text: str) -> None:
        with self._state_lock:
            self.note = str(text)
        self._log_event(str(text))

    def _on_pose(self, q: Sequence[float], ticks: Sequence[int], rail_ticks: int) -> None:
        with self._state_lock:
            self.q = np.asarray(q, dtype=float)
            self.ticks = [int(value) for value in ticks]
            self.rail_ticks = int(rail_ticks)
            self._last_pose_at = time.monotonic()

    # ------------------------------------------------------------------ modèle
    def _start_model_preload(self) -> None:
        def run() -> None:
            try:
                self.vision.preload(warmup=False)
                status = self.vision.status()
                if status.get("ready"):
                    self._log_event(f"Modèle SEG prêt · moteur {status.get('backend')}")
                else:
                    self._log_event(f"Modèle SEG indisponible · {status.get('error')}")
            except Exception as exc:  # noqa: BLE001
                self._log_event(f"Préchargement du modèle impossible : {exc}")
        self._model_thread = threading.Thread(target=run, name="ortho-model-preload", daemon=True)
        self._model_thread.start()

    def start(self) -> None:
        self._started = time.monotonic()
        if self.workflows is None and self.cameras is not None and hasattr(self.cameras, "start"):
            self.cameras.start()
        if self._guard is None:
            self._guard = threading.Thread(target=self._guard_loop, name="ortho-live-guard", daemon=True)
            self._guard.start()

    def close(self) -> None:
        self.range6.close()
        # Un arrêt de service à l'arrêt n'a pas à verrouiller le firmware :
        # seul un banc armé ou en mouvement doit recevoir STOP.
        if self.armed or self.busy.locked():
            self.request_stop("Fermeture du service")
        self._exit.set()
        if self.workflows:
            self.workflows.finish("CANCELLED")
            self.workflows.close()
        try:
            if self.link is not None:
                self.link.close()
        except Exception:
            pass
        if self.cameras is not None and hasattr(self.cameras, "close"):
            self.cameras.close()
        if self._model_thread is not None:
            self._model_thread.join(timeout=1.0)

    # ------------------------------------------------------------------ battement / supervision
    def touch(self) -> None:
        with self._beat_lock:
            self._beat = time.monotonic()

    def _beat_age(self) -> float:
        with self._beat_lock:
            return time.monotonic() - self._beat if self._beat else float("inf")

    def check(self) -> None:
        if self.abort.is_set():
            raise BenchLinkError("STOP verrouillé · inspecter le banc et redémarrer le service")
        if self._beat_age() > 2.5:
            raise BenchLinkError("Digital Twin / opérateur déconnecté (heartbeat)")
        if self.cameras is not None:
            try:
                if not self.cameras.live():
                    raise BenchLinkError("caméras TOP/SIDE indisponibles")
                if hasattr(self.cameras, "mode_ok") and not self.cameras.mode_ok():
                    raise BenchLinkError("mode caméra 2560x1440 / 15 fps non confirmé")
            except BenchLinkError:
                raise
            except Exception as exc:  # noqa: BLE001
                raise BenchLinkError(f"contrôle caméra impossible : {exc}") from exc

    def _require_live_conditions(self) -> None:
        self.check()

    def _guard_loop(self) -> None:
        while not self._exit.wait(0.45):
            demo = self.range6.demo
            if demo and demo.abort.is_set() and self.range6.demo is demo and not self.abort.is_set():
                self.request_stop(demo.note)
            if self.workflows and self.workflows.active:
                # Workflow reporting must never interrupt the hardware guard.
                try:
                    self.workflows.observe(self._camera_status())
                except Exception as exc:
                    self._log_event(f"WF1 · état caméra indisponible : {exc}")
            if not self.armed or self.abort.is_set() or self.phase == "STOP":
                continue
            if not self.busy.acquire(False):
                continue
            try:
                self.link.query("id", "OA6 ACTIVE", timeout=1.5)
            except Exception as exc:  # noqa: BLE001
                if not self.abort.is_set():
                    self.request_stop(f"Liaison perdue : {exc}")
            finally:
                self.busy.release()

    # ------------------------------------------------------------------ arrêt
    def request_stop(self, reason: str = "STOP", *, cancel: bool = False) -> None:
        with self._state_lock:
            already = self.abort.is_set()
            self.abort.set()
            self._generation += 1
            self.armed = False
            self.phase = "STOP"
            self.action = "stop"
            self.note = f"{reason} · {SAFETY_NOTE}"
            if not already:
                self.last_error = reason if reason != "STOP" else ""
        demo = self.range6.demo
        if demo and not demo.abort.is_set():
            demo.stop(reason)
        if not demo and not already and self.link is not None:
            sent = self.link.raw_stop()
            self._log_event(f"STOP · envoi série={'ok' if sent else 'impossible'} · {reason}")
        else:
            self._log_event(f"STOP · {reason}")

        with self._session_lock:
            if demo and not (self.workflows and self.workflows.active):
                self.cameras.stop()
            self._end_session(cancel)

    def _end_session(self, cancel: bool) -> None:
        if self.workflows and self.workflows.active:
            try:
                if cancel:
                    self.workflows.decide("CANCEL")
                self.workflows.observe(self._camera_status())
            finally:
                try:
                    self.workflows.finish("CANCELLED" if cancel else "INTERRUPTED")
                finally:
                    if hasattr(self.cameras, "stop"):
                        self.cameras.stop()

    def operator_stop(self, cancel: bool = False) -> None:
        # Before arming, ending acquisition needs no serial command.
        if self.busy.acquire(False):
            try:
                with self._session_lock:
                    if self.range6.end_idle():
                        return
                    with self._state_lock:
                        idle = (self.range6.demo is None and self.workflows is not None and self.phase == "OFF"
                                and not self.abort.is_set() and not self.armed)
                        if idle:
                            self._generation += 1
                            self.note = "Session terminée · prête pour une nouvelle acquisition"
                    if idle:
                        self._end_session(True)
                        return
            finally:
                self.busy.release()
        self.request_stop("Annulation opérateur" if cancel else "STOP opérateur", cancel=cancel)

    # ------------------------------------------------------------------ états / actions
    def _actions(self, phase: str) -> List[Dict[str, Any]]:
        return [{"command": command, "label": label, "requires_confirm": confirm}
                for command, label, confirm in PHASE_ACTIONS.get(phase, [])]

    def _campaign(self) -> Dict[str, Any]:
        if not self.synthetic:
            demo = self.range6.demo
            return {"phase": demo.phase if demo else self.phase, "armed": bool(demo and demo.armed),
                    "target_pose_source": "range6", "cycles": demo.i if demo else 0}
        status = self.poses.status()
        return {
            **status,
            "phase": self.phase,
            "armed": self.armed,
            "percent": self.percent,
            "target_index": self.target_index,
            "target_pose": None if self.target is None else [float(value) for value in self.target],
            "target_pose_source": "preset" if self.poses.presets else "poses30",
            "preset": ({"id": self.preset.id, "name": self.preset.name,
                        "fracture": list(self.preset.fracture),
                        "alignment": list(self.preset.alignment)} if self.preset else None),
            "trajectory_ready": bool(self.trajectory and self.trajectory.get("valid")),
            "base_measured": self.base is not None,
            "park_measured": self.park is not None,
        }

    def _models_status(self) -> Dict[str, Any]:
        try:
            return self.vision.status()
        except Exception as exc:  # noqa: BLE001
            return {"ready": False, "backend": "indisponible", "device": "aucun", "error": str(exc),
                    "gpu_active": False}

    def _camera_status(self) -> Dict[str, Any]:
        try:
            return self.cameras.status()
        except Exception as exc:  # noqa: BLE001
            return {"live": False, "mode_ok": False, "cameras": [], "detection_error": str(exc)}

    def _devices(self) -> Dict[str, Any]:
        devices = self._camera_status().get("devices", {}) if self.cameras is not None else {}
        return {
            "TOP": devices.get("TOP"),
            "SIDE": devices.get("SIDE"),
            "ESP": getattr(self.link, "device", None),
            "model": getattr(self.vision, "model_path", None) and str(self.vision.model_path),
        }

    def status(self) -> Dict[str, Any]:
        with self._state_lock:
            actions = self._actions(self.phase)
            with self._telemetry_lock:
                sequence = self._telemetry_seq
            features = _json_safe(self.features)
            q = None if self.q is None else [float(value) for value in self.q]
            rail = self.rail
            rail_direction = self.rail_direction
            trajectory = _json_safe(self.trajectory)
            residual = _json_safe(self.residual)
            measurement_checks = _json_safe(self.decision_checks[-12:])
            phase = self.phase
            armed = self.armed
            busy = self.busy.locked()
            stop = self.abort.is_set()
            note = self.note
            action = self.action
            error = self.last_error
            percent = self.percent
            target_index = self.target_index
            target = None if self.target is None else [float(value) for value in self.target]
            vision = self._models_status()
            cameras = self._camera_status()
            campaign = self._campaign()
            devices = self._devices()
            analysis_age = (None if self.analysis_stamp is None
                            else round(time.monotonic() - self.analysis_stamp, 2))
            beat_age = self._beat_age()
            reverse = self.reverse
            ticks = list(self.ticks) if self.ticks is not None else None
            rail_ticks = self.rail_ticks
            generation = self._generation
            last_pose_age = (None if not self._last_pose_at else
                             round(time.monotonic() - self._last_pose_at, 3))
            link_connected = bool(getattr(self.link, "connected", False))
            link_armed = bool(getattr(self.link, "armed", False))
        demo = self.range6.demo
        if demo:
            phase, armed, busy = demo.phase, demo.armed, demo.busy.locked()
            stop, note, generation = demo.abort.is_set(), demo.note, demo.gen
            if stop:
                phase, armed = "STOP", False
            actions = []
            beat_age = time.monotonic() - demo.beat
            vision = {**vision, "ready": demo.ready}
            link_connected, link_armed = demo.verified, armed
            reverse = demo.reverse
        return {
            "alignment_profile": "range6" if demo else "preset",
            "server": "orthoalign_live",
            "workflows": self.workflows.status() if self.workflows else None,
            "protocol": "OA6-P09",
            "synthetic": self.synthetic,
            "session_id": self.session_id,
            "sequence": sequence,
            "generation": generation,
            "phase": phase,
            "armed": armed,
            "busy": busy,
            "stop": stop,
            "note": note,
            "action": action,
            "error": error,
            "percent": percent,
            "q": q,
            "pose": q,
            "pose_source": "trajectoire firmware OA6-P09 · non mesurée par encodeur",
            "ticks": ticks,
            "rail": rail,
            "rail_direction": rail_direction,
            "rail_target": self.rail_target,
            "rail_ticks": rail_ticks,
            "gap_mm": self._gap_snapshot(rail, rail_direction),
            "target": target,
            "target_index": target_index,
            "features": features,
            "analysis_age_s": analysis_age,
            "vision": vision,
            "cameras": cameras,
            "devices": devices,
            "campaign": campaign,
            "trajectory": trajectory,
            "residual": residual,
            "measurement_checks": measurement_checks,
            "actions": actions,
            "primary_action": actions[0] if actions else None,
            "secondary_actions": actions[1:],
            "reverse": reverse,
            "swap_available": phase == "OFF" and not armed and not self.abort.is_set(),
            "heartbeat_age_s": None if not math.isfinite(beat_age) else round(beat_age, 2),
            "link": {"connected": link_connected, "armed": link_armed,
                     "port": getattr(self.link, "device", None)},
            "models": bool(vision.get("ready")),
            "ready": bool(vision.get("ready")),
            "live": bool(cameras.get("live")),
            "ports": [camera.get("node") for camera in cameras.get("cameras", [])],
            "res": "",
            "ref": self.base is not None,
            "cal": bool(vision.get("ready")),
            "cls": 0,
            "esp": getattr(self.link, "device", None),
            "probe_ok": False,
            "visual_ready": False,
            "visual_q": None,
            "bone_pose": None,
            "bone_offset": None,
            "bone_pose_source": None,
            "platform_pose": q,
            "last_pose_age_s": last_pose_age,
            "safety": SAFETY_NOTE,
            "calibration": self.calibration.describe(),
            "measurement_units": {"features": ["px", "px", "deg"],
                                  "pose": ["mm", "mm", "mm", "deg", "deg", "deg"]},
            "models_max": PERCENTAGES,
        }

    def _gap_snapshot(self, rail: Optional[float], direction: str) -> Optional[float]:
        if rail is None:
            return None
        try:
            return self.calibration.gap(rail, "approach" if direction == "approach" else "return")
        except Exception:
            return None

    def telemetry(self) -> Dict[str, Any]:
        status = self.status()
        with self._state_lock:
            q = None if self.q is None else [float(value) for value in self.q]
            rail = self.rail
            direction = self.rail_direction
            transforms: Optional[Dict[str, Any]] = None
            transform_error = ""
            if q is not None and rail is not None:
                try:
                    transforms = self.visual.transforms(q, rail, direction)
                except Exception as exc:  # noqa: BLE001
                    transform_error = str(exc)
        with self._telemetry_lock:
            self._telemetry_seq += 1
            sequence = self._telemetry_seq
        status.update({
            "schema": "orthoalign.live.telemetry.v1",
            "sequence": sequence,
            "stamp_ns": stamp_ns(),
            "stamp_iso": iso_now(),
            "source": "OA6-P09" if not self.synthetic else "SYNTHETIC_TEST",
            "commanded_transform": transforms,
            "transform_error": transform_error,
            "wall_clock": iso_now(),
        })
        status["status_sequence"] = status.get("sequence")
        return _json_safe(status)

    # ------------------------------------------------------------------ lancement
    def launch(self, action: str, payload: Mapping[str, Any]) -> Tuple[bool, str]:
        payload = dict(payload or {})
        with self._state_lock:
            phase = self.phase
            generation = self._generation
            armed = self.armed
            models_ready = bool(self._models_status().get("ready"))
        if action in ("stop", "cancel"):
            self.operator_stop(cancel=action == "cancel")
            return True, ""
        if not self.synthetic:
            return False, "Utiliser la campagne Range6"
        camera_only = action == "session" and phase == "STOP" and self.workflows is not None
        if self.abort.is_set() and not camera_only:
            return False, "STOP verrouillé · redémarrer le service après inspection"
        commands = [entry[0] for entry in PHASE_ACTIONS.get(phase, [])]
        if self.workflows:
            if action == "session" and phase in ("OFF", "NEAR", "STOP"):
                commands.append(action)
            elif not self.workflows.active:
                return False, "Démarrer une session"
            if action == "reject" and phase == "OUT":
                commands.append(action)
            if action in ("return", "reject"):
                plan = self.workflows.status()["plan"]
                if not plan or payload.get("plan_id") != plan["plan_id"] or payload.get("g") != generation:
                    return False, "Plan périmé ou absent"
        if action != "swap" and action not in commands:
            return False, f"étape incompatible ({phase})"
        if payload.get("g") is not None:
            try:
                if int(payload["g"]) != generation:
                    return False, "page/périmètre périmé · actualiser le Digital Twin"
            except (TypeError, ValueError):
                return False, "génération invalide"
        if action in ("arm", "simulate", "return", "resume") and payload.get("ok") is not True:
            return False, "confirmation du banc requise"
        if not self.busy.acquire(False):
            return False, "opération en cours"
        try:
            if self.range6.demo is not None:
                raise ValueError("Profil Range6 actif")
            if (self.abort.is_set() and not camera_only) or phase != self.phase or generation != self._generation:
                raise ValueError("Étape périmée")
            if action == "session":
                with self._session_lock:
                    self.workflows.start()
                    try:
                        self.cameras.start()
                    except Exception:
                        self.workflows.finish("INTERRUPTED")
                        raise
                    with self._state_lock:
                        if generation != self._generation or (self.abort.is_set() and not camera_only):
                            self.workflows.finish("INTERRUPTED")
                            if hasattr(self.cameras, "stop"):
                                self.cameras.stop()
                            raise ValueError("STOP verrouillé")
                        self._generation += 1
                        self.note = ("Session caméras ouverte · armement verrouillé" if camera_only else
                                     "Session ouverte · acquisition TOP et SIDE")
                        if not camera_only:
                            self.preset = self.trajectory = self.residual = None
                            self.target = self.target_index = None
                            self._clear_observation()
                self.busy.release()
                return True, ""
            if action in ("arm", "simulate"):
                self.poses.reload_presets()
            if action == "arm":
                if "pct" in payload:
                    raise ValueError("Client obsolète, recharger le Twin OA6")
                percent = 100  # fichier déjà dimensionné
                if armed:
                    raise ValueError("déjà armé")
                if not models_ready:
                    raise ValueError("modèle SEG en cours de chargement ou indisponible")
                if self.abort.is_set():
                    raise ValueError("STOP verrouillé")
                ok, why = validate_test_poses(percent, self.poses.tests)
                if not ok:
                    raise ValueError(f"autotest hors enveloppe : {why}")
                self.check()
                self.percent = percent
            elif action in ("simulate", "return", "resume", "reject"):
                if not models_ready:
                    raise ValueError("modèle SEG indisponible")
                self.check()
            elif action == "swap":
                if self.armed:
                    raise ValueError("référence active : inverser les vues avant l'armement")
                if phase != "OFF":
                    raise ValueError("inversion des vues possible uniquement avant armement")
            elif action == "measure":
                if phase in ("OUT", "MASK", "NEAR") and not models_ready:
                    raise ValueError("modèle SEG indisponible")
                self.check()
        except Exception as exc:  # noqa: BLE001
            self.busy.release()
            return False, str(exc)
        with self._state_lock:
            if self.abort.is_set():
                self.busy.release()
                return False, "STOP verrouillé"
            if self.workflows and action in ("return", "reject"):
                self.workflows.decide("VALIDATE" if action == "return" else "REJECT")
            self._generation += 1
            self.action = action
            self.phase = "BUSY"
            self.last_error = ""
        self._set_note(f"Action en cours : {action}")
        worker = threading.Thread(target=self._work, args=(action, phase, payload), daemon=True)
        worker.start()
        return True, ""

    def _work(self, action: str, previous_phase: str, payload: Mapping[str, Any]) -> None:
        try:
            self.check()
            if action == "swap":
                self.reverse = not self.reverse
                if self.cameras is not None:
                    self.cameras.reverse = self.reverse
                phase = "OFF"
            elif action == "arm":
                phase = self._do_arm(100)
            elif action == "simulate":
                phase = self._do_simulate()
            elif action == "reject":
                self._set_note("Nouvelle acquisition TOP/SIDE et vérification de la trajectoire")
                self._clear_observation()
                phase = self._after()
            elif action == "return":
                phase = self._do_return()
            elif action == "resume":
                phase = self._restored()
            elif action == "measure":
                phase = self._do_measure(previous_phase)
            else:
                raise ValueError(f"action inconnue : {action}")
            self.check()
            with self._state_lock:
                if self.abort.is_set():
                    return
                self.phase = phase
                self._generation += 1
                if self.workflows and phase == "NEAR" and action in ("return", "resume"):
                    self.workflows.finish("SUCCESS", self.q, _json_safe(self.residual))
        except Exception as exc:  # noqa: BLE001
            if not self.abort.is_set():
                self.request_stop(str(exc))
        finally:
            self.busy.release()

    # ------------------------------------------------------------------ cycle de campagne
    def _camera_pair(self) -> List[Any]:
        self.check()
        if self.cameras is None:
            raise BenchLinkError("gestionnaire de caméras absent")
        if hasattr(self.cameras, "require_ready"):
            self.cameras.require_ready()
        pair = self.cameras.snapshot()
        require(len(pair) == 2, "paire TOP/SIDE incomplète")
        pair = list(pair)
        if self.reverse:
            pair = pair[::-1]
        return pair

    def _measure(self) -> Optional[np.ndarray]:
        self.check()
        pair = self._camera_pair()
        self._set_note("Analyse SEG + OpenCV des deux vues")
        features: List[Dict[str, Any]] = []
        question_marks: List[str] = []
        for index, (frame, view) in enumerate(zip(pair, ("TOP", "SIDE"))):
            # frame est déjà remis dans l'ordre logique par _camera_pair().
            outcome = analyze(frame.preview, frame.raw, view, self.vision)
            physical_index = (index ^ int(self.reverse))
            if self.cameras is not None:
                self.cameras.set_overlay(physical_index, outcome.annotated)
            feature = outcome.as_dict()
            feature["timestamp"] = time.time()
            features.append(feature)
            if not outcome.valid:
                question_marks.append(f"{view}: {outcome.message}")
        self._set_analysis(features)
        if question_marks:
            self._log_event("Analyse incomplète · " + " ; ".join(question_marks))
        if not all(item.get("valid") and item.get("s") for item in features):
            return None
        matrix = np.asarray([item["s"] for item in features], dtype=float)
        return matrix if np.isfinite(matrix).all() else None

    def _set_analysis(self, features: List[Dict[str, Any]]) -> None:
        stamp = time.monotonic()
        with self._state_lock:
            self.features = features
            self.analysis_stamp = stamp
        self._save_analysis(features)

    def _save_analysis(self, features: List[Dict[str, Any]]) -> None:
        try:
            folder = self.logs_root / "live" / time.strftime("%Y%m%d-%H%M%S")
            folder.mkdir(parents=True, exist_ok=True)
            payload = {
                "kind": "orthoalign.live.analysis",
                "stamp_iso": iso_now(),
                "q_commanded": None if self.q is None else [float(value) for value in self.q],
                "rail_deg": self.rail,
                "features": _json_safe(features),
                "measured": True,
                "source": "YOLO SEG + OpenCV",
            }
            (folder / "analysis.json").write_text(json.dumps(payload, indent=2), encoding="utf-8")
            if self.cameras is not None:
                try:
                    import cv2 as cv
                    for logical_index, feature in enumerate(features):
                        physical_index = logical_index ^ int(self.reverse)
                        overlay = getattr(self.cameras, "overlay", [None, None])[physical_index]
                        if overlay is not None:
                            cv.imwrite(str(folder / f"{feature.get('view', physical_index)}.jpg"), overlay)
                except Exception:
                    pass
        except OSError:
            pass

    @staticmethod
    def _feature(features: Sequence[Dict[str, Any]], index: int) -> Optional[Dict[str, Any]]:
        return features[index] if index < len(features) else None

    @staticmethod
    def _axis_slope(feature: Optional[Dict[str, Any]], fragment: str) -> Optional[float]:
        if not feature:
            return None
        for axis in feature.get("axes") or []:
            if isinstance(axis, dict) and axis.get("fragment") == fragment:
                try:
                    value = float(axis.get("slope"))
                except (TypeError, ValueError):
                    return None
                return value if math.isfinite(value) else None
        return None

    @staticmethod
    def _tip(feature: Optional[Dict[str, Any]], index: int) -> Optional[np.ndarray]:
        if not feature:
            return None
        tips = feature.get("tips") or []
        if len(tips) != 2:
            return None
        try:
            return np.asarray(tips[index], dtype=float)
        except (TypeError, ValueError):
            return None

    def _aggregate(self, samples: Sequence[Dict[str, Any]]) -> Tuple[np.ndarray, List[Dict[str, Any]]]:
        """Médiane des acquisitions fraîches (aucune valeur inventée)."""
        q = np.median(np.asarray([sample["q"] for sample in samples], dtype=float), axis=0)
        features: List[Dict[str, Any]] = []
        for index, first in enumerate(samples[0]["features"]):
            item = copy.deepcopy(first)
            values = np.asarray([sample["features"][index]["s"] for sample in samples], dtype=float)
            item["s"] = [float(value) for value in np.median(values, axis=0)]
            confidences = [float(sample["features"][index].get("confidence"))
                           for sample in samples
                           if sample["features"][index].get("confidence") is not None]
            if confidences:
                item["confidence"] = float(np.median(confidences))
            median_tips: List[List[float]] = []
            for tip_index in (0, 1):
                points = [self._tip(sample["features"][index], tip_index) for sample in samples]
                points = [point for point in points if point is not None]
                if len(points) == len(samples):
                    median_tips.append([float(value) for value in
                                        np.median(np.asarray(points, dtype=float), axis=0)])
            if len(median_tips) == 2:
                item["tips"] = median_tips
            item["aggregated"] = len(samples)
            features.append(item)
        return q, features

    def _stable(self, samples: Sequence[Dict[str, Any]]) -> List[Dict[str, Any]]:
        if len(samples) < 2:
            return list(samples)
        matrix = np.asarray([[feature["s"] for feature in sample["features"]]
                             for sample in samples], dtype=float)
        median = np.median(matrix, axis=0)
        inliers: List[Dict[str, Any]] = []
        for sample, values in zip(samples, matrix):
            if np.all(np.abs(values - median) <= SAMPLE_STABILITY[None, :]):
                inliers.append(sample)
        # Un masque qui conserve le jeu mais change l'axe des fragments est
        # aussi une valeur aberrante : les axes sont comparés à leur médiane.
        for fragment in ("T01", "T02"):
            slopes = [self._axis_slope(sample["features"][index], fragment)
                      for index in (0, 1) for sample in samples]
            if any(slope is None for slope in slopes):
                continue
            per_view = [np.asarray([self._axis_slope(sample["features"][index], fragment)
                                    for sample in samples], dtype=float)
                        for index in (0, 1)]
            medians = [float(np.median(values)) for values in per_view]
            filtered = []
            for sample in inliers:
                stable = True
                for index in (0, 1):
                    slope = self._axis_slope(sample["features"][index], fragment)
                    if slope is None or abs(slope - medians[index]) > MAX_AXIS_SLOPE_DRIFT:
                        stable = False
                        break
                if stable:
                    filtered.append(sample)
            inliers = filtered
        if len(inliers) < 2 and len(samples) == 2:
            # Deux mesures ne permettent pas une médiane robuste : il faut
            # qu'elles concordent directement.
            difference = np.abs(matrix[0] - matrix[1])
            if np.all(difference <= 2.0 * SAMPLE_STABILITY[None, :]):
                return list(samples)
        return inliers

    def _reference(self, kind: str) -> Tuple[str, List[Dict[str, Any]]]:
        if kind == "Retrait":
            return "référence proche", self.base_features
        if kind == "Proximité":
            return "retrait de référence", self.park_features
        if kind == "Bilan":
            return "référence proche", self.base_features
        return "aucune", []

    def _annotate(self, kind: str, features: List[Dict[str, Any]],
                  reference: Sequence[Dict[str, Any]], cause: str = "") -> None:
        for index, item in enumerate(features):
            item["step"] = kind
            item["cause"] = cause
            variation: Optional[Dict[str, float]] = None
            ref = self._feature(list(reference), index) if reference else None
            if ref and item.get("s") and ref.get("s"):
                variation = {
                    "gap_px": float(item["s"][0] - ref["s"][0]),
                    "lateral_px": float(item["s"][1] - ref["s"][1]),
                    "angle_deg": float(item["s"][2] - ref["s"][2]),
                }
                current_tip = self._tip(item, 0)
                ref_tip = self._tip(ref, 0)
                if current_tip is not None and ref_tip is not None:
                    variation["t01_px"] = float(np.linalg.norm(current_tip - ref_tip))
                current_t02 = self._tip(item, 1)
                ref_t02 = self._tip(ref, 1)
                if current_t02 is not None and ref_t02 is not None:
                    variation["t02_px"] = float(np.linalg.norm(current_t02 - ref_t02))
            item["variation"] = variation

    def _retract_safety(self, features: List[Dict[str, Any]]) -> Tuple[bool, str]:
        failures: List[str] = []
        for index, item in enumerate(features):
            base = self._feature(self.base_features, index)
            base_t01 = self._tip(base, 0)
            base_t02 = self._tip(base, 1)
            t01, t02 = self._tip(item, 0), self._tip(item, 1)
            if base is None or base_t01 is None or base_t02 is None or t01 is None or t02 is None:
                return False, "référence T01/T02 incomplète sur " + str(item.get("view"))
            for fragment in ("T01", "T02"):
                current_axis = self._axis_slope(item, fragment)
                base_axis = self._axis_slope(base, fragment)
                if current_axis is None or base_axis is None:
                    return False, f"{item.get('view')} : axe {fragment} absent"
                if abs(current_axis - base_axis) > MAX_AXIS_SLOPE_DRIFT:
                    failures.append(
                        f"{item.get('view')} : axe {fragment} instable "
                        f"({current_axis - base_axis:+.3f})")
            delta_gap = float(item["s"][0] - base["s"][0])
            t01_move = float(np.linalg.norm(t01 - base_t01))
            t02_drift = float(np.linalg.norm(t02 - base_t02))
            if delta_gap <= RETRACT_MIN_GAP_PX:
                failures.append(f"{item.get('view')} : jeu +{delta_gap:.1f} px (≤ 3 px)")
            if t01_move <= T01_MIN_MOVEMENT_PX:
                failures.append(f"{item.get('view')} : T01 n'a pas reculé ({t01_move:.1f} px)")
            if t02_drift > T02_MAX_DRIFT_PX:
                failures.append(f"{item.get('view')} : T02 a bougé ({t02_drift:.1f} px)")
        return (not failures, " ; ".join(failures))

    def _proximity_safety(self, features: List[Dict[str, Any]]) -> Tuple[bool, str]:
        if not self.park_features:
            return True, ""
        failures: List[str] = []
        for index, item in enumerate(features):
            park = self._feature(self.park_features, index)
            base = self._feature(self.base_features, index)
            t01, t02 = self._tip(item, 0), self._tip(item, 1)
            park_t01 = self._tip(park, 0)
            base_t02 = self._tip(base, 1)
            if park is None or t01 is None or t02 is None or park_t01 is None or base_t02 is None:
                return False, "référence de proximité incomplète sur " + str(item.get("view"))
            for fragment in ("T01", "T02"):
                current_axis = self._axis_slope(item, fragment)
                base_axis = self._axis_slope(base, fragment)
                if current_axis is None or base_axis is None:
                    return False, f"{item.get('view')} : axe {fragment} absent"
                if abs(current_axis - base_axis) > MAX_AXIS_SLOPE_DRIFT:
                    failures.append(
                        f"{item.get('view')} : axe {fragment} instable "
                        f"({current_axis - base_axis:+.3f})")
            gap = float(item["s"][0])
            if not gap < float(park["s"][0]) - 3.0:
                failures.append(f"{item.get('view')} : T01 n'est pas revenu près de T02")
            t01_move = float(np.linalg.norm(t01 - park_t01))
            if t01_move <= T01_MIN_MOVEMENT_PX:
                failures.append(f"{item.get('view')} : approche T01 insuffisante ({t01_move:.1f} px)")
            t02_drift = float(np.linalg.norm(t02 - base_t02))
            if t02_drift > T02_MAX_DRIFT_PX:
                failures.append(f"{item.get('view')} : T02 a bougé ({t02_drift:.1f} px)")
        return (not failures, " ; ".join(failures))

    def _observe(self, kind: str) -> Optional[np.ndarray]:
        """Acquisition fraîche bornée.

        La médiane n'est calculée qu'après rejet des valeurs aberrantes. Les
        critères de sécurité sont propres à chaque étape : le recul compare T01
        et T02 à la référence proche ; l'approche compare le jeu au retrait ; le
        bilan final affiche les résidus sans jamais les rendre bloquants.
        """
        if kind == "Fracture":
            why = "Paire absente"
            for attempt in range(1, 5):
                self.check()
                self._set_note(f"{kind} · analyse TOP et SIDE {attempt}/4")
                q = self._measure()
                self.check()
                if q is None:
                    why = "Masque incomplet"
                    self._record_decision(kind, attempt, why)
                    continue
                features = copy.deepcopy(self.features)
                self._annotate("Fracture", features, [])
                with self._state_lock:
                    self.features = features
                self.analysis_stamp = time.monotonic()
                return q
            self._set_note(why + " · vérifier les vues puis reprendre la mesure")
            return None

        target = {"Proximité": 2, "Retrait": 3, "Bilan": 3}.get(kind, 2)
        attempts = {"Proximité": 5, "Retrait": 7, "Bilan": 4}.get(kind, 4)
        required = {"Proximité": 2, "Retrait": 2, "Bilan": 1}.get(kind, 2)
        label, reference = self._reference(kind)
        samples: List[Dict[str, Any]] = []
        why = "Paire absente"
        for attempt in range(1, attempts + 1):
            self.check()
            self._set_note(f"{kind} · analyse TOP et SIDE {attempt}/{attempts}")
            q = self._measure()
            self.check()
            if q is None:
                why = "Masque incomplet"
                self._record_decision(kind, attempt, why)
                continue
            features = copy.deepcopy(self.features)
            if len(features) != 2 or not all(item.get("valid") and item.get("s") for item in features):
                why = "Mesure incomplète"
                self._record_decision(kind, attempt, why)
                continue
            if any(self._tip(features[index], tip_index) is None
                   for index in (0, 1) for tip_index in (0, 1)):
                why = "Extrémités T01/T02 absentes"
                self._record_decision(kind, attempt, why)
                continue
            samples.append({"q": np.asarray(q, dtype=float), "features": features})
            clean = self._stable(samples)
            if len(samples) < target:
                why = "Acquisitions fraîches insuffisantes"
                self._record_decision(kind, attempt, why)
                continue
            if len(clean) < required:
                why = "Valeurs aberrantes rejetées (moins de deux concordantes)"
                self._record_decision(kind, attempt, why)
                continue
            aggregate_q, aggregate = self._aggregate(clean)
            if kind == "Retrait":
                ok, cause = self._retract_safety(aggregate)
            elif kind == "Proximité":
                ok, cause = self._proximity_safety(aggregate)
            else:
                ok, cause = True, ""
            if not ok:
                why = cause or "Critère de sécurité non satisfait"
                self._record_decision(kind, attempt, why)
                continue
            self._annotate(kind, aggregate, reference)
            with self._state_lock:
                self.features = aggregate
            self.analysis_stamp = time.monotonic()
            self._save_analysis(aggregate)
            self._record_decision(kind, attempt, "accepté", ok=True)
            return aggregate_q
        if kind == "Bilan" and samples:
            clean = self._stable(samples) or samples
            aggregate_q, aggregate = self._aggregate(clean)
            self._annotate(kind, aggregate, reference)
            with self._state_lock:
                self.features = aggregate
            self.analysis_stamp = time.monotonic()
            self._save_analysis(aggregate)
            self._record_decision(kind, attempts, "accepté en fin de bilan", ok=True)
            return aggregate_q
        self._set_note(why + " · vérifier les vues puis reprendre la mesure")
        return None

    def _record_decision(self, kind: str, attempt: int, cause: str, ok: bool = False) -> None:
        self.decision_checks.append({
            "step": kind,
            "attempt": int(attempt),
            "accepted": bool(ok),
            "cause": str(cause),
            "at": iso_now(),
        })
        del self.decision_checks[:-80]

    def _residual_from(self, features: Sequence[Dict[str, Any]]) -> Optional[Dict[str, Any]]:
        if not self.base_features:
            return None
        views: List[Dict[str, Any]] = []
        for index, item in enumerate(features):
            base = self._feature(self.base_features, index)
            if base is None or not item.get("s") or not base.get("s"):
                continue
            views.append({
                "view": item.get("view"),
                "s": [float(value) for value in item["s"]],
                "base_s": [float(value) for value in base["s"]],
                "delta": {
                    "gap_px": float(item["s"][0] - base["s"][0]),
                    "lateral_px": float(item["s"][1] - base["s"][1]),
                    "angle_deg": float(item["s"][2] - base["s"][2]),
                },
                "cause": "Résidu de retour, non bloquant" if item.get("valid") else "Mesure indisponible",
            })
        return {"available": bool(views), "step": "Bilan", "views": views,
                "message": "Résidus de retour observés" if views else "Mesure finale indisponible"}

    def _move(self, target: Sequence[float]) -> np.ndarray:
        if self.rail is None or abs(self.rail - 180.0) > 1e-6:
            raise BenchLinkError("rail hors retrait (180 deg) : mouvement plateau interdit")
        with self._state_lock:
            self.features = []
            self.analysis_stamp = None
        q = self.link.move(target)
        with self._state_lock:
            self.q = np.asarray(q, dtype=float)
        return q

    def _move_axial(self, target: Sequence[float]) -> None:
        axial = (float(target[0]), 0.0, 0.0, 0.0, 0.0, 0.0)
        self._move(axial)

    def _slide(self, target: float) -> None:
        if self.rail is None:
            raise BenchLinkError("position S7 inconnue")
        target = float(target)
        require(self.calibration.min_deg <= target <= self.calibration.max_deg, "S7 hors plage 120..180")
        if target < self.rail:
            require(self.closeable(), "plateau non proche de HOME : approche S7 interdite")
        while abs(self.rail - target) > 1e-9:
            increment = 1.0 if abs(self.rail - self.calibration.near_reference_deg) < 10 else 5.0
            goal = float(self.rail + np.clip(target - self.rail, -increment, increment))
            goal = round(goal, 3)
            direction = self.calibration.direction_for(self.rail, goal)
            reply = self.link.query("rail %s" % _number(goal), "RAIL %s" % _number(goal), timeout=4.0)
            with self._state_lock:
                self.rail = goal
                self.rail_target = goal
                self.rail_direction = direction
                self.rail_ticks = self.calibration.rail_ticks(goal)
            self._log_event(reply)
        # Laisser la mécanique se stabiliser avant l'acquisition.
        time.sleep(0.5)

    def closeable(self) -> bool:
        if self.q is None:
            return False
        return near_home(self.q)

    def _show_home(self) -> None:
        with self._state_lock:
            self.q = np.zeros(6)
            self.features = []
            self.analysis_stamp = None

    def _do_arm(self, percent: int) -> str:
        self._camera_pair()
        self._set_note("Armement · ouverture du port OA6-P09")
        # Le heartbeat est déjà contrôlé par le serveur; le lien ajoute camera + UI.
        self.link.open()
        self.link.query("limit 120", "LIMIT 120")
        self._set_note("Mise à HOME du plateau")
        self.link.move(ZERO, arm=True)
        self.armed = True
        with self._state_lock:
            self.rail = 180.0
            self.rail_direction = "return"
            self.rail_target = 180.0
            self.rail_ticks = self.calibration.rail_ticks(180.0)
        labels = [axis + sign for axis in AXES for sign in (" +", " −")]
        require(len(self.poses.tests)==len(labels), "12 tests attendus")
        for label, test in zip(labels, self.poses.tests):
            target = scaled_pose(test, percent)
            self._set_note("Autotest · " + label)
            self._move(target)
            self._move(ZERO)
        self.check()
        require(self.rail == 180 and self.closeable(), "COMBO exige HOME et rail retiré")
        self._set_note("Autotest · COMBO 6 DDL")
        home = self.link.move(ZERO, combo=True)
        with self._state_lock:
            self.q = np.asarray(home, dtype=float)
        self.check()
        self._set_note("Test S7 · approche vers 120 deg")
        self._slide(120.0)
        self._set_note("Référence visuelle proche")
        result = self._baseline()
        return result

    def _baseline(self) -> str:
        measured = self._observe("Proximité")
        if measured is None:
            return "BASE"
        self.base = measured
        with self._state_lock:
            self.base_features = copy.deepcopy(self.features)
        self._set_note("Référence proche enregistrée · retrait de T01 vers 180 deg")
        self._slide(180.0)
        return self._verify_park()

    def _verify_park(self) -> str:
        measured = self._observe("Retrait")
        if measured is None:
            return "CHECK"
        self.park = measured
        with self._state_lock:
            self.park_features = copy.deepcopy(self.features)
        self._set_note("Retrait détecté · confirmer visuellement le dégagement avant de simuler")
        return "READY"

    def _do_simulate(self) -> str:
        if self.rail is None:
            raise BenchLinkError("rail non initialisé")
        if abs(self.rail - 120.0) < 1e-6:
            if self._observe("Proximité") is None:
                return "NEAR"
            if self._retract() != "READY":
                return "CHECK"
        elif self._observe("Retrait") is None:
            return "CHECK"
        require(self.rail is not None and abs(self.rail - 180.0) < 1e-6,
                "S7 doit être en retrait à 180 deg")
        require(self.closeable(), "position de plateforme incompatible avec un déplacement")
        self.check()
        if self.q is not None and np.any(self.q):
            ok, reason = check_path(self.q, ZERO)
            require(ok, f"retour HOME refusé : {reason}")
            self._move(ZERO)
        selection = self.poses.next_pose()
        target = scaled_pose(selection["pose"], self.percent)
        if not valid_pose(target):
            raise BenchLinkError("pose sélectionnée hors enveloppe OA6")
        trajectory = validate_trajectory(selection["pose"], self.percent, selection["alignment"])
        if not trajectory.get("valid"):
            raise BenchLinkError(f"trajectoire refusée : {trajectory.get('errors')}")
        with self._state_lock:
            self.preset = selection["preset"]
            self.target = np.asarray(target, dtype=float)
            self.target_index = int(selection["index"])
            self.trajectory = trajectory
        if self.preset:
            self._log_event(f"F{self.preset.id} · {self.preset.name} · fracture {self.preset.fracture}"
                            f" · alignement {self.preset.alignment}")
        self._set_note("Commande de la fracture · translation axiale puis pose")
        self._clear_observation()
        self.residual = None
        self._move_axial(target)
        self._move(target)
        self._last_pose_at = time.monotonic()
        return self._after()

    def _retract(self) -> str:
        self._set_note("Retrait de T01 vers 180 deg")
        self._clear_observation()
        self._slide(180.0)
        return self._verify_park()

    def _clear_observation(self) -> None:
        with self._state_lock:
            self.features = []
            self.analysis_stamp = None
            self.target_observations = None

    def _after(self) -> str:
        if self._observe("Fracture") is None:
            return "MASK"
        if self.workflows:
            require(self.target is not None and self.q is not None, "pose de fracture absente")
            require(np.allclose(self.q, self.target, atol=2e-4), "consigne de fracture incohérente")
            alignment = self.preset.alignment if self.preset else ZERO
            self.trajectory = validate_trajectory(self.target, 100, alignment)
            require(self.trajectory["valid"], "trajet de retour refusé")
            self.workflows.propose(self.q, alignment)
        self._set_note("Mesures disponibles · vérifier le trajet de retour avant validation")
        return "OUT"

    def _do_return(self) -> str:
        if self.rail is None or abs(self.rail - 180.0) > 1e-6:
            raise BenchLinkError("S7 doit être en retrait pour le retour")
        if self.target is None or self.q is None:
            raise BenchLinkError("aucune pose de fracture active")
        if not np.allclose(np.asarray(self.q), self.target, atol=2e-4):
            raise BenchLinkError("la consigne plateau ne correspond pas à la pose de fracture")
        if self.trajectory is None or not self.trajectory.get("valid"):
            raise BenchLinkError("trajectoire de retour non validée")
        self._set_note("Trajet inverse · retour via HOME puis alignement préréglé")
        for waypoint in self.trajectory["return"][1:]:
            self._move(waypoint)
        self._last_pose_at = time.monotonic()
        return self._restored()

    def _restored(self) -> str:
        if self._observe("Retrait") is None:
            return "REST"
        self._set_note("Consigne finale atteinte · approche S7 vers 120 deg")
        self._clear_observation()
        self._slide(120.0)
        return self._final()

    def _final(self) -> str:
        residual = self._observe("Bilan")
        self.residual = self._residual_from(self.features) if residual is not None else None
        self.cycles += 1
        if self.target is not None and self.trajectory is not None:
            self.poses.increment_cycles()
            self.poses.record_completed(
                index=self.target_index if self.target_index is not None else -1,
                pose=[float(value) for value in self.target],
                forward=self.trajectory.get("forward", []),
                returned=self.trajectory.get("return", []), cycles=self.cycles)
        self._set_note("Retour commandé · résidus disponibles (non bloquants)" if residual is not None
                       else "Retour commandé · mesure finale indisponible")
        return "NEAR"

    def _do_measure(self, phase: str) -> str:
        if phase == "NEAR":
            if self._observe("Proximité") is not None:
                self._set_note("Référence proche retrouvée")
            return "NEAR"
        if phase == "CHECK":
            return self._verify_park()
        if phase == "BASE":
            return self._baseline()
        if phase == "FINAL":
            return self._final()
        if phase in ("MASK", "OUT"):
            return self._after()
        if phase in ("OFF",):
            raise BenchLinkError("aucune référence active")
        raise BenchLinkError("mesure non disponible à cette étape")

    # ------------------------------------------------------------------ diagnostic
    def diagnostic(self) -> Dict[str, Any]:
        return {
            "run_as_uid": os.getuid() if hasattr(os, "getuid") else None,
            "session_id": self.session_id,
            "phase": self.phase,
            "armed": self.armed,
            "busy": self.busy.locked(),
            "stop": self.abort.is_set(),
            "models": self._models_status(),
            "cameras": self._camera_status(),
            "link": {"port": getattr(self.link, "device", None),
                     "connected": getattr(self.link, "connected", False),
                     "protocol": "OA6-P09", "baud": 115200, "channel_s7": 6},
            "calibration": self.calibration.describe(),
            "campaign": self._campaign(),
            "uom": {"pose": "mm/deg (interne), m/rad (ROS2)", "vision": "px/deg"},
            "safety": SAFETY_NOTE,
        }

    def image_bytes(self, index: int, *, annotated: bool = False) -> Optional[bytes]:
        try:
            import cv2 as cv
            if self.cameras is None:
                return None
            demo = self.range6.demo
            physical = int(index) ^ int(demo.reverse if demo else self.reverse)
            display = demo.eye.display if demo and annotated else None
            image = display[index][0] if display else self.cameras.preview(physical, annotated=annotated and not demo)
            if image is None:
                if annotated:
                    image = self.cameras.preview(physical, annotated=False)
                if image is None:
                    image = self.cameras.display_image(physical, annotated=False)
            ok, encoded = cv.imencode(".jpg", image, [cv.IMWRITE_JPEG_QUALITY, 82])
            return encoded.tobytes() if ok else None
        except Exception:
            return None

    def latest_overlay(self, index: int) -> Optional[Any]:
        if self.cameras is None:
            return None
        return self.cameras.preview(int(index) ^ int(self.reverse), annotated=True)


def _number(value: float) -> str:
    text = ("%.3f" % float(value)).rstrip("0").rstrip(".")
    return text if text not in ("", "-0") else "0"


# Variable de commodité pour l'import du contrôleur par le serveur.
DEFAULT_PERCENT = 100
