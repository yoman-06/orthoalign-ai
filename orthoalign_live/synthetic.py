"""Mode de test logiciel à télémétrie synthétique explicitement identifié.

Aucun port série ni caméra physique n'est ouvert. Le contrôleur réutilise la
vraie machine d'état, les 30 poses, la calibration S7 et les transformations
3D, mais avec un firmware/caméras/vision simulés. Ce mode ne doit jamais être
présenté comme une validation du matériel réel.
"""
from __future__ import annotations

import math
import time
from pathlib import Path
from typing import Any, Callable, Dict, List, Optional, Sequence, Tuple

import cv2 as cv
import numpy as np

from .accelerate import Resizer
from .cameras import Frame
from .controller import ZERO, _json_safe, iso_now, stamp_ns
from .controller import LiveController
from .firmware import BenchLinkError
from .kinematics import (encode_error, interpolate, preview_pwm, valid_pose)
from .pose_bank import PoseBank
from .calibration import S7Calibration
from .visual import VisualModel

SYNTHETIC_NOTICE = ("TÉLÉMÉTRIE SYNTHÉTIQUE DE TEST · aucun ESP32, aucune caméra, "
                    "aucun mouvement physique. Ne pas utiliser comme preuve d'essai banc.")


class SyntheticVision:
    def __init__(self) -> None:
        self.ready = True
        self.backend = "SYNTHÉTIQUE (aucune inférence)"
        self.device = "AUCUN MATÉRIEL"

    def preload(self, *, warmup: bool = False) -> Dict[str, Any]:
        return self.status()

    def status(self) -> Dict[str, Any]:
        return {
            "model": "SYNTHETIC",
            "model_exists": True,
            "ready": True,
            "loading": False,
            "error": "",
            "backend": self.backend,
            "device": self.device,
            "engine": self.backend,
            "precision": "N/A",
            "last_inference_ms": 0.0,
            "load_ms": 0.0,
            "warmup_ms": None,
            "tensorrt_python": False,
            "tensorrt_version": "",
            "onnxruntime_version": "",
            "resize_backend": "SYNTHÉTIQUE",
            "gpu_available": False,
            "gpu_active": False,
            "backend_errors": [],
            "honest": True,
            "synthetic": True,
        }


class SyntheticCameras:
    """Deux vues dessinées localement, 960x540, sans accès /dev/video*."""

    live_flag = True
    reverse = False
    devices = {"TOP": "SYNTHETIC-TOP", "SIDE": "SYNTHETIC-SIDE"}
    require_2k = False

    def __init__(self) -> None:
        self._seq = [0, 0]
        self._previews = [self._draw("TOP"), self._draw("SIDE")]
        self._overlays: List[Optional[np.ndarray]] = [None, None]
        self._started = False
        self._frames = [0, 0]

    def _draw(self, view: str) -> np.ndarray:
        image = np.full((540, 960, 3), (22, 31, 40), np.uint8)
        cv.rectangle(image, (0, 0), (959, 539), (56, 82, 102), 2)
        cv.putText(image, f"{view} · TÉLÉMÉTRIE SYNTHÉTIQUE", (24, 38),
                   cv.FONT_HERSHEY_SIMPLEX, 0.62, (100, 220, 255), 2, cv.LINE_AA)
        # Fragments stylisés, sans valeur métrique.
        cv.rectangle(image, (235, 205), (440, 335), (80, 120, 150), -1)
        cv.rectangle(image, (510, 205), (715, 335), (90, 130, 160), -1)
        cv.line(image, (235, 270), (715, 270), (170, 190, 210), 1)
        cv.putText(image, "T01", (300, 300), cv.FONT_HERSHEY_SIMPLEX, 0.55, (230, 235, 240), 1, cv.LINE_AA)
        cv.putText(image, "T02", (570, 300), cv.FONT_HERSHEY_SIMPLEX, 0.55, (230, 235, 240), 1, cv.LINE_AA)
        cv.putText(image, "Aucun matériel connecté", (24, 515), cv.FONT_HERSHEY_SIMPLEX, 0.45,
                   (140, 170, 200), 1, cv.LINE_AA)
        return image

    def start(self) -> None:
        self._started = True

    def close(self) -> None:
        self._started = False

    def live(self) -> bool:
        return True

    def mode_ok(self) -> bool:
        return True

    def require_ready(self) -> None:
        return

    def snapshot(self) -> List[Frame]:
        now = time.monotonic()
        frames: List[Frame] = []
        for index in (0, 1):
            self._seq[index] += 1
            self._frames[index] += 1
            frames.append(Frame(stamp=now, preview=self._previews[index].copy(),
                                seq=self._seq[index], raw=self._previews[index].copy()))
        return frames

    def set_overlay(self, index: int, image: Optional[np.ndarray]) -> None:
        self._overlays[index % 2] = image

    def preview(self, index: int, *, annotated: bool = False) -> Optional[np.ndarray]:
        index %= 2
        if annotated and self._overlays[index] is not None:
            return self._overlays[index]
        return self._previews[index]

    def display_image(self, index: int, *, annotated: bool = False) -> np.ndarray:
        image = self.preview(index, annotated=annotated)
        return image if image is not None else self._previews[index % 2]

    def placeholder(self, text: str) -> np.ndarray:
        return self._previews[0].copy()

    def status(self) -> Dict[str, Any]:
        cameras = []
        for index, name in enumerate(("TOP", "SIDE")):
            cameras.append({
                "role": name, "node": f"SYNTHETIC-{name}", "connected": True,
                "width": 960, "height": 540, "fps_driver": 0.0, "fps_measured": 0.0,
                "fourcc": "SYNTH", "error": "", "alias_nodes": [], "usb_path": "",
                "name": "image synthétique", "frames": self._frames[index],
            })
        return {
            "live": True, "mode_ok": True, "require_2k": False,
            "requested": {"width": 960, "height": 540, "fps": 0.0, "fourcc": "SYNTH"},
            "cameras": cameras, "detection_error": "",
            "lease_error": "", "devices": {"TOP": "SYNTHETIC-TOP", "SIDE": "SYNTHETIC-SIDE"},
            "reverse": self.reverse, "preview": {"width": 960, "height": 540},
            "synthetic": True, "notice": SYNTHETIC_NOTICE,
        }


COMBO_STEPS = 240


def combo_pose(k: int, steps: int = COMBO_STEPS) -> np.ndarray:
    """Formule de OA6_P09/Combo.h, en consignes plateau (jamais des PWM)."""
    if k <= 0 or k >= steps:
        return np.zeros(6, dtype=float)
    u = 2.0 * math.pi * k / steps
    e = 0.95 * 0.5 * (1.0 - math.cos(u))
    s, c = math.sin(2.0 * u), math.cos(2.0 * u)
    return np.asarray([
        e * (1.65 + 0.30 * s), e * 9.2 * c, e * 1.65 * s,
        e * 5.0 * math.sin(u), e * 0.55 * s, e * 1.15 * c,
    ], dtype=float)


class SyntheticLink:
    """Firmware OA6-P09 simulé : même protocole, aucun port série."""

    def __init__(self, on_pose: Any = None, check: Any = None, on_log: Any = None, *,
                 step_delay: float = 0.008, rail_delay: float = 0.01, steps: int = 20,
                 combo_delay: float = 0.02,
                 rail_ticks_fn: Optional[Callable[[float], int]] = None) -> None:
        self.on_pose = on_pose
        self.check = check or (lambda: None)
        self.on_log = on_log or (lambda message: None)
        self.device = "synthetic://oa6-p09"
        self.connected = False
        self.verified = False
        self.armed = False
        self.q: Optional[np.ndarray] = None
        self.ticks: Optional[List[int]] = None
        self.rail_ticks: Optional[int] = None
        self.rail: float = 180.0
        self.raw_stopped = False
        self.step_delay = float(step_delay)
        self.rail_delay = float(rail_delay)
        self.steps = max(1, int(steps))
        self.combo_delay = float(combo_delay)
        self.rail_ticks_fn = rail_ticks_fn

    def open(self) -> None:
        self.connected = True
        self.verified = True
        self.armed = False
        self.q = np.zeros(6)
        self.rail = 180.0
        self.raw_stopped = False
        self._publish(self.q, 180.0)

    def query(self, command: str, expected: str, timeout: float = 2.5) -> str:
        self.check()
        if command == "id":
            return "OA6 ACTIVE" if self.armed else "OA6 READY"
        if command.startswith("limit"):
            return expected
        if command.startswith("rail "):
            try:
                self.rail = float(command.split()[1])
            except Exception as exc:
                raise BenchLinkError(f"rail invalide : {exc}") from exc
            if self.rail_delay > 0:
                time.sleep(self.rail_delay)
            return expected
        if command == "s7":
            return "S7 SYNTHETIC"
        raise BenchLinkError(f"synthetic: commande non simulée {command!r} ({expected})")

    def _publish(self, q: Sequence[float], rail: float) -> None:
        ticks = [0] * 6
        rail_ticks = 0
        if self.rail_ticks_fn is not None:
            try:
                rail_ticks = int(self.rail_ticks_fn(rail))
            except Exception:
                rail_ticks = 0
        if self.on_pose:
            try:
                self.on_pose([float(value) for value in q], ticks, rail_ticks)
            except Exception:
                pass

    def move(self, target: Sequence[float], *, arm: bool = False, timeout: float = 5.0,
             combo: bool = False) -> np.ndarray:
        self.check()
        target_array = np.round(np.asarray(target, dtype=float), 4)
        if target_array.shape != (6,):
            raise BenchLinkError("pose 6D attendue")
        if encode_error(target_array) is not None:
            raise BenchLinkError("cible refusée par l'enveloppe OA6 (synthétique)")
        if combo:
            if arm or not self.armed:
                raise BenchLinkError("COMBO synthétique : banc non armé")
            if self.rail != 180.0:
                raise BenchLinkError("COMBO synthétique : rail non retiré")
            if self.q is None or np.max(np.abs(self.q)) > 1e-6 or np.any(target_array != 0):
                raise BenchLinkError("COMBO synthétique : HOME requis")
            start = np.zeros(6)
            for step in range(0, COMBO_STEPS + 1):
                self.check()
                pose = combo_pose(step)
                error = encode_error(pose)
                if error:
                    raise BenchLinkError(f"COMBO synthétique invalide au pas {step} : {error}")
                if abs(pose[0]) > 7.0 or abs(pose[1]) > 10.0:
                    raise BenchLinkError("COMBO synthétique hors enveloppe")
                ticks = preview_pwm(pose)["ticks"]
                if self.on_pose:
                    try:
                        self.on_pose(list(pose), [int(value) for value in ticks],
                                     int(self.rail_ticks_fn(180.0)) if self.rail_ticks_fn else 0)
                    except Exception:
                        pass
                if self.combo_delay > 0:
                    time.sleep(self.combo_delay)
            self.q = np.zeros(6)
            return self.q.copy()
        if not arm and not self.armed:
            raise BenchLinkError("banc synthétique non armé")
        if self.rail != 180.0 and not arm:
            raise BenchLinkError("rail non retiré (synthétique)")
        start = np.zeros(6) if self.q is None else self.q.copy()
        if arm:
            start = np.zeros(6)
            self.armed = False
        steps = self.steps
        for step in range(1, steps + 1):
            self.check()
            pose = interpolate(start, target_array, step, steps)
            error = encode_error(pose)
            if error:
                raise BenchLinkError(f"trajectoire synthétique invalide : {error}")
            ticks = preview_pwm(pose)["ticks"]
            if self.on_pose:
                try:
                    self.on_pose(list(pose), [int(value) for value in ticks], 0)
                except Exception:
                    pass
            if self.step_delay > 0:
                time.sleep(self.step_delay)
        self.q = target_array.copy()
        self.armed = True
        return self.q.copy()

    def raw_stop(self) -> bool:
        self.armed = False
        self.raw_stopped = True
        return True

    def close(self) -> None:
        self.connected = False
        self.armed = False


class SyntheticController(LiveController):
    """Le vrai cycle opérateur, avec des données de banc explicitement simulées."""

    def __init__(self, *, logs_root: Optional[Path | str] = None, fast: bool = False) -> None:
        cameras = SyntheticCameras()
        vision = SyntheticVision()
        calibration = S7Calibration.load()
        state_path = (Path(logs_root) if logs_root else Path(__file__).resolve().parent.parent / "logs")
        state_path.mkdir(parents=True, exist_ok=True)
        poses = PoseBank(state_path=state_path / "campaign_oa6_v2_synthetic.json")
        visual = VisualModel(calibration)
        link = SyntheticLink(step_delay=0.0 if fast else 0.008,
                             rail_delay=0.0 if fast else 0.01,
                             combo_delay=0.0 if fast else 0.02,
                             steps=4 if fast else 20,
                             rail_ticks_fn=calibration.rail_ticks)
        super().__init__(cameras=cameras, vision=vision, poses=poses, calibration=calibration,
                         visual=visual, link=link, logs_root=logs_root, synthetic=True,
                         preload_models=False)
        link.check = self._require_live_conditions
        link.on_pose = self._on_pose
        link.on_log = self._log_event
        self.synthetic_notice = SYNTHETIC_NOTICE

    def status(self) -> Dict[str, Any]:
        payload = super().status()
        payload["synthetic_notice"] = SYNTHETIC_NOTICE
        payload["source"] = "SYNTHETIC_TEST"
        return payload

    def telemetry(self) -> Dict[str, Any]:
        payload = super().telemetry()
        payload["source"] = "SYNTHETIC_TEST"
        payload["synthetic_notice"] = SYNTHETIC_NOTICE
        payload["entities_connected"] = False
        return payload

    def _gap_px(self) -> float:
        rail = 120.0 if self.rail is None else float(self.rail)
        return max(10.0, min(80.0, 10.0 + (rail - 120.0) * 70.0 / 60.0))

    def _render_feature(self, image: np.ndarray, view: str, gap_px: float) -> np.ndarray:
        canvas = image.copy()
        name = "TOP" if view == "TOP" else "SIDE"
        cv.putText(canvas, f"{name} · DONNÉES SYNTHÉTIQUES · aucun matériel", (24, 70),
                   cv.FONT_HERSHEY_SIMPLEX, 0.52, (80, 220, 255), 1, cv.LINE_AA)
        # T02 reste fixe (hexapode) ; T01 se déplace avec le rail S7.
        t01_tip = 510 - int(gap_px)
        cv.rectangle(canvas, (t01_tip - 180, 215), (t01_tip, 325), (70, 180, 120), -1)
        cv.rectangle(canvas, (510, 215), (700, 325), (70, 140, 230), -1)
        cv.line(canvas, (t01_tip - 180, 270), (t01_tip, 270), (255, 240, 90), 2)
        cv.line(canvas, (510, 270), (700, 270), (255, 240, 90), 2)
        cv.circle(canvas, (t01_tip, 270), 5, (0, 255, 255), -1)
        cv.circle(canvas, (510, 270), 5, (0, 255, 255), -1)
        cv.putText(canvas, f"écart projeté {gap_px:.1f} px", (250, 380),
                   cv.FONT_HERSHEY_SIMPLEX, 0.55, (230, 235, 240), 1, cv.LINE_AA)
        return canvas

    def _measure(self) -> Optional[np.ndarray]:
        # Version synthétique : aucune inférence, aucune image réelle.
        self.check()
        pair = self._camera_pair()
        gap_px = self._gap_px()
        features = []
        for index, (frame, view) in enumerate(zip(pair, ("TOP", "SIDE"))):
            overlay = self._render_feature(frame.preview, view, gap_px)
            physical = index ^ int(self.reverse)
            if hasattr(self.cameras, "set_overlay"):
                self.cameras.set_overlay(physical, overlay)
            features.append({
                "view": view,
                "message": f"T01 · T02 synthétiques | X {gap_px:.1f} px · décalage +0.0 px · angle +0.00°",
                "valid": True,
                "s": [gap_px, 0.0, 0.0],
                "tips": [[510.0 - gap_px, 270.0], [510.0, 270.0]],
                "keypoints": [],
                "axes": [{"fragment": "T01", "slope": 0.0, "intercept": 270.0},
                         {"fragment": "T02", "slope": 0.0, "intercept": 270.0}],
                "confidence": 0.95, "classes": [0, 0],
                "units": {"s": ["px", "px", "deg"], "tips": "px image 960x540"},
                "synthetic": True, "timestamp": time.time(),
            })
        with self._state_lock:
            self.features = features
            self.analysis_stamp = time.monotonic()
        return np.asarray([item["s"] for item in features], dtype=float)
