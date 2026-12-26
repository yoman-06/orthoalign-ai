"""Gestionnaire unique des deux caméras physiques du banc.

Un seul processus ouvre les deux caméras. Les images brutes 2560x1440 restent
locales pour la vision ; seules des vignettes 960x540 sont exposées au réseau.
"""
from __future__ import annotations

import os
import threading as th
import time
from dataclasses import dataclass, field
from typing import Any, Callable, Dict, List, Optional, Tuple

import numpy as np

from .devices import (DEFAULT_FPS, DEFAULT_HEIGHT, DEFAULT_WIDTH, DeviceError,
                      PhysicalCamera, detect_cameras)
from .hardware_lock import HardwareBusy, HardwareLease

try:
    import cv2 as cv
except Exception:  # pragma: no cover
    cv = None  # type: ignore[assignment]

PREVIEW_WIDTH = 960


@dataclass
class Frame:
    stamp: float
    preview: np.ndarray
    seq: int
    raw: np.ndarray


@dataclass
class CameraRuntime:
    requested: str = ""
    node: str = ""
    connected: bool = False
    width: int = 0
    height: int = 0
    fps_driver: float = 0.0
    fps_measured: float = 0.0
    fourcc: str = ""
    error: str = ""
    frames: int = 0
    last_frame_at: float = 0.0
    alias_nodes: Tuple[str, ...] = ()
    usb_path: str = ""
    name: str = ""


def _placeholder(text: str, width: int = PREVIEW_WIDTH, height: int = 540) -> np.ndarray:
    image = np.full((height, width, 3), 18, np.uint8)
    if cv is not None:
        cv.putText(image, text, (30, height // 2), cv.FONT_HERSHEY_SIMPLEX, 0.75,
                   (180, 205, 220), 2, cv.LINE_AA)
    return image


class CameraPair:
    """Deux lecteurs continus, un seul propriétaire, données brutes locales."""

    def __init__(self, *, width: int = DEFAULT_WIDTH, height: int = DEFAULT_HEIGHT,
                 fps: float = DEFAULT_FPS, preview_width: int = PREVIEW_WIDTH,
                 require_2k: Optional[bool] = None, detector: Optional[Callable[..., Dict[str, Any]]] = None,
                 auto_start: bool = True) -> None:
        self.width = int(width)
        self.height = int(height)
        self.fps = float(fps)
        self.preview_width = int(preview_width)
        self.preview_height = int(round(preview_width * 9.0 / 16.0))
        if require_2k is None:
            require_2k = os.environ.get("ORTHO_REQUIRE_2K", "1").strip().lower() not in ("0", "false", "no")
        self.require_2k = bool(require_2k)
        self.detector = detector or detect_cameras
        self.devices: Dict[str, PhysicalCamera] = {}
        self.detection_error = ""
        self.detection_info: Dict[str, Any] = {}
        self.runtime = [CameraRuntime(requested="attente"), CameraRuntime(requested="attente")]
        self.data: List[Optional[Frame]] = [None, None]
        self.overlay: List[Optional[np.ndarray]] = [None, None]
        self.seq = [0, 0]
        self.exit = False
        self.enabled = False
        self.reverse = False
        self.started_at = 0.0
        self._lock = th.RLock()
        self._lease = HardwareLease("cameras")
        self._lease_error = ""
        self._supervisor: Optional[th.Thread] = None
        self._readers: List[th.Thread] = []
        self._reader_devices: List[Optional[PhysicalCamera]] = [None, None]
        if auto_start:
            self.start()

    # ------------------------------------------------------------------ cycle de vie
    def start(self) -> None:
        if self.exit:
            # Let the previous capture release its devices before starting new readers.
            threads = [t for t in [self._supervisor, *self._readers] if t is not None]
            for thread in threads:
                thread.join(timeout=2)
            if any(thread.is_alive() for thread in threads):
                raise DeviceError("Arrêt caméra en cours, réessayer dans quelques secondes")
            self._supervisor = None
            self._readers.clear()
            self._reader_devices = [None, None]
        with self._lock:
            if self.enabled:
                return
            self.exit = False
            self.enabled = True
            self.started_at = time.monotonic()
            try:
                self._lease.acquire()
                self._lease_error = ""
            except HardwareBusy as exc:
                self._lease_error = str(exc)
                self.detection_error = str(exc)
                self._supervisor = th.Thread(target=self._supervise, name="ortho-camera-supervisor",
                                             daemon=True)
                self._supervisor.start()
                return
        self._discover()
        with self._lock:
            if self.devices:
                for index in (0, 1):
                    if self._reader_devices[index] is None:
                        self._spawn_reader(index)
            if self._supervisor is None:
                self._supervisor = th.Thread(target=self._supervise, name="ortho-camera-supervisor",
                                             daemon=True)
                self._supervisor.start()

    def stop(self) -> None:
        self.enabled = False
        self.exit = True
        with self._lock:
            self.data = [None, None]
            self.overlay = [None, None]
            for camera in self.runtime:
                camera.connected = False
                camera.error = "caméra arrêtée"
                camera.fps_measured = 0.0
        self._lease.release()

    def close(self) -> None:
        self.stop()
        for thread in self._readers:
            thread.join(timeout=0.8)
        if self._supervisor is not None:
            self._supervisor.join(timeout=0.8)

    # ------------------------------------------------------------------ découverte
    def _discover(self) -> bool:
        try:
            info = self.detector(width=self.width, height=self.height, fps=self.fps)
        except Exception as exc:  # noqa: BLE001
            self.detection_error = str(exc)
            self.detection_info = {}
            self.devices = {}
            for index, runtime in enumerate(self.runtime):
                runtime.error = str(exc)
                runtime.connected = False
            return False
        self.detection_error = ""
        self.detection_info = {key: value for key, value in info.items()
                               if key not in ("TOP", "SIDE")}
        top, side = info.get("TOP"), info.get("SIDE")
        if not top or not side:
            self.detection_error = "deux caméras physiques sont requises"
            return False
        self.devices = {"TOP": top, "SIDE": side}
        with self._lock:
            for index, name in enumerate(("TOP", "SIDE")):
                device = self.devices[name]
                runtime = self.runtime[index]
                if runtime.requested != device.node:
                    runtime.requested = device.node
                runtime.node = device.node
                runtime.alias_nodes = device.nodes
                runtime.usb_path = device.usb_path
                runtime.name = device.name
        return True

    def _supervise(self) -> None:
        while not self.exit:
            if not self.enabled:
                time.sleep(0.2)
                continue
            if not self._lease.held:
                try:
                    self._lease.acquire()
                    self._lease_error = ""
                    self.detection_error = ""
                except HardwareBusy as exc:
                    self._lease_error = str(exc)
                    self.detection_error = str(exc)
                    time.sleep(1.5)
                    continue
            need = any(reader is None for reader in self._reader_devices) or not self.devices
            if need:
                self._discover()
                if self.devices:
                    with self._lock:
                        for index in (0, 1):
                            if self._reader_devices[index] is None:
                                self._spawn_reader(index)
            time.sleep(1.5)

    def _spawn_reader(self, index: int) -> None:
        if self._reader_devices[index] is not None:
            return
        device = self.devices.get("TOP" if index == 0 else "SIDE")
        if device is None:
            return
        self._reader_devices[index] = device
        thread = th.Thread(target=self._reader, args=(index, device), name=f"ortho-camera-{index}",
                           daemon=True)
        self._readers.append(thread)
        thread.start()

    # ------------------------------------------------------------------ capture
    def _reader(self, index: int, device: PhysicalCamera) -> None:
        runtime = self.runtime[index]
        backend = cv.CAP_V4L2 if hasattr(cv, "CAP_V4L2") else cv.CAP_ANY
        while not self.exit:
            if not self.enabled:
                time.sleep(0.1)
                continue
            cap = None
            try:
                cap = cv.VideoCapture(device.node, backend)
                if not cap.isOpened():
                    raise DeviceError(f"{device.node} inaccessible")
                cap.set(cv.CAP_PROP_FOURCC, cv.VideoWriter_fourcc(*"MJPG"))
                cap.set(cv.CAP_PROP_FRAME_WIDTH, self.width)
                cap.set(cv.CAP_PROP_FRAME_HEIGHT, self.height)
                cap.set(cv.CAP_PROP_FPS, self.fps)
                cap.set(cv.CAP_PROP_BUFFERSIZE, 1)
                runtime.fps_driver = float(cap.get(cv.CAP_PROP_FPS) or 0.0)
                runtime.fourcc = "MJPG"
                runtime.connected = True
                runtime.error = ""
                window_start = time.monotonic()
                window_count = 0
                while not self.exit and self.enabled:
                    ok, raw = cap.read()
                    stamp = time.monotonic()
                    if not ok or raw is None or raw.size == 0:
                        raise DeviceError("capture perdue")
                    height, width = raw.shape[:2]
                    if width <= 0 or height <= 0:
                        raise DeviceError("image vide")
                    preview = cv.resize(raw, (self.preview_width, self.preview_height),
                                        interpolation=cv.INTER_AREA)
                    self.seq[index] += 1
                    frame = Frame(stamp=stamp, preview=preview, seq=self.seq[index], raw=raw)
                    with self._lock:
                        self.data[index] = frame
                        runtime.width, runtime.height = width, height
                        runtime.frames += 1
                        runtime.last_frame_at = stamp
                    window_count += 1
                    elapsed = stamp - window_start
                    if elapsed >= 2.0:
                        runtime.fps_measured = round(window_count / elapsed, 1)
                        window_count = 0
                        window_start = stamp
            except Exception as exc:  # noqa: BLE001
                runtime.connected = False
                runtime.error = str(exc)[:180]
                runtime.fps_measured = 0.0
                with self._lock:
                    self.data[index] = None
                time.sleep(0.8)
            finally:
                if cap is not None:
                    cap.release()

    # ------------------------------------------------------------------ lecture
    def live(self) -> bool:
        now = time.monotonic()
        with self._lock:
            return all(frame is not None and now - frame.stamp < 0.75 for frame in self.data)

    def snapshot(self) -> List[Frame]:
        """Retourne deux images prises après l'appel (synchronisées < 90 ms)."""
        started = time.monotonic()
        while time.monotonic() - started < 2.5:
            with self._lock:
                pair = list(self.data)
            if pair[0] is None or pair[1] is None:
                time.sleep(0.02)
                continue
            if pair[0].stamp <= started or pair[1].stamp <= started:
                time.sleep(0.02)
                continue
            if abs(pair[0].stamp - pair[1].stamp) <= 0.12:
                return pair
            time.sleep(0.015)
        raise DeviceError("paire TOP/SIDE indisponible ou trop décalée")

    def latest(self, index: int) -> Optional[Frame]:
        with self._lock:
            return self.data[index % 2]

    def preview(self, index: int, *, annotated: bool = False) -> Optional[np.ndarray]:
        with self._lock:
            if annotated:
                overlay = self.overlay[index % 2]
                if overlay is not None:
                    return overlay
            frame = self.data[index % 2]
            return None if frame is None else frame.preview

    def set_overlay(self, index: int, image: Optional[np.ndarray]) -> None:
        with self._lock:
            self.overlay[index % 2] = image

    def mode_ok(self, index: Optional[int] = None) -> bool:
        indices = [index] if index is not None else [0, 1]
        for idx in indices:
            runtime = self.runtime[idx]
            if not runtime.connected or runtime.width != self.width or runtime.height != self.height:
                return False
            if runtime.width * 9 != runtime.height * 16:
                return False
            if self.require_2k and (runtime.width != 2560 or runtime.height != 1440):
                return False
        return True

    def require_ready(self) -> None:
        if not self.live():
            raise DeviceError("les deux caméras ne fournissent plus d'images")
        if not self.mode_ok():
            raise DeviceError(
                f"mode caméra non confirmé : {self.runtime[0].width}×{self.runtime[0].height}, "
                f"{self.runtime[1].width}×{self.runtime[1].height} au lieu de "
                f"{self.width}×{self.height}")

    def status(self) -> Dict[str, Any]:
        with self._lock:
            cameras = [{
                "role": "SIDE" if self.reverse and i == 0 else ("TOP" if self.reverse and i == 1 else ("TOP" if i == 0 else "SIDE")),
                "node": runtime.node,
                "connected": runtime.connected,
                "width": runtime.width,
                "height": runtime.height,
                "fps_driver": round(runtime.fps_driver, 2),
                "fps_measured": runtime.fps_measured,
                "fourcc": runtime.fourcc,
                "error": runtime.error,
                "alias_nodes": list(runtime.alias_nodes),
                "usb_path": runtime.usb_path,
                "name": runtime.name,
                "frames": runtime.frames,
                "age_s": time.monotonic() - runtime.last_frame_at if runtime.last_frame_at else None,
            } for i, runtime in enumerate(self.runtime)]
            return {
                "live": self.live(),
                "mode_ok": self.mode_ok(),
                "require_2k": self.require_2k,
                "requested": {"width": self.width, "height": self.height, "fps": self.fps,
                              "fourcc": "MJPG"},
                "cameras": cameras,
                "detection_error": self.detection_error,
                "lease_error": self._lease_error,
                "devices": {
                    "TOP": self.devices.get("TOP").node if self.devices.get("TOP") else None,
                    "SIDE": self.devices.get("SIDE").node if self.devices.get("SIDE") else None,
                },
                "reverse": self.reverse,
                "preview": {"width": self.preview_width, "height": self.preview_height},
            }

    def placeholder(self, text: str) -> np.ndarray:
        return _placeholder(text, self.preview_width, self.preview_height)

    def display_image(self, index: int, *, annotated: bool = False) -> np.ndarray:
        image = self.preview(index, annotated=annotated)
        if image is None:
            runtime = self.runtime[index % 2]
            reason = runtime.error or self.detection_error or "caméra en attente"
            return self.placeholder(f"{'TOP' if index == 0 else 'SIDE'} indisponible · {reason}")
        return image
