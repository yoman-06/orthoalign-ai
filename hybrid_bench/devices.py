"""Détection des deux caméras et du port série du banc P09 (multi-plateforme)."""
from __future__ import annotations

import glob
import os
import shutil
import subprocess
import sys
from pathlib import Path
from typing import Dict, List, Optional

ROOT = Path(__file__).resolve().parent.parent
KNOWN_USB = {(0x10C4, 0xEA60), (0x1A86, 0x7523), (0x1A86, 0x55D4),
             (0x0403, 0x6001), (0x303A, 0x1001), (0x303A, 0x0002)}


def load_env(path: Optional[Path] = None) -> None:
    """Charge config/banc.env (KEY=VALUE) sans écraser l'environnement."""
    path = Path(path) if path else ROOT / "config" / "banc.env"
    if not path.is_file():
        return
    for raw in path.read_text(encoding="utf-8", errors="replace").splitlines():
        line = raw.strip()
        if not line or line.startswith("#") or "=" not in line:
            continue
        key, value = line.split("=", 1)
        key = key.strip()
        value = value.strip().strip('"').strip("'")
        if key and value:
            os.environ.setdefault(key, value)


def _v4l2_devices() -> List[str]:
    """Caméras V4L2 MJPG 1280x720, triées, si v4l2-ctl est disponible."""
    if not sys.platform.startswith("linux"):
        return []
    out: List[str] = []
    for node in sorted(Path("/sys/class/video4linux").glob("video*")):
        try:
            if (node / "index").read_text().strip() != "0":
                continue
        except OSError:
            continue
        device = "/dev/" + node.name
        if shutil.which("v4l2-ctl"):
            result = subprocess.run(["v4l2-ctl", "-d", device, "--list-formats-ext"],
                                    capture_output=True, text=True)
            if "MJPG" not in result.stdout or "1280x720" not in result.stdout:
                continue
        out.append(device)
    return out


def _serial_ports() -> List[str]:
    ports: List[str] = []
    try:
        from serial.tools import list_ports
        for port in list_ports.comports():
            if (port.vid, port.pid) in KNOWN_USB or "USB" in (port.description or "").upper():
                ports.append(port.device)
    except Exception:
        pass
    return ports



BUILTIN_NAMES = ("integrated", "internal", "built-in", "builtin", "laptop",
                 "notebook", "facetime", "ir camera", "infrared")


def _windows_camera_names() -> List[str]:
    """Noms des caméras DirectShow dans l'ordre des indices OpenCV.

    pygrabber (Windows) énumère les entrées DirectShow. En cas d'échec, on
    retombe sur les indices 0/1 : l'utilisateur peut alors fixer TOP/SIDE.
    """
    if os.name != "nt":
        return []
    try:
        from pygrabber.dshow_graph import FilterGraph
        return [str(name) for name in FilterGraph().get_input_devices()]
    except Exception:
        return []


def _is_builtin(name: str) -> bool:
    low = name.lower()
    return any(word in low for word in BUILTIN_NAMES)


def _pick_usb_indices(names: List[str]) -> List[int]:
    usb = [i for i, name in enumerate(names)
           if ("usb" in name.lower() or "uvc" in name.lower()) and not _is_builtin(name)]
    preferred = [i for i in usb if "webcam" not in names[i].lower()]
    return preferred if len(preferred) >= 2 else usb

def resolve() -> Dict[str, object]:
    """Retourne les devices effectifs sans jamais faire échouer le serveur.

    Une seule caméra suffit pour le flux mural ; les actions d'alignement
    exigent TOP et SIDE (le statut le signale).
    """
    load_env()
    video = _v4l2_devices()
    names = _windows_camera_names()
    usb_indices = _pick_usb_indices(names)
    top = os.environ.get("TOP") or None
    side = os.environ.get("SIDE") or None
    if not top:
        if video:
            top = video[0]
        elif usb_indices:
            top = str(usb_indices[0])
        else:
            top = "0" if os.name == "nt" else "/dev/video0"
    if not side:
        if len(video) >= 2:
            side = video[1]
        elif len(usb_indices) >= 2:
            side = str(usb_indices[1])
        else:
            side = "1" if os.name == "nt" else "/dev/video2"
    esp = os.environ.get("ESP") or None
    if not esp:
        byname = "/dev/esp32_hexapod"
        if os.path.exists(byname):
            esp = byname
        else:
            serials = _serial_ports()
            esp = serials[0] if len(serials) == 1 else None
    return {"TOP": top, "SIDE": side, "ESP": esp,
            "cameras_detected": names if names else video,
            "camera_names": names,
            "serial_detected": _serial_ports()}


def describe() -> Dict[str, object]:
    return resolve()


if __name__ == "__main__":
    info = resolve()
    print("TOP:", info["TOP"], "| SIDE:", info["SIDE"], "| ESP:", info["ESP"])
    print("Caméras détectées:", info["cameras_detected"])
    print("Noms caméras:", info["camera_names"])
    print("Ports série détectés:", info["serial_detected"])
