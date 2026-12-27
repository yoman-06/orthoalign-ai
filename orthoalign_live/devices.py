"""Détection des deux caméras USB et du port ESP32 (Jetson / Linux).

Les caméras UVC exposent plusieurs nœuds ``/dev/videoN`` pour un même
périphérique. La détection regroupe donc les nœuds par chemin USB physique,
puis ne retient qu'un seul nœud par caméra après un essai de capture réel.
On ne peut donc pas prendre les deux indices d'une même caméra pour TOP et SIDE.
"""
from __future__ import annotations

import glob
import os
import re
import shutil
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Dict, Iterable, List, Optional, Sequence, Tuple

try:  # Linux / Jetson ; le dépôt reste importable pour les tests sans OpenCV.
    import cv2 as cv
except Exception:  # pragma: no cover
    cv = None  # type: ignore[assignment]

CAMERA_IDS = {(0x10C4, 0xEA60), (0x1A86, 0x7523), (0x1A86, 0x55D4),
              (0x0403, 0x6001), (0x303A, 0x1001), (0x303A, 0x0002)}
DEFAULT_WIDTH = 2560
DEFAULT_HEIGHT = 1440
DEFAULT_FPS = 15.0


class DeviceError(RuntimeError):
    """Périphérique absent, ambigu ou inaccessible."""


@dataclass(frozen=True)
class PhysicalCamera:
    key: str
    node: str
    nodes: Tuple[str, ...]
    usb_path: str = ""
    name: str = ""


@dataclass
class DeviceProbe:
    node: str
    opened: bool = False
    frame_ok: bool = False
    width: int = 0
    height: int = 0
    fps: float = 0.0
    error: str = ""


def _read_text(path: Path) -> str:
    try:
        return path.read_text(encoding="utf-8", errors="replace").strip()
    except OSError:
        return ""


def _v4l2_index(node: Path) -> int:
    try:
        return int(_read_text(node / "index") or "0")
    except ValueError:
        return 0


def _v4l2_name(node: Path) -> str:
    return _read_text(node / "name")


def _usb_ancestor(node: Path) -> Tuple[Path, str]:
    resolved = node.resolve()
    for parent in [resolved, *resolved.parents]:
        if (parent / "idVendor").is_file():
            serial = _read_text(parent / "serial")
            vendor = _read_text(parent / "idVendor")
            product = _read_text(parent / "idProduct")
            path_text = _read_text(parent / "phys") or str(parent)
            key = f"{vendor}:{product}:{serial or path_text}"
            return parent, key
    return node, f"video:{node.name}"


def sysfs_cameras() -> List[Tuple[str, Tuple[str, ...], str, str]]:
    """Groupes (clé USB, nœuds, nom, chemin USB) présents sous /sys."""
    groups: Dict[str, List[Tuple[int, str]]] = {}
    meta: Dict[str, Tuple[str, str]] = {}
    for raw in sorted(glob.glob("/sys/class/video4linux/video*"),
                      key=lambda value: int(re.findall(r"(\d+)$", value)[0])):
        node = Path(raw)
        _, key = _usb_ancestor(node)
        groups.setdefault(key, []).append((_v4l2_index(node), "/dev/" + node.name))
        meta.setdefault(key, (_v4l2_name(node), str(_usb_ancestor(node)[0])))
    result = []
    for key, rows in groups.items():
        nodes = tuple(node for _, node in sorted(rows))
        name, usb_path = meta[key]
        result.append((key, nodes, name, usb_path))
    return result


def probe_camera(node: str, *, width: int = DEFAULT_WIDTH, height: int = DEFAULT_HEIGHT,
                 fps: float = DEFAULT_FPS, backend: Optional[int] = None) -> DeviceProbe:
    """Ouvre brièvement un nœud pour vérifier qu'il fournit des images."""
    result = DeviceProbe(node=node)
    if cv is None:
        result.error = "OpenCV absent"
        return result
    cap = None
    try:
        selected = cv.CAP_V4L2 if backend is None and hasattr(cv, "CAP_V4L2") else (backend or cv.CAP_ANY)
        cap = cv.VideoCapture(node, selected)
        result.opened = bool(cap.isOpened())
        if not result.opened:
            result.error = "ouverture impossible"
            return result
        fourcc = cv.VideoWriter_fourcc(*"MJPG")
        cap.set(cv.CAP_PROP_FOURCC, fourcc)
        cap.set(cv.CAP_PROP_FRAME_WIDTH, width)
        cap.set(cv.CAP_PROP_FRAME_HEIGHT, height)
        cap.set(cv.CAP_PROP_FPS, fps)
        cap.set(cv.CAP_PROP_BUFFERSIZE, 1)
        started = time.monotonic()
        got = False
        while time.monotonic() - started < 2.2:
            if cap.grab():
                ok, image = cap.retrieve()
                if ok and image is not None and image.size:
                    got = True
                    result.width = int(image.shape[1])
                    result.height = int(image.shape[0])
                    break
            time.sleep(0.05)
        result.frame_ok = got
        if not got:
            result.error = "aucune image"
            return result
        result.fps = float(cap.get(cv.CAP_PROP_FPS) or 0.0)
        return result
    except Exception as exc:  # noqa: BLE001 - la détection ne doit pas planter le serveur
        result.error = str(exc)[:160]
        return result
    finally:
        if cap is not None:
            cap.release()


def detect_cameras(*, width: int = DEFAULT_WIDTH, height: int = DEFAULT_HEIGHT,
                   fps: float = DEFAULT_FPS) -> Dict[str, Any]:
    """Retourne les deux caméras physiques effectives (TOP et SIDE).

    Une caméra n'est considérée comme physique qu'une fois enregistrée sous
    une clé USB distincte ; le premier nœud de chaque clé fournissant une image
    est retenu. Les nœuds secondaires (index 1, metadata) sont ignorés.
    """
    env_top = os.environ.get("ORTHO_TOP") or os.environ.get("TOP")
    env_side = os.environ.get("ORTHO_SIDE") or os.environ.get("SIDE")
    sys_groups = sysfs_cameras()
    by_node: Dict[str, Tuple[str, Tuple[str, ...], str, str]] = {}
    for group in sys_groups:
        key, nodes, name, usb_path = group
        for node in nodes:
            by_node[os.path.realpath(node)] = group
            by_node[node] = group
    if env_top or env_side:
        if not (env_top and env_side):
            raise DeviceError("ORTHO_TOP et ORTHO_SIDE doivent être définis ensemble")
        top_abs, side_abs = os.path.realpath(env_top), os.path.realpath(env_side)
        if top_abs == side_abs:
            raise DeviceError("ORTHO_TOP et ORTHO_SIDE désignent le même périphérique")
        top_group = by_node.get(top_abs)
        side_group = by_node.get(side_abs)
        if top_group and side_group and top_group[0] == side_group[0]:
            raise DeviceError(
                "ORTHO_TOP et ORTHO_SIDE appartiennent à la même caméra physique "
                f"({top_group[0]}). Choisir un nœud de chacune des deux caméras.")
        top = PhysicalCamera(key=top_group[0] if top_group else top_abs,
                             node=env_top, nodes=top_group[1] if top_group else (env_top,),
                             usb_path=top_group[3] if top_group else "",
                             name=top_group[2] if top_group else "")
        side = PhysicalCamera(key=side_group[0] if side_group else side_abs,
                              node=env_side, nodes=side_group[1] if side_group else (env_side,),
                              usb_path=side_group[3] if side_group else "",
                              name=side_group[2] if side_group else "")
        probes = {"TOP": probe_camera(top.node, width=width, height=height, fps=fps),
                  "SIDE": probe_camera(side.node, width=width, height=height, fps=fps)}
        failed = [f"{name} {value.node} : {value.error or 'aucune image'}"
                  for name, value in probes.items() if not value.frame_ok]
        if failed:
            raise DeviceError("caméra configurée inutilisable — " + " ; ".join(failed))
        return {"TOP": top, "SIDE": side, "probes": probes,
                "groups": sys_groups, "source": "environment", "ok": True}

    selected: List[PhysicalCamera] = []
    probes: Dict[str, DeviceProbe] = {}
    for key, nodes, name, usb_path in sys_groups:
        for node in nodes:
            probe = probe_camera(node, width=width, height=height, fps=fps)
            if probe.frame_ok:
                selected.append(PhysicalCamera(key=key, node=node, nodes=nodes,
                                               usb_path=usb_path, name=name))
                probes[node] = probe
                break
    if len(selected) > 2:
        raise DeviceError(
            "Plus de deux caméras USB physiques détectées. Définir ORTHO_TOP et "
            "ORTHO_SIDE pour choisir les deux caméras du banc.")
    if len(selected) < 2:
        raise DeviceError(
            "Deux caméras USB physiques doivent fournir des images (détectées : "
            f"{len(selected)}). Grouper les nœuds par chemin USB et définir "
            "ORTHO_TOP / ORTHO_SIDE si nécessaire.")
    return {"TOP": selected[0], "SIDE": selected[1], "probes": probes,
            "groups": sys_groups, "source": "sysfs", "ok": True}


def detect_serial() -> Dict[str, Any]:
    """Détecte le port de l'ESP32 (CH340 en priorité), sans l'ouvrir."""
    configured = os.environ.get("ORTHO_ESP") or os.environ.get("ESP")
    if configured:
        path = Path(configured)
        return {"device": str(path), "exists": path.exists(),
                "readable": os.access(path, os.R_OK), "writable": os.access(path, os.W_OK),
                "candidates": [str(path)], "source": "environment"}
    candidates: List[str] = []
    details: List[Dict[str, Any]] = []
    try:
        from serial.tools import list_ports
        for port in list_ports.comports():
            ident = (port.vid, port.pid)
            description = (port.description or "") + " " + (port.product or "")
            if ident in CAMERA_IDS or "CH340" in description.upper() or "CP210" in description.upper():
                candidates.append(port.device)
                details.append({"device": port.device, "description": port.description,
                                "vid": port.vid, "pid": port.pid, "serial": port.serial_number})
    except Exception:
        pass
    if not candidates:
        # Filet de sécurité : un port unique ttyUSB/ttyACM visible.
        others = sorted(glob.glob("/dev/ttyUSB*") + glob.glob("/dev/ttyACM*"))
        if len(others) == 1:
            candidates = others
    path = candidates[0] if len(candidates) == 1 else None
    return {
        "device": path or (candidates[0] if candidates else ""),
        "exists": bool(path and Path(path).exists()),
        "readable": bool(path and os.access(path, os.R_OK)),
        "writable": bool(path and os.access(path, os.W_OK)),
        "candidates": candidates,
        "details": details,
        "ambiguous": len(candidates) > 1,
        "source": "auto",
    }


def camera_env_summary() -> Dict[str, Any]:
    return {
        "ORTHO_TOP": os.environ.get("ORTHO_TOP", ""),
        "ORTHO_SIDE": os.environ.get("ORTHO_SIDE", ""),
        "ORTHO_ESP": os.environ.get("ORTHO_ESP", ""),
        "has_v4l2_ctl": bool(shutil.which("v4l2-ctl")),
        "has_fuser": bool(shutil.which("fuser")),
    }


def load_environment_files() -> None:
    """Charge .env puis config/banc.env sans écraser l'environnement appelant."""
    root = Path(__file__).resolve().parent.parent
    for candidate in (root / ".env", root / "config" / "banc.env"):
        try:
            lines = candidate.read_text(encoding="utf-8").splitlines()
        except OSError:
            continue
        for raw in lines:
            line = raw.strip()
            if not line or line.startswith("#") or "=" not in line:
                continue
            key, value = line.split("=", 1)
            key = key.strip(); value = value.strip().strip('"').strip("'")
            if key and value:
                os.environ.setdefault(key, value)
