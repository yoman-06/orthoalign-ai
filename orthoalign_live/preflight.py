"""Diagnostic de la Jetson sans mouvement physique.

Vérifie l'environnement, les bibliothèques, TensorRT, le modèle, les 30 poses,
la calibration S7, les caméras USB (essai de capture) et le port ESP32 (sans
l'ouvrir). Aucun port série n'est initialisé, aucune commande n'est envoyée.
Utilisé par CHECK_SYSTEM.sh et par START_JETSON.sh avant démarrage.
"""
from __future__ import annotations

import argparse
import glob
import importlib.util
import json
import os
import platform
import shutil
import socket
import subprocess
import sys
import sysconfig
import time
from pathlib import Path
from typing import Any, Dict, List, Optional

ROOT = Path(__file__).resolve().parent.parent
EXPECTED_MODEL_SHA = "4b6e0ba5935ae1ed9483164c22dc1cc4a1983f416b9e0421be28b33a289d573a"
EXPECTED_PLAN_SHA = "00169df9b729b1a447552339650877db6d073662c8b32dd00f6ec078945d39f6"


def _module(name: str) -> Dict[str, Any]:
    try:
        import importlib.metadata
        spec = importlib.util.find_spec(name)
        if spec is None:
            return {"available": False, "version": None}
        try:
            version = importlib.metadata.version(name)
        except Exception:
            version = None
        return {"available": True, "version": version}
    except Exception as exc:  # noqa: BLE001
        return {"available": False, "version": None, "error": str(exc)}


def _command_exists(name: str) -> Optional[str]:
    return shutil.which(name)


def _port_busy(port: int) -> bool:
    sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    sock.settimeout(0.2)
    try:
        return sock.connect_ex(("127.0.0.1", port)) == 0
    except OSError:
        return False
    finally:
        sock.close()


def _run_quiet(command: List[str], timeout: float = 4.0) -> str:
    try:
        result = subprocess.run(command, capture_output=True, text=True, timeout=timeout, check=False)
        return (result.stdout or result.stderr or "").strip()
    except Exception as exc:  # noqa: BLE001
        return str(exc)


def collect(*, probe_hardware: bool = True, check_ownership: bool = True) -> Dict[str, Any]:
    blockers: List[str] = []
    warnings: List[str] = []
    checks: Dict[str, Any] = {}
    owner = None
    try:
        checks["host"] = {
            "hostname": socket.gethostname(), "machine": platform.machine(),
            "system": platform.system(), "python": sys.version.split()[0],
            "uid": os.getuid() if hasattr(os, "getuid") else None,
            "groups": sorted(os.getgroups()) if hasattr(os, "getgroups") else [],
            "cwd": str(Path.cwd()),
        }
        if sys.version_info < (3, 10):
            blockers.append("Python 3.10+ requis")
        if platform.machine() not in ("aarch64", "x86_64"):
            warnings.append(f"architecture non habituelle pour Jetson : {platform.machine()}")
        checks["modules"] = {name: _module(name) for name in (
            "numpy", "cv2", "flask", "flask_cors", "serial", "onnxruntime", "tornado",
            "tensorrt", "rclpy", "requests",
        )}
        for required in ("numpy", "cv2", "flask", "flask_cors", "serial"):
            if not checks["modules"][required]["available"]:
                blockers.append(f"module Python absent : {required}")
        if not checks["modules"]["tornado"]["available"]:
            warnings.append("Tornado absent : WebSocket direct indisponible, SSE seulement")
        if not checks["modules"]["onnxruntime"]["available"] and not checks["modules"]["tensorrt"]["available"]:
            blockers.append("aucun moteur d'inférence : installer onnxruntime ou TensorRT")
        checks["tensorrt"] = {
            "python": checks["modules"]["tensorrt"]["available"],
            "version": checks["modules"]["tensorrt"].get("version"),
            "trtexec": _command_exists("trtexec"),
            "cuda": _command_exists("nvcc"),
        }
        if not checks["modules"]["tensorrt"]["available"]:
            warnings.append("bindings Python TensorRT absents : fallback CPU explicite (pas de GPU)")
        if checks["modules"]["rclpy"]["available"]:
            checks["ros"] = {
                "distro": os.environ.get("ROS_DISTRO", ""),
                "domain": os.environ.get("ROS_DOMAIN_ID", "0"),
                "ros2": _command_exists("ros2"),
            }
        else:
            warnings.append("rclpy indisponible : le pont ROS 2 ne sera pas lancé")
            checks["ros"] = {"distro": os.environ.get("ROS_DISTRO", ""), "domain": None}
        checks["disk"] = {
            "free_gb": round(shutil.disk_usage(ROOT).free / 1e9, 2),
            "total_gb": round(shutil.disk_usage(ROOT).total / 1e9, 2),
        }
        if checks["disk"]["free_gb"] < 2:
            warnings.append("moins de 2 Go libres pour moteurs/captures")
        api_port = int(os.environ.get("ORTHO_API_PORT", "5000"))
        ws_port = int(os.environ.get("ORTHO_WS_PORT", "8765"))
        checks["ports"] = {
            "api": {"port": api_port, "busy": _port_busy(api_port)},
            "ws": {"port": ws_port, "busy": _port_busy(ws_port)},
        }
        if checks["ports"]["api"]["busy"]:
            blockers.append(f"port API {api_port} déjà utilisé")
        if checks["ports"]["ws"]["busy"]:
            blockers.append(f"port WebSocket {ws_port} déjà utilisé")

        from .calibration import S7Calibration
        from .pose_bank import DEFAULT_PRESETS, load_poses, load_presets
        from .kinematics import validate_trajectory

        model = ROOT / "orthoalign_p09" / "weights" / "model.onnx"
        digest = ""
        if model.is_file():
            import hashlib
            digest = hashlib.sha256(model.read_bytes()).hexdigest()
        checks["model"] = {"path": str(model), "exists": model.is_file(), "sha256": digest,
                           "expected_sha256": EXPECTED_MODEL_SHA}
        if not model.is_file():
            blockers.append("modèle SEG absent : orthoalign_p09/weights/model.onnx")
        elif digest and digest != EXPECTED_MODEL_SHA:
            warnings.append("empreinte du modèle SEG différente de la référence 4b6e0ba5…")
        try:
            calibration = S7Calibration.load()
            checks["calibration_s7"] = {
                "samples": len(calibration.samples), "range_deg": [calibration.min_deg, calibration.max_deg],
                "min_gap_mm": calibration.min_gap_mm, "source": calibration.source,
            }
        except Exception as exc:  # noqa: BLE001
            blockers.append(f"calibration S7 : {exc}")
        try:
            import hashlib
            import json
            poses, tests = load_poses()
            presets = load_presets(DEFAULT_PRESETS, poses)
            for preset in presets:
                plan = validate_trajectory(preset.fracture, 100, preset.alignment)
                if not plan["valid"]:
                    blockers.append(f"F{preset.id} : {plan['errors']}")
            checks["presets"] = {f"F{p.id}": list(p.alignment) for p in presets}
            plan_hash = hashlib.sha256((ROOT / "config" / "poses30.json").read_bytes()).hexdigest()
            document = json.loads((ROOT / "config" / "poses30.json").read_text(encoding="utf-8"))
            canonical = hashlib.sha256(json.dumps(
                document, sort_keys=True, separators=(",", ":")).encode()).hexdigest()
            checks["poses"] = {"count": len(poses), "unique": len(set(poses)), "tests": len(tests),
                               "sha256_canonical": canonical, "file_sha256": plan_hash,
                               "expected_canonical": EXPECTED_PLAN_SHA}
            if len(tests) != 12:
                blockers.append(f"plan OA6 : {len(tests)} autotests au lieu de 12")
            if canonical != EXPECTED_PLAN_SHA:
                blockers.append("plan OA6 V2 différent de l'empreinte attendue 00169df9…")
        except Exception as exc:  # noqa: BLE001
            blockers.append(f"poses : {exc}")
        firmware = ROOT / "orthoalign_p09" / "firmware" / "OA6_P09"
        firmware_files = ("OA6_P09.ino", "Banc.h", "Geometrie.h", "Path.h", "Combo.h")
        checks["firmware"] = {
            "version": "OA6-P09",
            "path": str(firmware),
            "files": {name: (firmware / name).is_file() for name in firmware_files},
            "five_files": all((firmware / name).is_file() for name in firmware_files),
        }
        if not checks["firmware"]["five_files"]:
            blockers.append("dossier firmware OA6_P09 incomplet (cinq fichiers requis)")

        if check_ownership:
            from .hardware_lock import HardwareBusy, HardwareLease
            owner = HardwareLease("hardware")
            try:
                owner.acquire()
                checks["hardware_owner"] = {"available": True, "owner": f"pid={os.getpid()}"}
            except HardwareBusy as exc:
                checks["hardware_owner"] = {"available": False, "owner": str(exc)}
                blockers.append("un autre contrôleur OrthoAlign possède déjà le matériel")

        checks["hardware_probed"] = bool(probe_hardware)
        if not probe_hardware:
            return {"ok": not blockers, "blockers": blockers, "warnings": warnings, "checks": checks}

        from .devices import detect_cameras, detect_serial, sysfs_cameras
        checks["video_groups"] = [{"nodes": list(nodes), "name": name, "usb": usb}
                                  for _key, nodes, name, usb in sysfs_cameras()]
        if checks["modules"]["cv2"]["available"]:
            try:
                info = detect_cameras()
                probes = {key: {"width": value.width, "height": value.height,
                                "fps": value.fps, "ok": value.frame_ok, "error": value.error}
                          for key, value in (info.get("probes") or {}).items()}
                checks["cameras"] = {
                    "detected": True,
                    "top": info["TOP"].node, "side": info["SIDE"].node,
                    "physical_keys": [info["TOP"].key, info["SIDE"].key],
                    "groups": len(info.get("groups", [])),
                    "probes": probes,
                }
                for key, value in probes.items():
                    if (value["width"], value["height"]) != (2560, 1440):
                        blockers.append(
                            f"caméra {key} en {value['width']}x{value['height']}, "
                            "mode 2560x1440 requis pour le contrôle")
                    if abs(float(value.get("fps") or 0.0) - 15.0) > 0.6:
                        warnings.append(f"caméra {key} : FPS pilote {value.get('fps')} (15 attendu)")
            except Exception as exc:  # noqa: BLE001
                checks["cameras"] = {"detected": False, "error": str(exc)}
                blockers.append(f"caméras : {exc}")
        serial = detect_serial()
        checks["serial"] = serial
        if not serial.get("device"):
            blockers.append("ESP32 non détecté (port CH340 unique)")
        elif not serial.get("exists"):
            blockers.append(f"port ESP32 absent : {serial.get('device')}")
        elif not (serial.get("readable") and serial.get("writable")):
            blockers.append(f"droits insuffisants sur {serial.get('device')} (ajouter l'utilisateur à dialout)")
        if serial.get("ambiguous"):
            blockers.append("plusieurs ports série candidats : définir ORTHO_ESP")

        checks["legacy_processes"] = []
        for pattern in ("camera_node", "esp32_bridge_node", "hexapod_bridge_cpp",
                        "hybrid_bench/server.py", "orthoalign_ros2"):
            output = _run_quiet(["pgrep", "-af", pattern])
            for line in output.splitlines():
                if pattern in line and "preflight.py" not in line and "pgrep" not in line:
                    checks["legacy_processes"].append(line.strip())
        if checks["legacy_processes"]:
            warnings.append("processus legacy détectés : " + " | ".join(checks["legacy_processes"][:4]))
    finally:
        if owner is not None:
            owner.release()
    return {"ok": not blockers, "blockers": blockers, "warnings": warnings, "checks": checks}


def _print_human(report: Dict[str, Any]) -> None:
    print("=" * 72)
    print("ORTHOALIGN AI · diagnostic logiciel (aucun mouvement, port série non ouvert)")
    print("=" * 72)
    host = report["checks"].get("host", {})
    print(f"Machine : {host.get('hostname')} · {host.get('machine')} · Python {host.get('python')}")
    print(f"Modèle  : {report['checks'].get('model', {}).get('path')}")
    trt = report["checks"].get("tensorrt", {})
    print(f"TensorRT: bindings={trt.get('python')} version={trt.get('version')} trtexec={trt.get('trtexec')}")
    probed = report["checks"].get("hardware_probed", False)
    cameras = report["checks"].get("cameras", {})
    if not probed:
        print("Caméras : non interrogées (diagnostic logiciel sans matériel)")
        print("ESP32   : non interrogé (diagnostic logiciel sans matériel)")
    elif cameras.get("detected"):
        print(f"Caméras : TOP {cameras.get('top')} · SIDE {cameras.get('side')} · groupes={cameras.get('groups')}")
    else:
        print(f"Caméras : indisponibles ({cameras.get('error')})")
        serial = report["checks"].get("serial", {})
        print(f"ESP32   : {serial.get('device') or 'non détecté'} · existe={serial.get('exists')} "
              f"· rw={serial.get('readable')}/{serial.get('writable')}")
    print(f"ROS 2   : {report['checks'].get('ros')}")
    print(f"S7      : {report['checks'].get('calibration_s7')}")
    print(f"Poses   : {report['checks'].get('poses')}")
    print(f"Alignements préréglés : {report['checks'].get('presets')}")
    print(f"Propriétaire matériel : {report['checks'].get('hardware_owner')}")
    for warning in report["warnings"]:
        print("AVERTISSEMENT:", warning)
    for blocker in report["blockers"]:
        print("BLOCAGE     :", blocker)
    print("RÉSULTAT    :", "OK" if report["ok"] else "BLOCAGES À CORRIGER")
    print("=" * 72)


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="Diagnostic sans mouvement OrthoAlign")
    parser.add_argument("--json", action="store_true")
    parser.add_argument("--strict", action="store_true", help="code retour 1 en cas de blocage")
    parser.add_argument("--no-hardware-probe", action="store_true")
    args = parser.parse_args(argv)
    report = collect(probe_hardware=not args.no_hardware_probe)
    if args.json:
        print(json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False))
    else:
        _print_human(report)
    return 1 if args.strict and report["blockers"] else 0


if __name__ == "__main__":
    raise SystemExit(main())
