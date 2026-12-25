#!/usr/bin/env python3
"""Mesures de performance locales, sans mouvement ni ouverture de caméra.

Deux mesures distinctes :
  * hors ligne : un passage SEG + OpenCV sur les images de démonstration du
    dépôt, en séparant le temps des appels d'inférence du reste (OpenCV/Python) ;
  * en direct : cadence du flux SSE, âge des trames, latence HTTP, FPS caméra,
    moteur actif et mémoire résidente du serveur (si le PID est local).

Les chiffres dépendent de la machine. Ne pas confondre temps d'inférence d'une
ROI avec le temps d'une analyse complète à plusieurs fenêtres.
"""
from __future__ import annotations

import argparse
import json
import os
import statistics
import sys
import time
import urllib.request
from pathlib import Path
from typing import Any, Dict, List, Optional

from .analysis import analyze
from .accelerate import SegmentationRuntime

ROOT = Path(__file__).resolve().parent.parent
DEMO = ROOT / "orthoalign_p09" / "data" / "demo" / "demo"


def _rss_mb(pid: Optional[int]) -> Optional[float]:
    if pid is None:
        try:
            pid = int((ROOT / "logs" / "run" / "server.pid").read_text().strip())
        except (OSError, ValueError):
            return None
    try:
        for line in Path(f"/proc/{pid}/status").read_text().splitlines():
            if line.startswith("VmRSS:"):
                return round(int(line.split()[1]) / 1024.0, 1)
    except (OSError, ValueError):
        return None
    return None


def bench_analysis(image: Optional[Path] = None, *, warmup: bool = True) -> Dict[str, Any]:
    import cv2 as cv
    runtime = SegmentationRuntime()
    status = runtime.preload(warmup=warmup)
    result: Dict[str, Any] = {"backend": status.get("backend"), "device": status.get("device"),
                              "ready": status.get("ready"), "images": []}
    if not status.get("ready"):
        result["error"] = status.get("error")
        return result
    files = [image] if image else [DEMO / "test_0001_top.jpg", DEMO / "test_0001_side.jpg"]
    original = runtime.predict

    for path in files:
        if not path or not Path(path).is_file():
            result["images"].append({"path": str(path), "error": "image absente"})
            continue
        image_array = cv.imread(str(path))
        if image_array is None:
            result["images"].append({"path": str(path), "error": "image illisible"})
            continue
        calls = {"count": 0, "ms": 0.0}

        def timed(crop: Any) -> Any:
            start = time.perf_counter()
            try:
                return original(crop)
            finally:
                calls["count"] += 1
                calls["ms"] += (time.perf_counter() - start) * 1000.0

        runtime.predict = timed  # type: ignore[method-assign]
        start = time.perf_counter()
        try:
            outcome = analyze(image_array, image_array, "TOP" if "top" in Path(path).name else "SIDE",
                              runtime)
            error = ""
        except Exception as exc:  # noqa: BLE001
            outcome = None
            error = str(exc)
        total_ms = (time.perf_counter() - start) * 1000.0
        runtime.predict = original  # type: ignore[method-assign]
        result["images"].append({
            "path": str(path),
            "width": int(image_array.shape[1]), "height": int(image_array.shape[0]),
            "analysis_ms": round(total_ms, 1),
            "inference_calls": calls["count"],
            "inference_ms": round(calls["ms"], 1),
            "opencv_python_other_ms": round(max(0.0, total_ms - calls["ms"]), 1),
            "valid": bool(outcome.valid) if outcome is not None else False,
            "message": (outcome.message if outcome is not None else error),
            "error": error,
            "note": "mesure hors ligne, une image, sans caméra ni ESP32",
        })
    runtime.close()
    return result


def bench_live(api: str, samples: int = 30) -> Dict[str, Any]:
    api = api.rstrip("/")
    opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
    result: Dict[str, Any] = {"api": api, "samples": samples}
    try:
        start = time.perf_counter()
        with opener.open(api + "/api/status", timeout=3) as response:
            status = json.loads(response.read().decode())
        result["http_status_rtt_ms"] = round((time.perf_counter() - start) * 1000.0, 1)
        vision = status.get("vision") or {}
        cameras = (status.get("cameras") or {}).get("cameras") or []
        result.update({
            "engine": vision.get("engine") or vision.get("backend"),
            "device": vision.get("device"),
            "gpu_active": vision.get("gpu_active"),
            "last_inference_ms": vision.get("last_inference_ms"),
            "camera_fps": [item.get("fps_measured") for item in cameras],
            "server_rss_mb": _rss_mb(None),
            "phase": status.get("phase"),
        })
    except Exception as exc:  # noqa: BLE001
        result["error"] = str(exc)
        return result
    # Flux SSE : intervals de réception et latence de sérialisation locale.
    intervals: List[float] = []
    ages: List[float] = []
    try:
        with opener.open(api + "/telemetry/stream", timeout=5) as stream:
            previous = None
            count = 0
            while count < samples:
                line = stream.readline()
                if not line:
                    break
                if not line.startswith(b"data: "):
                    continue
                try:
                    payload = json.loads(line[6:].decode())
                except ValueError:
                    continue
                now_ns = time.time_ns()
                stamp_ns = payload.get("stamp_ns")
                if isinstance(stamp_ns, int):
                    ages.append((now_ns - stamp_ns) / 1e6)
                if previous is not None:
                    intervals.append((now_ns - previous) / 1e9)
                previous = now_ns
                count += 1
        result["sse_samples"] = count
        if intervals:
            result["telemetry_period_ms"] = round(statistics.median(intervals) * 1000.0, 1)
            result["telemetry_hz"] = round(1.0 / statistics.median(intervals), 2) if statistics.median(intervals) > 0 else None
            result["telemetry_interval_max_ms"] = round(max(intervals) * 1000.0, 1)
        if ages:
            result["telemetry_age_ms_median"] = round(statistics.median(ages), 1)
            result["telemetry_age_ms_p95"] = round(sorted(ages)[max(0, int(len(ages) * 0.95) - 1)], 1)
    except Exception as exc:  # noqa: BLE001
        result["stream_error"] = str(exc)
    return result


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="Mesures de performance OrthoAlign (sans mouvement)")
    parser.add_argument("--api", default=os.environ.get("ORTHO_API_URL", "http://127.0.0.1:5000"))
    parser.add_argument("--mode", choices=("offline", "live", "all"), default="all")
    parser.add_argument("--image", type=Path)
    parser.add_argument("--samples", type=int, default=30)
    parser.add_argument("--json", action="store_true")
    parser.add_argument("--force", action="store_true",
                        help="autorise le benchmark hors ligne même si le contrôleur est actif")
    args = parser.parse_args(argv)
    from .devices import load_environment_files
    load_environment_files()
    report: Dict[str, Any] = {}
    if args.mode in ("offline", "all") and not args.force:
        pid_file = ROOT / "logs" / "run" / "server.pid"
        try:
            pid = int(pid_file.read_text().strip())
            os.kill(pid, 0)
        except (OSError, ValueError):
            pid = None
        if pid is not None:
            parser.error("le contrôleur est actif : un benchmark hors ligne chargerait une "
                         "seconde instance du modèle SEG. Utiliser --mode live ou arrêter "
                         "le contrôleur, ou forcer avec --force.")
    if args.mode in ("offline", "all"):
        report["offline_analysis"] = bench_analysis(args.image)
    if args.mode in ("live", "all"):
        report["live"] = bench_live(args.api, args.samples)
    text = json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False)
    print(text)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
