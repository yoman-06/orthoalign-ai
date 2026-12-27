#!/usr/bin/env python3
"""Prépare le moteur SEG et imprime le moteur réellement actif.

Sans caméra, sans port série et sans mouvement. Peut construire le moteur
TensorRT localement (plusieurs minutes au premier lancement), puis le met en
cache. Si TensorRT n'est pas exploitable, indique explicitement le repli CPU :
il n'affiche jamais « GPU actif » pour une inférence CPU.
"""
from __future__ import annotations

import argparse
import json
import os
import sys
from pathlib import Path
from typing import Optional

from .accelerate import MODEL_PATH, SegmentationRuntime


def main(argv: Optional[list[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="Préparation et mesure du moteur SEG")
    parser.add_argument("--json", action="store_true")
    parser.add_argument("--require-gpu", action="store_true")
    parser.add_argument("--no-warmup", action="store_true")
    parser.add_argument("--force", action="store_true",
                        help="autorise le chargement même si le contrôleur est actif")
    args = parser.parse_args(argv)
    from .devices import load_environment_files
    load_environment_files()
    pid_file = Path(__file__).resolve().parent.parent / "logs" / "run" / "server.pid"
    if not args.force:
        try:
            pid = int(pid_file.read_text().strip())
            os.kill(pid, 0)
        except (OSError, ValueError):
            pid = None
        if pid is not None:
            print("Le contrôleur OrthoAlign est actif : charger un second modèle SEG serait "
                  "contraire à l'instance unique. Arrêter le contrôleur ou utiliser --force.",
                  file=sys.stderr)
            return 4
    if not MODEL_PATH.is_file():
        print(f"Modèle SEG absent : {MODEL_PATH}", file=sys.stderr)
        return 2
    runtime = SegmentationRuntime()
    status = runtime.preload(warmup=not args.no_warmup)
    runtime.close()
    if args.json:
        print(json.dumps(status, ensure_ascii=False, indent=2, allow_nan=False))
    else:
        print("Moteur SEG :", status.get("backend"))
        print("Device     :", status.get("device"))
        print("Précision  :", status.get("precision"))
        print("Préchargement :", status.get("load_ms"), "ms")
        print("Inférence  :", status.get("last_inference_ms"), "ms")
        print("Prétraitement :", status.get("resize_backend"))
        if not status.get("ready"):
            print("ERREUR :", status.get("error"))
        for item in status.get("backend_errors", []):
            print("Repli :", item)
        if not status.get("gpu_active"):
            print("GPU inactif : l'inférence est exécutée explicitement sur CPU.")
    if not status.get("ready"):
        return 1
    if args.require_gpu and not status.get("gpu_active"):
        return 3
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
