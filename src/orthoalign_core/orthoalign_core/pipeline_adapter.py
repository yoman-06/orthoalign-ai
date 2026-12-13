"""pipeline_adapter — pont entre le pipeline du collegue (M3/M3T/M4) et ROS 2.

Le pipeline est un programme lourd (~70 s par mesure, M3 domine). Il n'est donc
PAS utilise comme un flux : on l'appelle a la demande, une paire d'images a la
fois, et on lit son `result.json`.

Ce module ne depend pas de rclpy : il est testable seul.

Cycle :
    prepare_run()  -> ecrit <run>/pair.json + les deux images
    run_pipeline() -> lance start.py --pair, retourne le dossier produit
    load_result()  -> lit result.json / command.json
    result_to_error() -> convertit en erreur 6-DOF pour /ortho/error
"""

from __future__ import annotations

import json
import math
import re
import subprocess
import time
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

VIEWS = ("Top", "Side")
FIELDS = ("surge_px", "sway_px", "heave_px", "roll_rad", "pitch_rad", "yaw_rad")

# Le pipeline exprime les translations en metres ; /ortho/error attend des pixels.
# Valeur provisoire tant que la calibration S02 n'est pas faite (1 px = 1 mm).
PX_PER_M = 1000.0


class PipelineError(RuntimeError):
    """Le pipeline n'a pas pu produire de resultat exploitable."""


# --------------------------------------------------------------------------- entree
def _image_size(path: Path) -> Tuple[int, int]:
    """(largeur, hauteur) sans dependre de PIL ni cv2."""
    with open(path, "rb") as fh:
        head = fh.read(32)
        if head[:2] == b"\xff\xd8":            # JPEG
            fh.seek(2)
            while True:
                marker = fh.read(2)
                if len(marker) < 2:
                    break
                if marker[0] != 0xFF:
                    continue
                if marker[1] in (0xC0, 0xC1, 0xC2, 0xC3):
                    fh.read(3)
                    h = int.from_bytes(fh.read(2), "big")
                    w = int.from_bytes(fh.read(2), "big")
                    return w, h
                length = int.from_bytes(fh.read(2), "big")
                fh.seek(length - 2, 1)
        if head[:8] == b"\x89PNG\r\n\x1a\n":    # PNG
            return (int.from_bytes(head[16:20], "big"),
                    int.from_bytes(head[20:24], "big"))
    raise PipelineError(f"format d'image non reconnu : {path}")


def prepare_run(run_dir: Path, template: Path, images: Dict[str, Path],
                pair_id: str, root: Optional[Path] = None,
                stamp_ns: Optional[int] = None) -> Path:
    """Ecrit <run_dir>/pair.json a partir d'un modele, avec les images du jour.

    Le modele fournit K, D et B_T_C (etalonnage). On ne remplace que ce qui
    change a chaque mesure : identifiant, chemins, tailles, horodatage.

    `root` (racine du pipeline) est indispensable : le schema du collegue
    interdit les chemins absolus, les images doivent etre relatives a la racine.
    """
    doc = json.loads(Path(template).read_text())
    run_dir.mkdir(parents=True, exist_ok=True)
    stamp = int(stamp_ns if stamp_ns is not None else time.time_ns())

    doc["pair_id"] = pair_id
    for view in VIEWS:
        if view not in images:
            raise PipelineError(f"vue manquante : {view}")
        path = Path(images[view]).resolve()
        if not path.is_file():
            raise PipelineError(f"image introuvable : {path}")
        width, height = _image_size(path)
        entry = doc["views"][view]
        if root is None:
            entry["image"] = str(path)
        else:
            try:
                entry["image"] = path.relative_to(Path(root).resolve()).as_posix()
            except ValueError as exc:
                raise PipelineError(
                    f"image {path} hors de la racine du pipeline ({root})") from exc
        entry["size_px"] = [width, height]
        entry["timestamp_ns"] = stamp

    out = run_dir / "pair.json"
    out.write_text(json.dumps(doc, indent=1))
    return out


# --------------------------------------------------------------------------- execution
_FOLDER_RE = re.compile(r"^Dossier (.+)$", re.M)


def run_pipeline(root: Path, pair_json: Path, timeout_s: float = 300.0,
                 yolo: bool = True, log=print) -> Tuple[Path, int, str]:
    """Lance le pipeline sur une paire. Retourne (dossier_run, code, sortie)."""
    root = Path(root)
    script = root / "run_pipeline.sh"
    if script.is_file():
        cmd = [str(script), "--pair", str(pair_json)]
    else:
        cmd = ["python3", "-u", "start.py", "--pair", str(pair_json)]
    if yolo:
        cmd.append("--yolo")

    started = time.monotonic()
    try:
        proc = subprocess.run(cmd, cwd=root, capture_output=True, text=True,
                              timeout=timeout_s)
    except subprocess.TimeoutExpired as exc:
        raise PipelineError(f"pipeline interrompu apres {timeout_s:.0f} s") from exc

    output = (proc.stdout or "") + (proc.stderr or "")
    for line in output.splitlines():
        log(line)
    log(f"pipeline termine en {time.monotonic() - started:.1f} s (code {proc.returncode})")

    match = _FOLDER_RE.search(proc.stdout or "")
    if not match:
        raise PipelineError("dossier de run introuvable dans la sortie du pipeline")
    return Path(match.group(1).strip()), proc.returncode, output


def load_result(run_dir: Path) -> Dict:
    path = Path(run_dir) / "result.json"
    if not path.is_file():
        raise PipelineError(f"result.json absent : {path}")
    return json.loads(path.read_text())


def load_command(run_dir: Path) -> Optional[Dict]:
    path = Path(run_dir) / "command.json"
    return json.loads(path.read_text()) if path.is_file() else None


# --------------------------------------------------------------------------- conversion
def _rpy_from_matrix(rot: Sequence[Sequence[float]]) -> Tuple[float, float, float]:
    """R = Rz(yaw) . Ry(pitch) . Rx(roll) -> (roll, pitch, yaw) en radians."""
    r20 = float(rot[2][0])
    r20 = max(-1.0, min(1.0, r20))
    pitch = math.asin(-r20)
    roll = math.atan2(float(rot[2][1]), float(rot[2][2]))
    yaw = math.atan2(float(rot[1][0]), float(rot[0][0]))
    return roll, pitch, yaw


def result_to_error(result: Dict, px_per_m: float = PX_PER_M,
                    invert: bool = False) -> Tuple[Optional[Dict[str, float]], str]:
    """result.json -> champs d'OrthoError, ou (None, raison) si non exploitable.

    Un HOLD / REJECTED n'est PAS une panne : c'est une mesure refusee, et
    l'alignement doit s'arreter avec la raison.
    """
    status = result.get("status")
    if status != "OK":
        return None, str(result.get("reason") or f"statut {status}")

    delta = result.get("delta_t_B_m")
    rot = result.get("delta_R_B")
    if not delta or not rot:
        return None, "delta absent malgre un statut OK"

    sign = -1.0 if invert else 1.0
    roll, pitch, yaw = _rpy_from_matrix(rot)
    return {
        "surge_px": sign * float(delta[0]) * px_per_m,
        "sway_px": sign * float(delta[1]) * px_per_m,
        "heave_px": sign * float(delta[2]) * px_per_m,
        "roll_rad": sign * roll,
        "pitch_rad": sign * pitch,
        "yaw_rad": sign * yaw,
    }, ""


# --------------------------------------------------------------------------- suivi rapide
def track(run_dir: Path, poses: Dict[str, Sequence[float]], timeout_s: float = 30.0,
          log=print) -> Dict[str, List[float]]:
    """Met a jour les poses de depart et relance M3T seul (~0,6 s).

    `poses` : {'T01': matrice 4x4 aplatie, 'T02': ...} issues du run precedent.
    C'est le suivi prevu par le DLR : M3 une fois, puis M3T a chaque iteration.
    """
    run_dir = Path(run_dir)
    cfg_path = run_dir / "refine_input.json"
    if not cfg_path.is_file():
        raise PipelineError(f"refine_input.json absent : {cfg_path}")
    cfg = json.loads(cfg_path.read_text())
    names = ("T01", "T02")
    for frag, name in zip(cfg.get("fragments", []), names):
        if name in poses:
            frag["start"] = [float(v) for v in poses[name]]
    cfg_path.write_text(json.dumps(cfg))

    out_path = run_dir / "refine_output.json"
    proc = subprocess.run(["./build/refine", str(cfg_path), str(out_path)],
                          cwd=run_dir.parent.parent, capture_output=True, text=True,
                          timeout=timeout_s)
    if proc.returncode != 0:
        raise PipelineError(f"build/refine a echoue : {(proc.stderr or proc.stdout)[:300]}")
    refined = json.loads(out_path.read_text())
    log(f"suivi M3T : {len(refined)} fragments")
    return refined
