"""Pont entre un run de mesure réel (``orthoalign_p09``) et le digital twin.

Le pipeline de Mounir écrit un dossier ``runs/<id>/`` avec, notamment :

    pair.json         images + calibration des caméras
    candidates.json   hypothèses M3 et montage
    diagnostic.json   poses M3T, erreur et cibles
    result.json       décision M4 (OK / REJECTED / SYN)
    command.json      cible admissible (P11 / CARRIAGE_X / DONE / HOLD)

Ce module ne lance AUCUNE mesure et ne modifie AUCUN fichier : il lit un run
déjà produit et le convertit en deux choses :

1. un plan compatible avec le digital twin (même forme que ``sim_plan.py``) ;
2. un payload WF2 ``CORRECTION_PLAN_PENDING`` prêt à envoyer à F-Automation.

Il est volontairement sans dépendance ROS pour être testable et utilisable
avant que les caméras soient calibrées. Un ``HOLD`` / ``REJECTED`` reste un
résultat de mesure valide : il est exposé avec sa raison, jamais transformé en
plan exécutable.

Exemple de ligne de commande (depuis la racine du workspace) :

    python3 -m orthoalign_core.measurement_bridge --run-dir orthoalign_p09/runs/<id>
    python3 -m orthoalign_core.measurement_bridge --latest --json

Le module attend un run réel ou un run SYN de test. Il ne fabrique aucune
valeur manquante : les champs absents restent ``None`` ou vides.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import sys
from pathlib import Path
from typing import Any, Dict, Iterable, List, Mapping, Optional, Sequence, Tuple

CLASS_NAMES = ("transversale", "oblique_30", "chevron")
SERVOS = ("S0", "S1", "S2", "S3", "S4", "S5")


def find_default_runs_root() -> Path:
    """Localise ``orthoalign_p09/runs`` même depuis l'installation colcon.

    Le module peut être importé depuis ``src/`` ou depuis
    ``install/.../site-packages`` : on remonte les parents à la recherche du
    dossier du projet, avec des variables d'environnement pour forcer le choix.
    """
    env_runs = os.environ.get("ORTHOALIGN_RUNS_ROOT")
    if env_runs:
        return Path(env_runs).expanduser()
    env_p09 = os.environ.get("ORTHOALIGN_P09_ROOT")
    if env_p09:
        return Path(env_p09).expanduser() / "runs"
    here = Path(__file__).resolve()
    search = list(here.parents) + [Path.cwd(), *Path.cwd().parents]
    seen = set()
    for base in search:
        if base in seen:
            continue
        seen.add(base)
        candidate = base / "orthoalign_p09" / "runs"
        if candidate.is_dir():
            return candidate
    fallback = Path("/home/sa3d/ORTHOALIGN-AI/orthoalign_p09/runs")
    if fallback.is_dir():
        return fallback
    return here.parents[3] / "orthoalign_p09" / "runs"


DEFAULT_RUNS_ROOT = find_default_runs_root()


class MeasurementBridgeError(RuntimeError):
    """Le run ne peut pas être converti en plan exploitable."""


# --------------------------------------------------------------------------- lecture
def _load_json(path: Path) -> Any:
    try:
        return json.loads(path.read_text())
    except FileNotFoundError as exc:
        raise MeasurementBridgeError(f"fichier absent : {path}") from exc
    except (OSError, ValueError) as exc:
        raise MeasurementBridgeError(f"fichier illisible : {path} ({exc})") from exc


def _load_optional(path: Path) -> Optional[Any]:
    if not path.is_file():
        return None
    return _load_json(path)


def resolve_run_dir(run_dir: Optional[str | Path] = None,
                    runs_root: Optional[str | Path] = None) -> Path:
    """Résout un run explicite (chemin, nom de dossier) ou le plus récent.

    Un ``run_dir`` relatif est d'abord cherché tel quel, puis sous
    ``runs_root``. Sans ``run_dir``, on prend le dernier dossier sous
    ``runs_root`` qui contient un ``result.json`` ou ``command.json``.
    """
    root = Path(runs_root).expanduser() if runs_root else DEFAULT_RUNS_ROOT
    if run_dir is not None:
        raw = Path(run_dir).expanduser()
        candidates: List[Path] = [raw]
        if not raw.is_absolute():
            candidates.extend([root / raw, root.parent / raw, Path.cwd() / raw])
        for candidate in candidates:
            path = candidate.resolve()
            if path.is_dir():
                return path
        raise MeasurementBridgeError(
            f"run introuvable : {run_dir} (essayé aussi sous {root})")

    if not root.is_dir():
        raise MeasurementBridgeError(f"dossier de runs introuvable : {root}")
    runs = [path for path in root.iterdir()
            if path.is_dir()
            and ((path / "result.json").is_file() or (path / "command.json").is_file())]
    if not runs:
        raise MeasurementBridgeError(f"aucun run exploitable sous {root}")
    # Le nom des runs commence par un horodatage ; le mtime sert de secours.
    return max(runs, key=lambda p: (p.name, p.stat().st_mtime))


# --------------------------------------------------------------------------- maths
def _is_number(value: Any) -> bool:
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(float(value))


def _matrix4(value: Any, name: str) -> List[List[float]]:
    if not isinstance(value, list) or len(value) != 4:
        raise MeasurementBridgeError(f"{name} : matrice 4x4 attendue")
    out: List[List[float]] = []
    for row in value:
        if not isinstance(row, list) or len(row) != 4 or not all(_is_number(x) for x in row):
            raise MeasurementBridgeError(f"{name} : matrice 4x4 numérique attendue")
        out.append([float(x) for x in row])
    return out


def _matrix3(value: Any, name: str) -> List[List[float]]:
    if not isinstance(value, list) or len(value) != 3:
        raise MeasurementBridgeError(f"{name} : matrice 3x3 attendue")
    out: List[List[float]] = []
    for row in value:
        if not isinstance(row, list) or len(row) != 3 or not all(_is_number(x) for x in row):
            raise MeasurementBridgeError(f"{name} : matrice 3x3 numérique attendue")
        out.append([float(x) for x in row])
    return out


def _euler_deg(rot: Sequence[Sequence[float]]) -> Tuple[float, float, float]:
    """R = Rz(yaw) . Ry(pitch) . Rx(roll) -> (roll, pitch, yaw) en degrés."""
    r20 = max(-1.0, min(1.0, float(rot[2][0])))
    pitch = math.asin(-r20)
    roll = math.atan2(float(rot[2][1]), float(rot[2][2]))
    yaw = math.atan2(float(rot[1][0]), float(rot[0][0]))
    return math.degrees(roll), math.degrees(pitch), math.degrees(yaw)


def _matrix_to_pose(matrix: Any, name: str) -> Dict[str, float]:
    m = _matrix4(matrix, name)
    roll, pitch, yaw = _euler_deg([row[:3] for row in m[:3]])
    return {"x": m[0][3] * 1000.0, "y": m[1][3] * 1000.0, "z": m[2][3] * 1000.0,
            "roll": roll, "pitch": pitch, "yaw": yaw}


def _zero_pose() -> Dict[str, float]:
    return {"x": 0.0, "y": 0.0, "z": 0.0, "roll": 0.0, "pitch": 0.0, "yaw": 0.0}


def _zero_move() -> Dict[str, float]:
    return {"delta_x": 0.0, "delta_y": 0.0, "delta_z": 0.0,
            "delta_yaw": 0.0, "delta_pitch": 0.0, "delta_roll": 0.0}


def _clean_number(value: Any) -> Optional[float]:
    if _is_number(value):
        f = float(value)
        return f if math.isfinite(f) else None
    return None


# --------------------------------------------------------------------------- chargement
def load_artifacts(run_dir: str | Path) -> Dict[str, Any]:
    """Charge les artefacts utiles d'un run, sans en exiger plus que nécessaire."""
    run = Path(run_dir).expanduser().resolve()
    if not run.is_dir():
        raise MeasurementBridgeError(f"dossier de run introuvable : {run}")
    result = _load_required(run / "result.json")
    command = _load_required(run / "command.json")
    pair = _load_optional(run / "pair.json")
    diagnostic = _load_optional(run / "diagnostic.json")
    candidates = _load_optional(run / "candidates.json")
    proposal = _load_optional(run / "proposal_offline.json")

    if not isinstance(result, dict) or not isinstance(command, dict):
        raise MeasurementBridgeError("result.json et command.json doivent être des objets")
    r_pair = result.get("pair_id")
    c_pair = command.get("pair_id")
    if r_pair and c_pair and str(r_pair) != str(c_pair):
        raise MeasurementBridgeError(
            f"incohérence pair_id : result={r_pair!r}, command={c_pair!r}")
    pair_id = r_pair or c_pair or (pair or {}).get("pair_id")
    calibration_id = (command.get("calibration_id") or result.get("calibration_id")
                      or (pair or {}).get("calibration_id"))
    source = command.get("source") or result.get("source") or "UNKNOWN"
    class_id = result.get("class_id")
    if class_id is None and isinstance(pair, dict):
        class_id = pair.get("class_id")
    return {
        "run_dir": run,
        "pair": pair if isinstance(pair, dict) else None,
        "result": result,
        "command": command,
        "diagnostic": diagnostic if isinstance(diagnostic, dict) else None,
        "candidates": candidates if isinstance(candidates, dict) else None,
        "proposal": proposal if isinstance(proposal, dict) else None,
        "pair_id": str(pair_id) if pair_id is not None else None,
        "calibration_id": str(calibration_id) if calibration_id is not None else None,
        "source": str(source),
        "class_id": int(class_id) if isinstance(class_id, (int, float)) and not isinstance(class_id, bool) else None,
    }


def _load_required(path: Path) -> Any:
    if not path.is_file():
        raise MeasurementBridgeError(f"artefact requis absent : {path}")
    return _load_json(path)


def _class_name(class_id: Optional[int]) -> Optional[str]:
    if class_id is None or not 0 <= class_id < len(CLASS_NAMES):
        return None
    return CLASS_NAMES[class_id]


def _mount_roll_deg(candidates: Optional[Mapping[str, Any]]) -> Optional[float]:
    """Extrait le montage retenu par M3, sans dépendre de sa structure exacte."""
    if not isinstance(candidates, Mapping):
        return None
    hypotheses = candidates.get("hypotheses")
    if not isinstance(hypotheses, list) or not hypotheses:
        return None
    first = hypotheses[0]
    if not isinstance(first, Mapping):
        return None
    mount = first.get("mount_deg")
    if isinstance(mount, list) and len(mount) >= 2:
        value = _clean_number(mount[1])
        if value is not None:
            return value
    return None


def _diag_value(diagnostic: Optional[Mapping[str, Any]], key: str) -> Any:
    if not isinstance(diagnostic, Mapping):
        return None
    targets = diagnostic.get("targets")
    if isinstance(targets, Mapping) and key in targets:
        return targets.get(key)
    return diagnostic.get(key)


def _servo_deltas(command: Mapping[str, Any]) -> Tuple[List[float], Dict[str, float]]:
    target = command.get("target")
    if not isinstance(target, Mapping):
        return [], {}
    raw = target.get("horn_delta_deg_by_servo")
    if isinstance(raw, Mapping):
        # Les six axes sont exigés ensemble : un plan P11 partiel serait ambigu.
        if not all(_is_number(raw.get(name)) for name in SERVOS):
            return [], {}
        values = {name: float(raw[name]) for name in SERVOS}
        return [values[name] for name in SERVOS], values
    if isinstance(raw, list):
        values = [float(v) for v in raw[:6] if _is_number(v)]
        if len(values) == 6:
            return values, {name: values[i] for i, name in enumerate(SERVOS)}
    return [], {}


# --------------------------------------------------------------------------- décision
def evaluate_run(run_dir: str | Path,
                 runs_root: Optional[str | Path] = None,
                 session_id: Optional[str] = None,
                 plan_id: Optional[str] = None) -> Dict[str, Any]:
    """Lit un run et retourne le contrat ``orthoalign_real_measurement``.

    Le retour contient toujours un ``plan`` affichable par le twin, même en
    HOLD / REJECTED, pour que l'UI puisse montrer la raison du refus. Seul
    ``plan_ready`` autorise une validation / exécution.
    """
    del runs_root  # réservé pour une future résolution directe ; resolve_run_dir voit le reste
    run = Path(run_dir).expanduser().resolve()
    artifacts = load_artifacts(run)
    result = artifacts["result"]
    command = artifacts["command"]
    diagnostic = artifacts["diagnostic"]
    candidates = artifacts["candidates"]
    pair = artifacts["pair"]

    result_status = str(result.get("status") or "").upper()
    command_status = str(command.get("status") or "").upper()
    action = str(command.get("action") or "HOLD").upper()
    admissible = bool(command.get("admissible") is True)
    source = artifacts["source"]
    pair_id = artifacts["pair_id"]
    calibration_id = artifacts["calibration_id"]
    class_id = artifacts["class_id"]
    class_name = _class_name(class_id)
    reason = command.get("reason") or result.get("reason") or ""
    if not isinstance(reason, str):
        reason = str(reason)

    # --- poses / mouvement -------------------------------------------------
    # Priorité au résultat M4, puis au diagnostic M3T.
    b_t_p_raw = result.get("B_T_P") or _diag_value(diagnostic, "B_T_P")
    b_t_p_star_raw = result.get("B_T_P_star") or _diag_value(diagnostic, "B_T_P_star")
    target_obj = command.get("target") if isinstance(command.get("target"), Mapping) else {}
    if b_t_p_star_raw is None and isinstance(target_obj, Mapping):
        b_t_p_star_raw = target_obj.get("B_T_P_target")

    current_pose = _matrix_to_pose(b_t_p_raw, "B_T_P") if b_t_p_raw is not None else _zero_pose()
    target_pose = (_matrix_to_pose(b_t_p_star_raw, "B_T_P_star")
                   if b_t_p_star_raw is not None else None)
    poses_available = b_t_p_raw is not None and target_pose is not None

    # Un plan n'est validable que si M4 a rendu une décision exploitable, que
    # la commande est une proposition admissible et que les poses cibles sont
    # réellement présentes. HOLD / REJECTED / DONE ne sont jamais transformés
    # en mouvement ; des poses nulles ne permettent pas de mouvement sûr.
    plan_ready = (
        result_status in ("OK", "SYN")
        and command_status in ("PROPOSAL", "SYN")
        and admissible
        and action in ("P11", "CARRIAGE_X")
        and poses_available
    )
    already_aligned = action == "DONE"
    if result_status == "REJECTED" or command_status == "HOLD" or action == "HOLD":
        plan_status = "REJECTED" if result_status == "REJECTED" else "HOLD"
    elif already_aligned:
        plan_status = "DONE"
    elif plan_ready:
        plan_status = "PENDING"
    else:
        plan_status = "HOLD"

    delta_t = result.get("delta_t_B_m")
    delta_r = result.get("delta_R_B")
    diagnostic_delta = diagnostic.get("diagnostic_xyz_mm_rpy_deg") if isinstance(diagnostic, Mapping) else None
    diagnostic_xyz = None
    if isinstance(diagnostic_delta, list) and len(diagnostic_delta) == 6 and all(_is_number(v) for v in diagnostic_delta):
        diagnostic_xyz = [float(v) for v in diagnostic_delta]

    proposed = _zero_move()
    if plan_ready and action == "P11":
        if isinstance(delta_t, list) and len(delta_t) == 3 and all(_is_number(v) for v in delta_t):
            proposed.update({"delta_x": float(delta_t[0]) * 1000.0,
                             "delta_y": float(delta_t[1]) * 1000.0,
                             "delta_z": float(delta_t[2]) * 1000.0})
            if delta_r is not None:
                roll, pitch, yaw = _euler_deg(_matrix3(delta_r, "delta_R_B"))
                proposed.update({"delta_roll": roll, "delta_pitch": pitch, "delta_yaw": yaw})
        elif poses_available and target_pose is not None:
            proposed.update({"delta_x": target_pose["x"] - current_pose["x"],
                             "delta_y": target_pose["y"] - current_pose["y"],
                             "delta_z": target_pose["z"] - current_pose["z"],
                             "delta_roll": target_pose["roll"] - current_pose["roll"],
                             "delta_pitch": target_pose["pitch"] - current_pose["pitch"],
                             "delta_yaw": target_pose["yaw"] - current_pose["yaw"]})
    elif plan_ready and action == "CARRIAGE_X":
        carriage_delta = target_obj.get("delta_X_B_m") if isinstance(target_obj, Mapping) else None
        if _is_number(carriage_delta):
            proposed["delta_x"] = float(carriage_delta) * 1000.0

    servo_list, servo_map = _servo_deltas(command)
    if not plan_ready:
        # Un refus ne propose aucun mouvement de servo.
        servo_list = []
        servo_map = {}

    carriage_x_mm = proposed["delta_x"] if plan_ready and action == "CARRIAGE_X" else 0.0
    target_position = target_pose if target_pose is not None else dict(current_pose)
    platform_offset = {
        "x_mm": target_position["x"] - current_pose["x"],
        "y_mm": target_position["y"] - current_pose["y"],
        "z_mm": target_position["z"] - current_pose["z"],
    }

    measurement_mode = "real" if source.upper() == "REAL" else "measurement"
    effective_plan_id = plan_id or f"PLAN-REAL-{pair_id or run.name}"
    plan = {
        "kind": "orthoalign_real_plan",
        "scenario": f"{measurement_mode}:{pair_id or run.name}",
        "source": source,
        "mode": measurement_mode,
        "pair_id": pair_id,
        "calibration_id": calibration_id,
        "plan_id": effective_plan_id,
        "session_id": session_id,
        "class_id": class_id if class_id is not None else 0,
        "class_name": class_name or "inconnue",
        "mount_roll_deg": _mount_roll_deg(candidates),
        "target_gap_mm": None,
        "initial_gap_mm": None,
        "final_gap_mm": None,
        "admissible": admissible and plan_ready,
        "action": action,
        "reason": reason,
        "physical_emission_allowed": bool(command.get("physical_emission_allowed") is True),
        "plan_status": plan_status,
        "carriage_x_mm": carriage_x_mm,
        "platform_target_offset_mm": platform_offset,
        "platform_target_pose_mm_deg": target_position,
        "platform_home_pose_mm_deg": current_pose,
        "current_position": current_pose,
        "target_position": target_position,
        "proposed_movement": proposed,
        "servo_horn_delta_deg": servo_list,
        "servo_deltas": servo_map,
        "s7_horn_angle_deg": 0.0,
        "platform_horn_angles_valid": bool(servo_list),
        "steps_plan": [],
        "steps": [],
        "verification": {},
        "poses_available": poses_available,
        "source_run": str(run),
        "source_label": "MESURE RÉELLE" if source.upper() == "REAL" else f"RUN {source.upper()}",
        "measurement_status": result_status,
        "already_aligned": already_aligned,
    }

    return {
        "kind": "orthoalign_real_measurement",
        "version": 1,
        "run_dir": str(run),
        "pair_id": pair_id,
        "calibration_id": calibration_id,
        "source": source,
        "class_id": class_id,
        "class_name": class_name,
        "status": command_status or result_status,
        "result_status": result_status,
        "action": action,
        "admissible": admissible,
        "plan_ready": plan_ready,
        "already_aligned": already_aligned,
        "plan_status": plan_status,
        "reason": reason,
        "physical_emission_allowed": bool(command.get("physical_emission_allowed") is True),
        "diagnostic": {
            "delta_xyz_mm_rpy_deg": diagnostic_xyz,
            "poses_available": poses_available,
        },
        "plan": plan,
    }


def build_wf2_payload(measurement: Mapping[str, Any],
                      session_id: Optional[str] = None,
                      plan_id: Optional[str] = None,
                      timestamp: Optional[str] = None) -> Dict[str, Any]:
    """Construit ``CORRECTION_PLAN_PENDING`` pour F-Automation.

    Refuse explicitement un run qui n'est pas ``plan_ready`` : un HOLD ne doit
    jamais être présenté comme un plan en attente de validation.
    """
    if not measurement.get("plan_ready"):
        raise MeasurementBridgeError(
            f"plan non validable (status={measurement.get('status')!r}, "
            f"action={measurement.get('action')!r})")
    plan = measurement.get("plan") or {}
    if not isinstance(plan, Mapping):
        raise MeasurementBridgeError("plan absent du contrat de mesure")
    return {
        "event": "CORRECTION_PLAN_PENDING",
        "session_id": session_id or plan.get("session_id"),
        "plan_id": plan_id or plan.get("plan_id"),
        "timestamp": timestamp,
        "plan_status": "PENDING",
        "mode": plan.get("mode"),
        "source": plan.get("source"),
        "pair_id": plan.get("pair_id"),
        "calibration_id": plan.get("calibration_id"),
        "action": plan.get("action"),
        "admissible": plan.get("admissible"),
        "reason": plan.get("reason"),
        "current_position": plan.get("current_position"),
        "target_position": plan.get("target_position"),
        "proposed_movement": plan.get("proposed_movement"),
        "carriage_x_mm": plan.get("carriage_x_mm"),
        "servo_horn_delta_deg": plan.get("servo_horn_delta_deg"),
        "servo_deltas": plan.get("servo_deltas"),
        "physical_emission_allowed": plan.get("physical_emission_allowed"),
    }


# --------------------------------------------------------------------------- CLI
def _summary(measurement: Mapping[str, Any]) -> str:
    plan = measurement.get("plan") or {}
    lines = [
        f"run        : {measurement.get('run_dir')}",
        f"pair       : {measurement.get('pair_id')} ({measurement.get('source')})",
        f"classe     : {measurement.get('class_name')}",
        f"statut     : command={measurement.get('status')} result={measurement.get('result_status')}",
        f"action     : {measurement.get('action')} admissible={measurement.get('admissible')}",
        f"plan_ready : {measurement.get('plan_ready')} plan_status={measurement.get('plan_status')}",
        f"raison     : {measurement.get('reason')}",
    ]
    if measurement.get("plan_ready"):
        def pose(value: Mapping[str, Any]) -> str:
            return (f"x={value.get('x', 0):.2f} y={value.get('y', 0):.2f} z={value.get('z', 0):.2f} mm "
                    f"roll={value.get('roll', 0):.2f} pitch={value.get('pitch', 0):.2f} yaw={value.get('yaw', 0):.2f} deg")
        move = plan.get("proposed_movement") or {}
        lines += [
            f"courant    : {pose(plan.get('current_position') or {})}",
            f"cible      : {pose(plan.get('target_position') or {})}",
            f"mouvement  : dx={move.get('delta_x', 0):.2f} dy={move.get('delta_y', 0):.2f} dz={move.get('delta_z', 0):.2f} mm "
            f"droll={move.get('delta_roll', 0):.2f} dpitch={move.get('delta_pitch', 0):.2f} dyaw={move.get('delta_yaw', 0):.2f} deg",
            f"servos     : {plan.get('servo_horn_delta_deg')}",
        ]
    return "\n".join(lines)


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument("--run-dir", help="dossier du run (ex. orthoalign_p09/runs/<id>)")
    group.add_argument("--latest", action="store_true", help="dernier run sous --runs-root")
    parser.add_argument("--runs-root", default=str(DEFAULT_RUNS_ROOT))
    parser.add_argument("--session-id")
    parser.add_argument("--plan-id")
    parser.add_argument("--json", action="store_true", help="sortie JSON complète")
    parser.add_argument("--require-plan", action="store_true",
                        help="code retour 3 si aucun plan exécutable")
    parser.add_argument("--wf2", action="store_true",
                        help="affiche le payload WF2 (refuse si plan non prêt)")
    args = parser.parse_args(argv)

    try:
        run = (resolve_run_dir(None, args.runs_root) if args.latest
               else resolve_run_dir(args.run_dir, args.runs_root))
        measurement = evaluate_run(run, session_id=args.session_id, plan_id=args.plan_id)
        if args.wf2:
            payload = build_wf2_payload(measurement, session_id=args.session_id,
                                        plan_id=args.plan_id)
            if args.json:
                print(json.dumps(payload, indent=2, ensure_ascii=False))
            else:
                print(_summary(measurement))
                print("WF2        : CORRECTION_PLAN_PENDING prêt")
        elif args.json:
            print(json.dumps(measurement, indent=2, ensure_ascii=False))
        else:
            print(_summary(measurement))
        return 3 if args.require_plan and not measurement.get("plan_ready") else 0
    except MeasurementBridgeError as exc:
        print(f"[measurement_bridge] {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
