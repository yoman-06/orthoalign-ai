"""Banque de référence OA6 et tirage des trois fractures préréglées.

Les consignes sont absolues [mm, mm, mm, deg, deg, deg]. Le tirage sans
répétition concerne les identifiants de la campagne active. Le fichier
d’état conserve la séquence et les consignes, sans mesure physique.
"""
from __future__ import annotations

from dataclasses import dataclass
import json
import os
import random
import threading
import time
from pathlib import Path
from typing import Any, Dict, List, Mapping, Optional, Sequence, Tuple

from .kinematics import near_home, valid_pose

ROOT = Path(__file__).resolve().parent.parent
DEFAULT_PRESETS = ROOT / "config" / "fracture_presets.json"
DEFAULT_PLAN = ROOT / "config" / "poses30.json"
DEFAULT_STATE = ROOT / "logs" / "campaign_oa6_v2.json"
EXPECTED_POSES = 30
AMP_TESTS = ((5.2725, 0, 0, 0, 0, 0), (-1.8525, 0, 0, 0, 0, 0), (0, 9.5, 0, 0, 0, 0), (0, -9.5, 0, 0, 0, 0), (0, 0, 2.0425, 0, 0, 0), (0, 0, -2.0425, 0, 0, 0), (0, 0, 0, 7.79, 0, 0), (0, 0, 0, -7.79, 0, 0), (0, 0, 0, 0, 0.9975, 0), (0, 0, 0, 0, -0.9975, 0), (0, 0, 0, 0, 0, 3.135), (0, 0, 0, 0, 0, -3.135))

class PoseBankError(ValueError):
    """Plan de poses absent ou invalide."""


def _pose_tuple(raw: Sequence[Any]) -> Tuple[float, ...]:
    if len(raw) != 6:
        raise PoseBankError("une pose doit comporter six coordonnées [X,Y,Z,roll,pitch,yaw]")
    values = tuple(float(value) for value in raw)
    if any(value != value or abs(value) == float("inf") for value in values):
        raise PoseBankError("pose non finie")
    return values


def load_poses(path: Optional[Path | str] = None) -> Tuple[List[Tuple[float, ...]], List[Tuple[float, ...]]]:
    target = Path(path) if path else DEFAULT_PLAN
    try:
        document = json.loads(target.read_text(encoding="utf-8"))
        poses = [_pose_tuple(row) for row in document["poses"]]
        tests = [_pose_tuple(row) for row in document["test"]]
    except FileNotFoundError as exc:
        raise PoseBankError(f"plan de poses absent : {target}") from exc
    except (OSError, ValueError, KeyError, TypeError) as exc:
        raise PoseBankError(f"plan de poses illisible : {exc}") from exc
    if len(poses) != EXPECTED_POSES:
        raise PoseBankError(f"{len(poses)} poses trouvées, {EXPECTED_POSES} attendues")
    if len(set(poses)) != len(poses):
        raise PoseBankError("les 30 poses doivent être uniques")
    if len(tests) != 12:
        raise PoseBankError("douze poses d'autotest sont attendues")
    return poses, tests


@dataclass(frozen=True)
class Preset:
    id: int
    name: str
    fracture: Tuple[float, ...]
    alignment: Tuple[float, ...]


def load_presets(path: Path, allowed: Sequence[Tuple[float, ...]]) -> List[Preset]:
    """Trois identifiants fixes, consignes absolues à la précision OA6."""
    try:
        rows = json.loads(path.read_text(encoding="utf-8"))["fractures"]
        if not isinstance(rows, list) or len(rows) != 3:
            raise ValueError("trois fractures attendues")
        presets = []
        for index, row in enumerate(rows, 1):
            if type(row["id"]) is not int or row["id"] != index:
                raise ValueError("identifiants attendus dans l’ordre 1, 2, 3")
            if not isinstance(row["name"], str) or not row["name"].strip():
                raise ValueError(f"F{index} : nom absent")
            for key in ("fracture", "alignment"):
                values = row[key]
                if not isinstance(values, list) or any(type(v) not in (int, float) for v in values):
                    raise ValueError(f"F{index} : {key} doit contenir six nombres")
            fracture = _pose_tuple(row["fracture"])
            alignment = _pose_tuple(row["alignment"])
            if fracture not in allowed:
                raise ValueError(f"F{index} : fracture absente de poses30.json")
            if any(round(v, 4) != v for v in alignment):
                raise ValueError(f"F{index} : quatre décimales maximum")
            if not near_home(alignment) or not valid_pose(alignment):
                raise ValueError(f"F{index} : alignement hors limites HOME/S7 ou IK")
            presets.append(Preset(index, row["name"].strip(), fracture, alignment))
        if len({p.fracture for p in presets}) != 3:
            raise ValueError("fractures dupliquées")
        return presets
    except (OSError, ValueError, TypeError, KeyError, OverflowError) as exc:
        raise PoseBankError(f"{path.name} : {exc}") from exc


class PoseBank:
    """Sélectionne chaque pose ou préréglage une fois par campagne, sans répétition."""

    def __init__(self, plan_path: Optional[Path | str] = None,
                 state_path: Optional[Path | str] = None,
                 *, rng: Optional[random.Random] = None,
                 presets_path: Optional[Path] = None) -> None:
        self.poses, self.tests = load_poses(plan_path)
        self.presets_path = presets_path
        self.presets = load_presets(presets_path, self.poses) if presets_path else []
        self.count = len(self.presets) or len(self.poses)
        self.state_path = Path(state_path) if state_path else DEFAULT_STATE
        self._lock = threading.RLock()
        self._rng = rng or random.SystemRandom()
        self._document = self._read_state()
        self._ensure_order()

    def reload_presets(self) -> None:
        if self.presets_path:
            updated = load_presets(self.presets_path, self.poses)
            with self._lock:
                self.presets = updated

    def _empty(self) -> Dict[str, Any]:
        return {
            "schema": "orthoalign.campaign_state.v1",
            "order": [],
            "initialized": False,
            "last_target": None,
            "cycles": 0,
            "completed": [],
            "updated_at": None,
        }

    def _read_state(self) -> Dict[str, Any]:
        try:
            data = json.loads(self.state_path.read_text(encoding="utf-8"))
        except (FileNotFoundError, OSError, ValueError):
            return self._empty()
        if not isinstance(data, dict) or data.get("schema") != "orthoalign.campaign_state.v1":
            return self._empty()
        order = data.get("order")
        if not isinstance(order, list) or any(
                not isinstance(item, int) or not 0 <= item < self.count for item in order):
            return self._empty()
        if len(set(order)) != len(order):
            return self._empty()
        if "initialized" not in data:
            data["initialized"] = bool(order) or data.get("last_target") is not None
        data["initialized"] = bool(data["initialized"])
        return data

    def _ensure_order(self) -> None:
        if self._document.get("initialized"):
            return
        self._document["order"] = self._fresh_order(self._document.get("last_target"))
        self._document["initialized"] = True
        self._save()

    def _fresh_order(self, avoid_last: Optional[int]) -> List[int]:
        order = list(range(self.count))
        self._rng.shuffle(order)
        if avoid_last is not None and order[-1] == int(avoid_last) and len(order) > 1:
            order[0], order[-1] = order[-1], order[0]
        return order

    def _save(self) -> None:
        self._document["updated_at"] = time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime())
        try:
            self.state_path.parent.mkdir(parents=True, exist_ok=True)
            temporary = self.state_path.with_suffix(self.state_path.suffix + ".tmp")
            temporary.write_text(json.dumps(self._document, indent=2), encoding="utf-8")
            os.replace(temporary, self.state_path)
        except OSError:
            # Le banc peut fonctionner sans persistance ; l'état reste correct en mémoire.
            pass

    def remaining(self) -> int:
        with self._lock:
            return len(self._document["order"])

    def next_pose(self) -> Dict[str, Any]:
        """Retire et retourne la prochaine pose (index à partir de 0 et consigne absolue)."""
        with self._lock:
            self._ensure_order()
            if not self._document["order"]:
                self._document["order"] = self._fresh_order(self._document.get("last_target"))
            index = int(self._document["order"].pop())
            preset = self.presets[index] if self.presets else None
            pose = preset.fracture if preset else self.poses[index]
            alignment = list(preset.alignment) if preset else [0.0] * 6
            self._document["last_target"] = index
            self._document["initialized"] = True
            # Le cycle est compté uniquement quand la séquence sera terminée ;
            # l'index est journalisé dès la sélection pour ne jamais le rejouer
            # avant épuisement de cette campagne.
            self._save()
            return {
                "index": index,
                "preset": preset,
                "alignment": alignment,
                "pose": list(pose),
                "forward": [list((0.0,) * 6), [pose[0], 0.0, 0.0, 0.0, 0.0, 0.0], list(pose)],
                "return": [list(pose), [pose[0], 0.0, 0.0, 0.0, 0.0, 0.0], list((0.0,) * 6)] + ([alignment] if any(alignment) else []),
                "remaining": len(self._document["order"]),
            }

    def record_completed(self, *, index: int, pose: Sequence[float],
                         forward: Sequence[Sequence[float]], returned: Sequence[Sequence[float]],
                         cycles: int) -> None:
        """Conserve la trajectoire de commande avec sa cible finale."""
        with self._lock:
            completed = self._document.setdefault("completed", [])
            completed.append({
                "index": int(index),
                "pose": [float(value) for value in pose],
                "forward": [[float(v) for v in row] for row in forward],
                "return": [[float(v) for v in row] for row in returned],
                "cycles": int(cycles),
                "completed_at": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
            })
            del completed[:-30]
            self._document["cycles"] = int(cycles)
            self._save()

    def increment_cycles(self) -> int:
        with self._lock:
            self._document["cycles"] = int(self._document.get("cycles", 0)) + 1
            self._save()
            return int(self._document["cycles"])

    def status(self) -> Dict[str, Any]:
        with self._lock:
            return {
                "total": self.count,
                "remaining_epoch": len(self._document["order"]),
                "last_target": self._document.get("last_target"),
                "cycles": int(self._document.get("cycles", 0)),
                "history_count": len(self._document.get("completed", [])),
                "order": f"sans répétition avant épuisement des {self.count} poses",
            }

    def history(self) -> List[Dict[str, Any]]:
        with self._lock:
            return list(self._document.get("completed", []))
