"""Calibration du servomoteur S7 (rail T01) sans remise à zéro de la NVS.

La table est chargée automatiquement depuis ``config/s7_calibration.json``.
Elle conserve les mesures d'approche (180 -> 120 deg) et de retour
(120 -> 180 deg) pour tenir compte de l'hystérésis. Le déplacement linéaire
n'est jamais supposé proportionnel à l'angle : on interpole la table.

Ces valeurs décrivent le jeu mécanique calibré sur le montage. Ce ne sont pas
des mesures d'encodeur en temps réel.
"""
from __future__ import annotations

import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, Iterable, List, Mapping, Optional

ROOT = Path(__file__).resolve().parent.parent
DEFAULT_PATH = ROOT / "config" / "s7_calibration.json"


class CalibrationError(ValueError):
    """Table S7 absente, incohérente ou hors du domaine autorisé."""


@dataclass(frozen=True)
class GapSample:
    angle_deg: float
    approach_mm: float
    return_mm: float


class S7Calibration:
    def __init__(self, samples: Iterable[GapSample], *, min_deg: float, max_deg: float,
                 min_gap_mm: float, nominal_cad_gap_mm: float,
                 near_reference_deg: float = 120.0, park_reference_deg: float = 180.0,
                 source: str = "") -> None:
        rows = sorted(samples, key=lambda row: row.angle_deg)
        if len(rows) < 2:
            raise CalibrationError("au moins deux points de calibration S7 sont requis")
        angles = [row.angle_deg for row in rows]
        if len(set(angles)) != len(angles):
            raise CalibrationError("angles S7 dupliqués")
        for left, right in zip(rows, rows[1:]):
            if right.angle_deg <= left.angle_deg:
                raise CalibrationError("les angles S7 doivent être strictement croissants")
            if right.approach_mm < left.approach_mm or right.return_mm < left.return_mm:
                raise CalibrationError("la distance S7 doit être monotone sur chaque courbe")
            if right.approach_mm <= 0 or right.return_mm <= 0:
                raise CalibrationError("une distance S7 nulle ou négative est interdite")
        if not (min_deg <= rows[0].angle_deg <= near_reference_deg <= max_deg):
            raise CalibrationError("la référence proche doit appartenir à la plage S7")
        if not (min_deg <= rows[-1].angle_deg <= park_reference_deg <= max_deg):
            raise CalibrationError("la référence éloignée doit appartenir à la plage S7")
        if min_gap_mm <= 0 or any(row.approach_mm < min_gap_mm or row.return_mm < min_gap_mm for row in rows):
            raise CalibrationError("la table S7 viole le jeu minimal de sécurité")
        self.samples: List[GapSample] = rows
        self.min_deg = float(min_deg)
        self.max_deg = float(max_deg)
        self.min_gap_mm = float(min_gap_mm)
        self.nominal_cad_gap_mm = float(nominal_cad_gap_mm)
        self.near_reference_deg = float(near_reference_deg)
        self.park_reference_deg = float(park_reference_deg)
        self.source = source
        self._angles = [row.angle_deg for row in rows]

    @classmethod
    def load(cls, path: Optional[Path | str] = None) -> "S7Calibration":
        target = Path(path) if path else DEFAULT_PATH
        try:
            document = json.loads(target.read_text(encoding="utf-8"))
        except FileNotFoundError as exc:
            raise CalibrationError(f"table de calibration S7 absente : {target}") from exc
        except (OSError, ValueError) as exc:
            raise CalibrationError(f"table de calibration S7 illisible : {exc}") from exc
        try:
            samples = [
                GapSample(float(row["angle_deg"]), float(row["approach_mm"]), float(row["return_mm"]))
                for row in document["samples"]
            ]
            limits = document["limits"]
            return cls(
                samples,
                min_deg=float(limits["min_command_deg"]),
                max_deg=float(limits["max_command_deg"]),
                min_gap_mm=float(limits["min_gap_mm"]),
                nominal_cad_gap_mm=float(document["nominal_cad_gap_mm"]),
                near_reference_deg=float(document.get("near_reference_deg", 120.0)),
                park_reference_deg=float(document.get("park_reference_deg", 180.0)),
                source=str(document.get("source", "")),
            )
        except (KeyError, TypeError, ValueError) as exc:
            raise CalibrationError(f"format de calibration S7 invalide : {exc}") from exc

    def check_angle(self, angle_deg: float) -> float:
        value = float(angle_deg)
        if not math.isfinite(value):
            raise CalibrationError("angle S7 non fini")
        if value < self.min_deg - 1e-9 or value > self.max_deg + 1e-9:
            raise CalibrationError(
                f"angle S7 {value:g} deg hors plage [{self.min_deg:g}, {self.max_deg:g}]")
        return value

    def _curve(self, direction: str) -> List[float]:
        if direction in ("approach", "aller", "decreasing"):
            return [row.approach_mm for row in self.samples]
        if direction in ("return", "retour", "increasing"):
            return [row.return_mm for row in self.samples]
        raise CalibrationError(f"direction S7 inconnue : {direction!r}")

    def gap(self, angle_deg: float, direction: str = "approach") -> float:
        """Jeu interpolé (mm) pour un angle S7 et un sens de déplacement."""
        angle = self.check_angle(angle_deg)
        curve = self._curve(direction)
        angles = self._angles
        if angle <= angles[0]:
            return float(curve[0])
        if angle >= angles[-1]:
            return float(curve[-1])
        lo = 0
        hi = len(angles) - 1
        while hi - lo > 1:
            mid = (lo + hi) // 2
            if angles[mid] <= angle:
                lo = mid
            else:
                hi = mid
        t = (angle - angles[lo]) / (angles[hi] - angles[lo])
        return float(curve[lo] + t * (curve[hi] - curve[lo]))

    def gap_for_transition(self, previous_deg: Optional[float], target_deg: float,
                           start_direction: str = "return") -> float:
        """Choisit la courbe selon le sens réel de la commande S7.

        Une baisse d'angle (180 -> 120) est une approche : courbe ``approach``.
        Une hausse d'angle (120 -> 180) est un retrait : courbe ``return``.
        Sans angle précédent connu, on utilise la dernière direction connue
        (par défaut ``return``, rail garé).
        """
        target = self.check_angle(target_deg)
        if previous_deg is None:
            return self.gap(target, start_direction)
        previous = self.check_angle(previous_deg)
        direction = "approach" if target < previous - 1e-9 else "return"
        return self.gap(target, direction)

    def direction_for(self, previous_deg: Optional[float], target_deg: float) -> str:
        target = self.check_angle(target_deg)
        if previous_deg is None:
            return "return"
        previous = self.check_angle(previous_deg)
        return "approach" if target < previous - 1e-9 else "return"

    def carriage_delta_mm(self, angle_deg: float, direction: str = "approach") -> float:
        """Déplacement relatif du chariot par rapport au zéro CAO (13 mm de jeu)."""
        return self.nominal_cad_gap_mm - self.gap(angle_deg, direction)

    def rail_pulse_us(self, angle_deg: float) -> float:
        """Impulsion S7 utilisée par le firmware OA6-P09 (repris de l'archive)."""
        angle = self.check_angle(angle_deg)
        return 500.0 + 1900.0 * angle / 180.0

    def rail_ticks(self, angle_deg: float) -> int:
        """Registre PCA9685 borné, identique au firmware OA6-P09 (CH6)."""
        ticks = int(round(self.rail_pulse_us(angle_deg) * 4096.0 / 20000.0))
        return max(211, min(491, ticks))

    def describe(self) -> Dict[str, object]:
        return {
            "schema": "orthoalign.s7_calibration.v1",
            "source": self.source,
            "samples": [
                {"angle_deg": row.angle_deg, "approach_mm": row.approach_mm,
                 "return_mm": row.return_mm}
                for row in self.samples
            ],
            "range_deg": [self.min_deg, self.max_deg],
            "min_gap_mm": self.min_gap_mm,
            "nominal_cad_gap_mm": self.nominal_cad_gap_mm,
            "near_reference_deg": self.near_reference_deg,
            "park_reference_deg": self.park_reference_deg,
            "source_kind": "table_physique_interpolee_avec_hysteresis",
            "measured_live": False,
        }


def load_calibration(path: Optional[Path | str] = None) -> S7Calibration:
    return S7Calibration.load(path)
