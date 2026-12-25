"""Transformations 3D pour la maquette du Digital Twin.

Les groupes de plateforme et les bielles sont repris de ``hybrid_bench/cad.py``
(projection CAO W + IK Stewart). Les transformations du chariot, du palonnier
S7 et de la bielle P06 reprennent les conventions de
``orthoalign_p09/tools/sim_plan.py`` (cinématique palonnier-bielle-coulisseau
du STEP). Aucune transformation n'est inventée : la sortie est un ensemble de
matrices 4x4 relatives aux positions home du GLB, exprimées dans le repère W.

Le déplacement du chariot vient de la table de calibration S7 (hystérésis
comprise) au lieu d'une proportionnalité angle/linéaire.
"""
from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Any, Dict, List, Mapping, Optional, Sequence

import numpy as np

from .calibration import S7Calibration

ROOT = Path(__file__).resolve().parent.parent
CARRIAGE_FILE = ROOT / "orthoalign_p09" / "config" / "carriage.yaml"

CARRIAGE_GROUP = [
    "P04", "W20", "W21", "W31_rail_-30", "W31_rail_30", "W22", "W29", "W23",
    "W24", "W34", "W25", "W26_butee_0", "W26_butee_1", "W28A", "W28B",
    "W27_haut", "W27_bas", "W35", "REF_M6_TIGE", "M6_arret_0", "M6_arret_1",
    "M6_arret_2", "M6_arret_3", "M6_entrainement_Z", "REF_M3_REGLAGE",
    "M3_ecrou_reglage", "REF_M3_BLOCAGE", "REF_M3_ECROU_BLOCAGE",
    "P25", "P26", "P27", "T01", "S54", "P07_chariot",
]
S7_HORN_NAMES = ("Palonnier_translation", "P07_palonnier")
S7_LINK_NAME = "P06"


def _load_json(path: Path) -> Dict[str, Any]:
    return json.loads(path.read_text(encoding="utf-8"))


def _matrix4(matrix: Any) -> List[List[float]]:
    out = np.asarray(matrix, dtype=float)
    if out.shape != (4, 4) or not np.isfinite(out).all():
        raise ValueError("matrice 4x4 non finie")
    return out.tolist()


def _rot_about_axis(pivot: Sequence[float], axis: Sequence[float], angle: float) -> np.ndarray:
    axis = np.asarray(axis, dtype=float)
    axis = axis / np.linalg.norm(axis)
    x, y, z = axis
    c, s = math.cos(angle), math.sin(angle)
    rotation = np.array([
        [c + x * x * (1 - c), x * y * (1 - c) - z * s, x * z * (1 - c) + y * s],
        [y * x * (1 - c) + z * s, c + y * y * (1 - c), y * z * (1 - c) - x * s],
        [z * x * (1 - c) - y * s, z * y * (1 - c) + x * s, c + z * z * (1 - c)],
    ], float)
    transform = np.eye(4)
    transform[:3, :3] = rotation
    pivot_array = np.asarray(pivot, dtype=float)
    transform[:3, 3] = pivot_array - rotation @ pivot_array
    return transform


def _rod_from_endpoints(home_a: Sequence[float], home_b: Sequence[float],
                        current_a: Sequence[float], current_b: Sequence[float]) -> np.ndarray:
    v0 = np.asarray(home_b, float) - np.asarray(home_a, float)
    v1 = np.asarray(current_b, float) - np.asarray(current_a, float)
    n0, n1 = np.linalg.norm(v0), np.linalg.norm(v1)
    if n0 < 1e-12 or n1 < 1e-12:
        rotation = np.eye(3)
    else:
        q0, q1 = v0 / n0, v1 / n1
        dot = float(np.clip(q0 @ q1, -1.0, 1.0))
        if dot > 1.0 - 1e-12:
            rotation = np.eye(3)
        elif dot < -1.0 + 1e-12:
            perpendicular = np.cross(q0, [0.0, 0.0, 1.0])
            if np.linalg.norm(perpendicular) < 1e-9:
                perpendicular = np.cross(q0, [0.0, 1.0, 0.0])
            perpendicular = perpendicular / np.linalg.norm(perpendicular)
            rotation = _rot_about_axis((0.0, 0.0, 0.0), perpendicular, math.pi)[:3, :3]
        else:
            axis = np.cross(q0, q1)
            axis = axis / np.linalg.norm(axis)
            rotation = _rot_about_axis((0.0, 0.0, 0.0), axis, math.acos(dot))[:3, :3]
    transform = np.eye(4)
    transform[:3, :3] = rotation
    transform[:3, 3] = np.asarray(current_a, float) - rotation @ np.asarray(home_a, float)
    return transform


def solve_s7_angle(c_x_target: float, *, pivot_x: float = -0.122, r: float = 0.012,
                   length: float = 0.045) -> float:
    target = c_x_target - pivot_x
    low, high = 0.0, math.radians(80.0)
    low_value = r * math.sin(low) + math.sqrt(length * length - (r * math.cos(low)) ** 2)
    high_value = r * math.sin(high) + math.sqrt(length * length - (r * math.cos(high)) ** 2)
    if not (low_value <= target <= high_value):
        raise ValueError(f"cible S7 hors course : {target:.6f} m")
    for _ in range(80):
        mid = 0.5 * (low + high)
        value = r * math.sin(mid) + math.sqrt(length * length - (r * math.cos(mid)) ** 2)
        if value < target:
            low = mid
        else:
            high = mid
    return 0.5 * (low + high)


def s7_state(s7_mm: float, carriage: Mapping[str, Any]) -> Dict[str, Any]:
    pivot = np.array([-0.122, 0.0, 0.045])
    home_horn = np.array([-0.122, 0.012, 0.045])
    home_slider = np.array([-0.0786295, 0.0, 0.050])
    crank = float(carriage.get("CAD", {}).get("P07_crank_radius_mm", 12.0)) * 1e-3
    link = float(carriage.get("CAD", {}).get("P06_pivot_spacing_mm", 45.0)) * 1e-3
    displacement = float(s7_mm) * 1e-3
    current_slider = home_slider + np.array([displacement, 0.0, 0.0])
    try:
        # Course positive du générateur (tools/sim_plan.py).
        angle = solve_s7_angle(current_slider[0], pivot_x=pivot[0], r=crank, length=link)
    except ValueError:
        # Retrait physique (180 deg) : la loi des cosinus de l'archive
        # OrthoAlign_Twin couvre la course négative autour du zéro CAO.
        reach = current_slider[0] - pivot[0]
        if abs(reach) < 1e-9 or abs(reach) < abs(crank):
            raise ValueError("course S7 incompatible avec la bielle P06")
        ratio = (reach * reach + crank * crank - link * link) / (2.0 * reach * crank)
        if not -1.0 <= ratio <= 1.0:
            raise ValueError("course S7 hors portée de la bielle P06")
        angle = math.asin(ratio)
    rotation = _rot_about_axis(pivot, [0.0, 0.0, 1.0], -angle)
    current_horn = rotation[:3, :3] @ (home_horn - pivot) + pivot
    link_transform = _rod_from_endpoints(home_slider, home_horn, current_slider, current_horn)
    carriage_transform = np.eye(4)
    carriage_transform[:3, 3] = [displacement, 0.0, 0.0]
    return {
        "alpha_deg": math.degrees(float(angle)),
        "R7": rotation,
        "link_T": link_transform,
        "T_carriage": carriage_transform,
        "C7": current_slider,
        "H7": current_horn,
        "link_home_mm": float(np.linalg.norm(home_horn - home_slider) * 1e3),
        "link_cur_mm": float(np.linalg.norm(current_horn - current_slider) * 1e3),
    }


class VisualModel:
    def __init__(self, calibration: Optional[S7Calibration] = None) -> None:
        from hybrid_bench import cad
        self.cad = cad
        self.ctx = cad._context()
        self.calibration = calibration or S7Calibration.load()
        self.carriage = _load_json(CARRIAGE_FILE)

    def transforms(self, q: Sequence[float], rail_deg: float, rail_direction: str = "return") -> Dict[str, Any]:
        """Matrices 4x4 de tous les groupes mobiles pour une consigne q et un rail."""
        q_array = np.asarray(q, dtype=float)
        if q_array.shape != (6,) or not np.isfinite(q_array).all():
            raise ValueError("consigne 6D non finie")
        mechanism = self.cad._mechanism(q_array, self.ctx)
        gap_mm = self.calibration.gap(rail_deg, rail_direction)
        s7_mm = self.calibration.nominal_cad_gap_mm - gap_mm
        s7 = s7_state(s7_mm, self.carriage)
        transforms: Dict[str, List[List[float]]] = {}
        for name, matrix in mechanism["transforms"].items():
            transforms[name] = _matrix4(matrix)
        # T02 est solidaire de P11 : le groupe plateforme du générateur le
        # déplace, même si cad._PLATFORM_GROUP ne le contient pas.
        transforms["T02"] = _matrix4(mechanism["visual"]["platform_xform"])
        for name in CARRIAGE_GROUP:
            transforms[name] = _matrix4(s7["T_carriage"])
        for name in S7_HORN_NAMES:
            transforms[name] = _matrix4(s7["R7"])
        transforms[S7_LINK_NAME] = _matrix4(s7["link_T"])
        return {
            "transforms": transforms,
            "carriage_x_mm": float(s7_mm),
            "s7_angle_deg": float(rail_deg),
            "s7_direction": rail_direction,
            "s7_gap_mm": float(gap_mm),
            "s7_gap_source": "table_calibration_interpolee",
            "s7_alpha_deg": float(s7["alpha_deg"]),
            "s7_link_home_mm": float(s7["link_home_mm"]),
            "s7_link_cur_mm": float(s7["link_cur_mm"]),
            "platform_pose": self.cad.pose_mm_deg(mechanism["P"]),
            "platform_theta_deg": [round(math.degrees(float(value)), 6)
                                   for value in mechanism["visual"]["theta"]],
            "convention": "matrices relatives au home, repère W ; ordre des articulations firmware",
            "source_kind": "consigne_cinematique_non_encodeur",
        }

    def group_names(self) -> Dict[str, List[str]]:
        return {
            "plateforme": list(self.cad._PLATFORM_GROUP) + ["T02"],
            "servos": list(self.cad._SERVOS),
            "rotules_palonniers": list(self.cad._HORN_BALLS),
            "bielles": list(self.cad._RODS),
            "chariot": list(CARRIAGE_GROUP),
            "s7_palonnier": list(S7_HORN_NAMES),
            "s7_bielle": [S7_LINK_NAME],
        }
