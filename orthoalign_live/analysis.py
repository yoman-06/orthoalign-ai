"""Analyse SEG + OpenCV des deux vues (masques, axes, extrémités, écarts).

La segmentation YOLO fournit les masques ; OpenCV calcule les axes et les
extrémités. Les résultats sont exprimés en pixels et en degrés projetés dans
l'image, sans conversion métrique tant qu'une calibration géométrique n'est
pas fournie. La classification de fracture reste secondaire : le contrôle
porte sur l'axe et le jeu axial projeté.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from itertools import combinations
from math import atan2, degrees
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

import numpy as np

try:
    import cv2 as cv
except Exception:  # pragma: no cover
    cv = None  # type: ignore[assignment]

WIDTH, HEIGHT = 960, 540
MIN_CONF = 0.30


@dataclass
class Candidate:
    center_x: float
    bbox_width: float
    bbox_height: float
    mask: np.ndarray
    detection: Dict[str, Any]
    score: float = 0.0


@dataclass
class AnalysisOutcome:
    annotated: np.ndarray
    view: str
    message: str
    valid: bool = False
    features: List[float] = field(default_factory=list)
    tips: List[List[float]] = field(default_factory=list)
    keypoints: List[Dict[str, Any]] = field(default_factory=list)
    axes: List[Dict[str, float]] = field(default_factory=list)
    confidence: Optional[float] = None
    classes: List[int] = field(default_factory=list)
    partial: bool = False
    method: str = "mesure invalide"

    def as_dict(self) -> Dict[str, Any]:
        return {
            "view": self.view,
            "method": self.method,
            "message": self.message,
            "valid": self.valid,
            "s": (self.features if self.features else None),
            "tips": self.tips,
            "keypoints": self.keypoints,
            "axes": self.axes,
            "confidence": self.confidence,
            "classes": self.classes,
            "units": {"s": ["px", "px", "deg"], "tips": "px image 960x540"},
        }


# --------------------------------------------------------------------------- ROI
def _roi_center(config: Dict[str, Any]) -> Tuple[int, int]:
    center = config.get("center", [WIDTH // 2, HEIGHT // 2])
    try:
        x, y = int(center[0]), int(center[1])
    except Exception:
        x, y = WIDTH // 2, HEIGHT // 2
    return max(0, min(WIDTH, x)), max(0, min(HEIGHT, y))


def _trials(view: str) -> List[Tuple[float, str]]:
    trials = [(0.60, "flip"), (0.70, "normal"), (0.60, "contraste"), (0.50, "normal"),
              (0.80, "normal"), (1.00, "normal"), (0.50, "flip"), (0.40, "normal")]
    if view == "TOP":
        trials = [trials[3], trials[1], trials[4], trials[0], trials[2], *trials[5:]]
    priority = (1.0, "normal") if view == "TOP" else (0.7, "normal")
    if priority in trials:
        trials = [priority] + [trial for trial in trials if trial != priority]
    return trials


def _prepare_contrast(image: np.ndarray) -> np.ndarray:
    lab = cv.cvtColor(image, cv.COLOR_BGR2LAB)
    lab[:, :, 0] = cv.createCLAHE(clipLimit=1.8, tileGridSize=(8, 8)).apply(lab[:, :, 0])
    return cv.cvtColor(lab, cv.COLOR_LAB2BGR)


def candidates(observation: np.ndarray, center: Tuple[int, int], raw: np.ndarray,
               view: str, runtime: Any) -> Tuple[Optional[Tuple[float, Candidate, Candidate]], Optional[Candidate]]:
    best: Optional[Tuple[float, Candidate, Candidate]] = None
    single: Optional[Candidate] = None
    for fraction, mode in _trials(view):
        width, height = int(WIDTH * fraction), int(HEIGHT * fraction)
        x = int(np.clip(center[0] - width // 2, 0, WIDTH - width))
        y = int(np.clip(center[1] - height // 2, 0, HEIGHT - height))
        raw_h, raw_w = raw.shape[:2]
        crop = raw[round(y * raw_h / HEIGHT):round((y + height) * raw_h / HEIGHT),
                   round(x * raw_w / WIDTH):round((x + width) * raw_w / WIDTH)]
        if mode == "flip":
            crop = cv.flip(crop, 1)
        if mode == "contraste":
            crop = _prepare_contrast(crop)
        try:
            detections = runtime.predict(crop)
        except Exception:
            detections = []
        local: List[Candidate] = []
        for detection in detections:
            mask = detection.get("mask")
            if mask is None:
                continue
            if mode == "flip":
                mask = cv.flip(mask, 1)
            full = np.zeros((HEIGHT, WIDTH), np.uint8)
            resized = cv.resize(mask, (width, height), interpolation=cv.INTER_NEAREST)
            # Refermer uniquement les micro-trous de chaque instance à part.
            binary = (resized > 0).astype(np.uint8)
            if binary.ndim != 2 or not binary.any():
                continue
            kernel = cv.getStructuringElement(cv.MORPH_ELLIPSE, (3, 3))
            closed = cv.morphologyEx(binary, cv.MORPH_CLOSE, kernel)
            if cv.countNonZero(closed) <= 1.04 * cv.countNonZero(binary):
                binary = closed
            full[y:y + height, x:x + width] = binary
            count, labels, stats, _centroids = cv.connectedComponentsWithStats(full)
            if count < 2:
                continue
            biggest = 1 + int(stats[1:, 4].argmax())
            u, v, b, d, area = stats[biggest]
            if b < 35 or b < 1.25 * d or area < 300 or area < 0.37 * b * d:
                continue
            if min(u - x, v - y, x + width - u - b, y + height - v - d) < 2:
                continue
            component = labels == biggest
            candidate = Candidate(u + b / 2, b, d, full, detection)
            # Ne conserver que la composante principale du masque.
            candidate.mask = component.astype(np.uint8)
            local.append(candidate)
            if single is None or detection.get("conf", 0.0) > single.detection.get("conf", 0.0):
                single = candidate
        ordered = sorted(local, key=lambda item: item.center_x)
        pair_best: Optional[Tuple[float, Candidate, Candidate]] = None
        for left, right in combinations(ordered, 2):
            if right.center_x - left.center_x < 0.41 * (left.bbox_width + right.bbox_width):
                continue
            if min(left.bbox_width, right.bbox_width) < 0.5 * max(left.bbox_width, right.bbox_width):
                continue
            overlap = np.count_nonzero(left.mask & right.mask)
            if overlap > 0.05 * min(left.mask.sum(), right.mask.sum()):
                continue
            score = (min(left.detection.get("conf", 0.0), right.detection.get("conf", 0.0))
                     + 0.2 * max(left.detection.get("conf", 0.0), right.detection.get("conf", 0.0)))
            if pair_best is None or score > pair_best[0]:
                pair_best = (float(score), left, right)
        if pair_best is not None and (best is None or pair_best[0] > best[0]):
            best = pair_best
        # Première ROI valide suffisante : ne pas multiplier les inférences.
        if best is not None and best[0] > 0.80:
            break
    return best, single


# --------------------------------------------------------------------------- tracé / mesure
def _point(vector: Sequence[float]) -> Tuple[int, int]:
    return tuple(int(round(value)) for value in vector)  # type: ignore[return-value]


def _trace_fragment(out: np.ndarray, candidate: Candidate, index: int, color: Tuple[int, int, int],
                    *, partial: bool = False) -> Optional[Dict[str, Any]]:
    mask = candidate.mask
    ys, xs = np.where(mask)
    if not len(xs):
        return None
    left, right = int(xs.min()), int(xs.max())
    width = max(1, right - left)
    rows: List[Tuple[int, int, int]] = []
    for x in np.linspace(left + 0.15 * width, right - 0.15 * width, 32).astype(int):
        column = np.flatnonzero(mask[:, x])
        if len(column) > 4:
            rows.append((int(x), int(column[0]), int(column[-1])))
    if len(rows) < 12:
        return None
    u, top, bottom = np.array(rows).T
    fit = cv.fitLine(np.column_stack((u, (top + bottom) / 2)).astype("f"),
                     cv.DIST_HUBER, 0, 0.01, 0.01).ravel()
    vx, vy = float(fit[0]), float(fit[1])
    if abs(vx) < 1e-9:
        return None
    slope = vy / vx
    if abs(slope) > 0.6:
        return {"error": "Axe trop incliné"}
    mid = float(np.median((top + bottom) / 2 - slope * u))

    def point_at(x: float) -> np.ndarray:
        return np.array([x, mid + slope * x])

    # extrémité intérieure : T01 -> à droite, T02 -> à gauche
    end = point_at(right if index == 0 else left)
    if not partial:
        for line in (top, bottom):
            cv.polylines(out, [np.column_stack((u, line)).astype("int32")], False, color, 1, cv.LINE_AA)
        cv.line(out, _point(point_at(left)), _point(point_at(right)), (255, 240, 90), 2, cv.LINE_AA)
        for k in (0, -1):
            for value in (top, bottom):
                cv.circle(out, (int(u[k]), int(value[k])), 3, color, -1)
        for x in (u[0], u[-1]):
            cv.circle(out, _point(point_at(x)), 3, (255, 255, 255), -1)
        cv.circle(out, _point(end), 6, (0, 255, 255), -1)
    else:
        cv.circle(out, _point(end), 5, (255, 255, 255), -1)
        cv.putText(out, "T0%d masque partiel" % (index + 1), _point(point_at(left) + [0, -25]),
                   cv.FONT_HERSHEY_SIMPLEX, 0.45, color, 1, cv.LINE_AA)
    confidence = float(candidate.detection.get("conf", 0.0))
    detection_class = int(candidate.detection.get("cls", 0))
    label = "T0%d %d%%" % (index + 1, round(100 * confidence))
    cv.putText(out, label, _point(point_at(left) + [0, -candidate.bbox_height * 0.55 - 7]),
               cv.FONT_HERSHEY_SIMPLEX, 0.49, color, 1, cv.LINE_AA)
    keypoints = [
        {"fragment": "T0%d" % (index + 1), "name": "axe_debut", "u": float(point_at(u[0])[0]), "v": float(point_at(u[0])[1])},
        {"fragment": "T0%d" % (index + 1), "name": "axe_fin", "u": float(point_at(u[-1])[0]), "v": float(point_at(u[-1])[1])},
        {"fragment": "T0%d" % (index + 1), "name": "extremite", "u": float(end[0]), "v": float(end[1])},
    ]
    return {
        "point": end,
        "slope": slope,
        "mid": mid,
        "confidence": confidence,
        "class": detection_class,
        "label": label,
        "keypoints": keypoints,
    }


def analyze(preview: np.ndarray, raw: Optional[np.ndarray], view: str, runtime: Any,
            config: Optional[Dict[str, Any]] = None) -> AnalysisOutcome:
    """Analyse une vue et retourne l'image annotée et les mesures projetées."""
    config = config or {}
    image = preview.copy()
    center = _roi_center(config)
    best, single = candidates(image, center, raw if raw is not None else preview, view, runtime)
    if best is None and single is not None:
        partial = _trace_fragment(image, single, 0 if single.center_x < WIDTH / 2 else 1,
                                  (255, 180, 30), partial=True)
        del partial
        return AnalysisOutcome(image, view, "Masque partiel · pas de mesure · recentrer entre les fragments",
                               valid=False, partial=True,
                               confidence=float(single.detection.get("conf", 0.0)),
                               method="SEG+OpenCV partiel")
    if best is None:
        return AnalysisOutcome(image, view, "Paire absente · cliquez au milieu de la fracture pour recentrer",
                               valid=False, method="mesure invalide")
    _score, left, right = best
    colors = [(113, 231, 116), (255, 185, 64)]
    features: List[Dict[str, Any]] = []
    for index, candidate in enumerate((left, right)):
        try:
            result = _trace_fragment(image, candidate, index, colors[index])
        except Exception as exc:  # noqa: BLE001
            return AnalysisOutcome(image, view, f"Contours incomplets · {exc}", valid=False)
        if result is None or "error" in result:
            return AnalysisOutcome(image, view, "Contours incomplets", valid=False)
        features.append(result)
    try:
        (a, slope_a, _mid_a, _conf_a, cls_a, _label_a, _kp_a), \
        (b, slope_b, _mid_b, _conf_b, cls_b, _label_b, _kp_b) = (
            (f["point"], f["slope"], f["mid"], f["confidence"], f["class"], f["label"], f["keypoints"])
            for f in features)
    except Exception:
        return AnalysisOutcome(image, view, "Contours incomplets", valid=False)
    cv.line(image, _point(a), _point(b), (210, 215, 240), 1)
    distance_x = float(b[0] - a[0])
    if abs(distance_x) < 1e-9:
        return AnalysisOutcome(image, view, "Extrémités confondues", valid=False)
    mid_x = (a[0] + b[0]) / 2.0
    lateral = float(b[1] + slope_b * (mid_x - b[0]) - a[1] - slope_a * (mid_x - a[0]))
    angle = degrees(atan2(slope_b - slope_a, 1.0 + slope_a * slope_b))
    confidence = float(min(features[0]["confidence"], features[1]["confidence"]))
    message = (f"{features[0]['label']} · {features[1]['label']} | "
               f"X {distance_x:.1f} px · décalage {lateral:+.1f} px · angle image {angle:+.2f}°")
    tips = [features[0]["point"].tolist(), features[1]["point"].tolist()]
    keypoints = features[0]["keypoints"] + features[1]["keypoints"]
    axes = [
        {"fragment": "T01", "slope": float(slope_a), "intercept": float(features[0]["mid"])},
        {"fragment": "T02", "slope": float(slope_b), "intercept": float(features[1]["mid"])},
    ]
    outcome = AnalysisOutcome(
        annotated=image, view=view, message=message, valid=True,
        features=[distance_x, lateral, angle], tips=tips, keypoints=keypoints, axes=axes,
        confidence=confidence, classes=[int(cls_a), int(cls_b)], method="SEG+OpenCV",
    )
    return outcome


# --------------------------------------------------------------------------- estimation locale optionnelle
def fit_metric(pair: Sequence[Any], scales: Sequence[float]) -> str:
    """Estimation métrique facultative (géométrie CAO + échelles calibrées).

    Refusée sans calibration explicite : on ne fabrique jamais de millimètres
    à partir de pixels non calibrés. Cette fonction n'est pas utilisée par le
    cycle opérateur, qui reste en pixels et degrés projetés.
    """
    if not scales or any(not np.isfinite(value) or value <= 0 for value in scales):
        return "Échelle absente · mesures en pixels et degrés uniquement"
    return "Calibration géométrique non configurée · mesures projetées uniquement"
