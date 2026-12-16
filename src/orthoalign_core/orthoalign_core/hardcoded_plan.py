"""Mesures codées en dur pour la démonstration.


C'est ICI qu'il faut changer les consignes envoyées à l'hexapode.

- TARGET_POSE_MM_DEG : pose ABSOLUE finale envoyée à l'hexapode.
  Translations en millimètres, rotations en degrés.
  Axes : x = surge, y = sway, z = heave, roll / pitch / yaw.
- STEP_COUNT : nombre de pas intermédiaires envoyés à l'hexapode.
- STEP_INTERVAL_S : attente entre deux pas (secondes).
- AI_* : informations affichées dans le digital twin (modèle, confiance, etc.).

Le digital twin reçoit ces informations via /api/ai_analysis et les présente
comme le résultat de l'analyse IA. Les mêmes valeurs servent au plan WF2.

Après modification, les valeurs sont rechargées automatiquement (sans redémarrer
les nœuds) : la prochaine session et le prochain rafraîchissement du twin
utiliseront les nouvelles valeurs.
"""

import numpy as np

# ============================================================================
#  MESURES HEXAPODE À MODIFIER ICI
# ============================================================================
TARGET_POSE_MM_DEG = {
    "x": 1.8,       # translation avant/arrière (mm)
    "y": -1.8,      # translation latérale (mm)
    "z": 0.0,       # translation verticale (mm)
    "roll": 0.0,    # rotation (deg)
    "pitch": 0.0,   # rotation (deg)
    "yaw": 4.0,     # rotation (deg)
}

STEP_COUNT = 5           # nombre de mouvements intermédiaires
STEP_INTERVAL_S = 0.8    # secondes entre deux pas

# ============================================================================
#  INFORMATIONS "IA" AFFICHÉES DANS LE DIGITAL TWIN
# ============================================================================
AI_MODEL = "ORTHOALIGN AI"
AI_CONFIDENCE = 0.97
AI_STRUCTURES = 6
AI_SEGMENTATION = "Segmentation terminée"
AI_DETECTION = "Plan généré"


def target_pose_rad_m():
    """Retourne la cible au format interne : [m, m, m, rad, rad, rad]."""
    t = TARGET_POSE_MM_DEG
    return [
        float(t.get("x", 0.0)) / 1000.0,
        float(t.get("y", 0.0)) / 1000.0,
        float(t.get("z", 0.0)) / 1000.0,
        float(np.deg2rad(float(t.get("roll", 0.0)))),
        float(np.deg2rad(float(t.get("pitch", 0.0)))),
        float(np.deg2rad(float(t.get("yaw", 0.0)))),
    ]


def target_pose_full():
    """Retourne la cible en [x, y, z, roll, pitch, yaw] dans les unités firmware."""
    t = TARGET_POSE_MM_DEG
    return [
        float(t.get("x", 0.0)),
        float(t.get("y", 0.0)),
        float(t.get("z", 0.0)),
        float(t.get("roll", 0.0)),
        float(t.get("pitch", 0.0)),
        float(t.get("yaw", 0.0)),
    ]


def target_pose_formatted():
    """Cible au format attendu par le digital twin (mm / deg)."""
    t = TARGET_POSE_MM_DEG
    return {
        "x": float(t.get("x", 0.0)),
        "y": float(t.get("y", 0.0)),
        "z": float(t.get("z", 0.0)),
        "roll": float(t.get("roll", 0.0)),
        "pitch": float(t.get("pitch", 0.0)),
        "yaw": float(t.get("yaw", 0.0)),
    }


def analysis_payload():
    """Payload JSON affiché par le digital twin.

    Les valeurs affichées dans les panneaux Paramètres / Résultats sont
    dérivées de la cible hexapode pour rester cohérentes.
    """
    target = target_pose_formatted()
    yaw = abs(target["yaw"])
    lateral = abs(target["y"])
    return {
        "model": AI_MODEL,
        "confidence": float(AI_CONFIDENCE),
        "structures": int(AI_STRUCTURES),
        "segmentation": AI_SEGMENTATION,
        "detection": AI_DETECTION,
        "target": target,
        "target_pose": target,  # alias pratique
        "values": {
            "angle": yaw,
            "lateral": lateral,
            "rotation": target["yaw"],
            "translation": target["x"],
        },
        "initial_alignment_deg": yaw,
        "final_alignment_deg": 0.0,
        "correction_angle_deg": yaw,
        "lateral_shift_mm": lateral,
        "units": {"translation": "mm", "rotation": "deg"},
    }
