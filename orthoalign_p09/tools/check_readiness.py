#!/usr/bin/env python3
"""Disponibilité de la chaîne de mesure réelle (lecture seule).

Inspecte les fichiers du projet sans rien modifier et répond : que manque-t-il avant
une mesure réelle (groupe « Mesures (vision) ») et avant un mouvement des servos
(groupe « Mouvement (servos) ») ?

Règles :
- un champ absent, null (HOLD), vide ou invalide n'est jamais considéré comme prêt ;
- les seuils de capture null, un rig non VALIDATED, des images insuffisantes, des
  poids multiples ou un `motion_enabled=false` sont donc bloquants ;
- la synthèse « mouvement » exige aussi la chaîne de mesure, puisqu'un mouvement réel
  part d'une mesure et d'un résultat M4 réels ; `movement_config_ready` isole toutefois
  les seuls champs de mouvement ;
- code de sortie : 0 seulement si les mesures (vision) sont prêtes, 1 sinon, 2 en cas
  d'erreur d'invocation ou de racine introuvable.

Aucune valeur mesurée n'est inventée et aucun fichier n'est écrit. PyYAML n'est importé
que pour un document qui n'est pas déjà du JSON valide (les YAML du projet le sont).
"""
from __future__ import annotations

import argparse
import json
import math
import os
import sys
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Any

REPO_ROOT = Path(__file__).resolve().parents[1]

# Statuts machine (le rapport humain les traduit).
READY = "READY"
MISSING = "MISSING"
HOLD = "HOLD"
INVALID = "INVALID"
_LABEL = {READY: "OK", MISSING: "MANQUE", HOLD: "HOLD", INVALID: "INVALIDE"}
_PRIORITY = {INVALID: 0, HOLD: 1, MISSING: 2}

VISION = "vision"
MOVEMENT = "movement"

THRESHOLDS = ("max_dt_ns", "max_age_ns", "max_jump_ns", "sharpness_min", "motion_max_px")
NEXTRONIC_CONTROLS = ("brightness", "contrast", "saturation", "hue", "white_balance_automatic")
NEXTRONIC_FPS = (15, 30)
NEXTRONIC_SIZES = ((1280, 720), (640, 480))
WEIGHT_FILES = ("model.onnx", "best.pt", "model.engine")
IMAGE_EXTS = {".png", ".jpg", ".jpeg", ".bmp", ".tif", ".tiff", ".webp"}
DEFAULT_CLASS_NAMES = ("transversale", "oblique_30", "chevron")
DEFAULT_MOUNT_DEGREES = (0, 180)
MIN_FIT = 25
MIN_HOLDOUT = 5
DEFAULT_MODE = {"width": 1920, "height": 1080, "fourcc": "MJPG", "fps": 30}

CAPTURE = "calibration/capture.json"
CAPTURE_NEXTRONIC = "calibration/capture.nextronic.json"
TOP = "calibration/top.yaml"
SIDE = "calibration/side.yaml"
RIG = "calibration/rig.yaml"
JIG = "calibration/jig.yaml"
FRAMES = "config/frames.yaml"
MOUNTS = "config/mounts.yaml"
GOLDEN = "config/golden.yaml"
CARRIAGE = "config/carriage.yaml"
LIMITS = "config/limits.yaml"
WORKSPACE = "config/workspace.yaml"
CLASSES = "config/classes.yaml"
SHOTS = "data/REAL/shots.json"
REFINE = "build/refine"


# --------------------------------------------------------------------------- rapport
@dataclass
class Check:
    id: str
    group: str
    title: str
    status: str
    detail: str
    required: bool = True

    def to_dict(self) -> dict:
        return asdict(self)


@dataclass
class Context:
    root: Path
    docs: dict[str, tuple[Any, str | None, str]] = field(default_factory=dict)
    class_names: list[str] = field(default_factory=lambda: list(DEFAULT_CLASS_NAMES))
    mount_degrees: list[int | float] = field(default_factory=lambda: list(DEFAULT_MOUNT_DEGREES))

    def doc(self, rel: str) -> tuple[Any, str | None, str]:
        """Charge (doc, statut d'erreur éventuel, détail) ; mis en cache."""
        if rel not in self.docs:
            self.docs[rel] = load_document(self.root / rel)
        return self.docs[rel]


# --------------------------------------------------------------------------- lecture
def load_document(path: Path) -> tuple[Any, str | None, str]:
    """Lit un document sans l'écrire. JSON d'abord ; PyYAML seulement si nécessaire."""
    if not path.is_file():
        return None, MISSING, "fichier absent"
    try:
        text = path.read_text(encoding="utf-8")
    except OSError as exc:
        return None, INVALID, f"illisible : {exc}"
    try:
        return json.loads(text), None, ""
    except json.JSONDecodeError:
        pass
    try:
        import yaml  # noqa: PLC0415 - import paresseux, utile seulement pour du vrai YAML
    except ImportError:
        return None, INVALID, "YAML non JSON et PyYAML indisponible"
    try:
        doc = yaml.safe_load(text)
    except Exception as exc:  # noqa: BLE001 - toute erreur YAML devient un constat
        return None, INVALID, f"YAML invalide : {exc}"
    if doc is None:
        return None, INVALID, "document vide"
    return doc, None, ""


# --------------------------------------------------------------------------- outils
def _combine(issues: list[tuple[str, str]]) -> str:
    if not issues:
        return READY
    return min((s for s, _ in issues), key=lambda s: _PRIORITY.get(s, 9))


def _detail(issues: list[tuple[str, str]], empty: str = "non renseigné") -> str:
    return "; ".join(m for _, m in issues) if issues else empty


def _is_num(v: Any) -> bool:
    return isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(float(v))


def _fmt(v: Any) -> str:
    if isinstance(v, bool):
        return "true" if v else "false"
    if isinstance(v, float):
        return f"{v:.6g}"
    return str(v)


def _as_matrix(v: Any, rows: int, cols: int) -> list[list[float]] | None:
    if not isinstance(v, (list, tuple)) or len(v) != rows:
        return None
    out = []
    for row in v:
        if not isinstance(row, (list, tuple)) or len(row) != cols:
            return None
        if not all(_is_num(x) for x in row):
            return None
        out.append([float(x) for x in row])
    return out


def _matrix_issue(v: Any, rows: int, cols: int, label: str, *, se3: bool = False) -> tuple[str, str] | None:
    m = _as_matrix(v, rows, cols)
    if m is None:
        return INVALID, f"{label} : matrice {rows}x{cols} numérique attendue"
    if not se3:
        return None
    last = m[-1]
    if any(abs(last[j] - (1.0 if j == cols - 1 else 0.0)) > 1e-6 for j in range(cols)):
        return INVALID, f"{label} : dernière ligne différente de [0,0,0,1]"
    R = [[m[i][j] for j in range(3)] for i in range(3)]
    for i in range(3):
        for j in range(3):
            dot = sum(R[k][i] * R[k][j] for k in range(3))
            if abs(dot - (1.0 if i == j else 0.0)) > 1e-2:
                return INVALID, f"{label} : rotation non orthonormée"
    det = (R[0][0] * (R[1][1] * R[2][2] - R[1][2] * R[2][1])
           - R[0][1] * (R[1][0] * R[2][2] - R[1][2] * R[2][0])
           + R[0][2] * (R[1][0] * R[2][1] - R[1][1] * R[2][0]))
    if abs(det - 1.0) > 1e-2:
        return INVALID, f"{label} : déterminant {det:.4f} différent de +1"
    return None


def _size_issue(v: Any, label: str) -> tuple[str, str] | None:
    if v is None:
        return HOLD, f"{label} null"
    if (not isinstance(v, (list, tuple)) or len(v) != 2
            or not all(isinstance(x, int) and not isinstance(x, bool) for x in v)):
        return INVALID, f"{label} : [largeur, hauteur] entiers attendus"
    w, h = int(v[0]), int(v[1])
    if not (160 <= w <= 20000 and 160 <= h <= 20000):
        return INVALID, f"{label} : dimensions {w}x{h} invraisemblables"
    return None


def _K_issue(v: Any, size: tuple[int, int] | None, label: str = "K") -> tuple[str, str] | None:
    m = _as_matrix(v, 3, 3)
    if m is None:
        return INVALID, f"{label} : matrice 3x3 numérique attendue"
    fx, fy, cx, cy = m[0][0], m[1][1], m[0][2], m[1][2]
    if not (fx > 0 and fy > 0):
        return INVALID, f"{label} : focales fx/fy strictement positives attendues"
    if any(abs(m[2][j] - (1.0 if j == 2 else 0.0)) > 1e-6 for j in range(3)):
        return INVALID, f"{label} : dernière ligne différente de [0,0,1]"
    if size is not None:
        w, h = size
        if not (0.0 <= cx <= w and 0.0 <= cy <= h):
            return INVALID, f"{label} : centre optique ({cx:.1f},{cy:.1f}) hors image {w}x{h}"
        lo, hi = 0.1 * max(w, h), 20.0 * max(w, h)
        if not (lo <= fx <= hi and lo <= fy <= hi):
            return INVALID, f"{label} : focales hors plage plausible"
    if abs(m[0][1]) > 0.1 * max(fx, fy):
        return INVALID, f"{label} : terme de skew invraisemblable"
    return None


def _D_issue(v: Any, label: str = "D") -> tuple[str, str] | None:
    if not isinstance(v, (list, tuple)) or not v:
        return INVALID, f"{label} : liste de coefficients attendue"
    if not 4 <= len(v) <= 14:
        return INVALID, f"{label} : {len(v)} coefficients (4 à 14 attendus)"
    if not all(_is_num(x) for x in v):
        return INVALID, f"{label} : coefficients non numériques"
    if max(abs(float(x)) for x in v) > 10.0:
        return INVALID, f"{label} : coefficients invraisemblables (|x| > 10)"
    return None


def _pair_issue(v: Any, label: str) -> tuple[str, str] | None:
    if not isinstance(v, (list, tuple)) or len(v) != 2 or not all(_is_num(x) for x in v):
        return INVALID, f"{label} : [minimum, maximum] numérique attendu"
    if float(v[0]) > float(v[1]):
        return INVALID, f"{label} : minimum > maximum"
    return None


def _field(container: Any, key: str) -> tuple[str, Any]:
    """('ABSENT', None) | ('NULL', None) | ('OK', valeur)."""
    if key not in container:
        return "ABSENT", None
    value = container[key]
    if value is None:
        return "NULL", None
    return "OK", value


def _count_images(dirpath: Path) -> tuple[int | None, list[str]]:
    if not dirpath.is_dir():
        return None, []
    names = sorted(p.name for p in dirpath.iterdir()
                   if p.is_file() and p.suffix.lower() in IMAGE_EXTS)
    return len(names), names


# --------------------------------------------------------------------------- profils
def _capture_or_error(ctx: Context) -> tuple[dict | None, str | None, str]:
    cap, st, det = ctx.doc(CAPTURE)
    if st:
        return None, st, f"calibration/capture.json : {det}"
    if not isinstance(cap, dict):
        return None, INVALID, "calibration/capture.json : objet JSON attendu"
    return cap, None, ""


def _profile_of(cap: dict) -> tuple[str | None, list[tuple[str, str]]]:
    if "profile" not in cap:
        return "standard", []
    value = cap["profile"]
    if value is None:
        return None, [(HOLD, "profile null")]
    if not isinstance(value, str):
        return None, [(INVALID, "profile non textuel")]
    if value not in ("standard", "nextronic"):
        return value, [(INVALID, f"profile inconnu {value!r} (standard ou nextronic attendu)")]
    return value, []


def _effective_mode(cap: dict) -> tuple[dict, list[tuple[str, str]]]:
    """Mode effectif en appliquant les défauts de CaptureConfig pour les clés absentes."""
    mode: dict[str, Any] = {}
    issues: list[tuple[str, str]] = []
    for key, default in DEFAULT_MODE.items():
        if key not in cap:
            mode[key] = default
            continue
        value = cap[key]
        if value is None:
            issues.append((HOLD, f"{key} null"))
            mode[key] = None
        elif key in ("width", "height"):
            if isinstance(value, int) and not isinstance(value, bool) and value > 0:
                mode[key] = value
            else:
                issues.append((INVALID, f"{key} : entier positif attendu"))
                mode[key] = None
        elif key == "fourcc":
            if isinstance(value, str) and len(value) == 4:
                mode[key] = value
            else:
                issues.append((INVALID, "fourcc : 4 caractères attendus"))
                mode[key] = None
        else:  # fps
            if _is_num(value) and float(value) > 0:
                mode[key] = value
            else:
                issues.append((INVALID, "fps : numérique positif attendu"))
                mode[key] = None
    return mode, issues


def _active_profile(ctx: Context) -> str | None:
    cap, st, _ = _capture_or_error(ctx)
    if st or cap is None:
        return None
    profile, _ = _profile_of(cap)
    return profile


def _thresholds_set(doc: Any) -> bool:
    return isinstance(doc, dict) and all(
        _is_num(doc.get(k)) and float(doc.get(k)) > 0 for k in THRESHOLDS)


def _nextronic_controls_ok(doc: Any) -> bool:
    controls = doc.get("controls") if isinstance(doc, dict) else None
    return (isinstance(controls, dict) and set(controls) == set(NEXTRONIC_CONTROLS)
            and all(controls[k] is not None for k in NEXTRONIC_CONTROLS))


def _class_names(ctx: Context) -> list[str]:
    doc, st, _ = ctx.doc(CLASSES)
    if st is None and isinstance(doc, dict) and isinstance(doc.get("classes"), dict):
        names: list[str] = []
        for key in sorted(doc["classes"], key=lambda k: (not str(k).isdigit(), str(k))):
            value = doc["classes"][key]
            if isinstance(value, str) and value not in names:
                names.append(value)
        if names:
            return names
    return list(DEFAULT_CLASS_NAMES)


def _mount_degrees(ctx: Context) -> list[int | float]:
    for rel, key in ((MOUNTS, "mounts_deg"), (CARRIAGE, "mount_roll_deg")):
        doc, st, _ = ctx.doc(rel)
        if st is None and isinstance(doc, dict):
            values = doc.get(key)
            if isinstance(values, list) and values and all(_is_num(x) for x in values):
                return [int(x) if float(x).is_integer() else x for x in values]
    return list(DEFAULT_MOUNT_DEGREES)


def _profile_summary(ctx: Context) -> dict:
    cap, cap_st, _ = _capture_or_error(ctx)
    active = None
    if cap is not None:
        active, _ = _profile_of(cap)
    nxt, nxt_st, _ = ctx.doc(CAPTURE_NEXTRONIC)
    nxt_ok = isinstance(nxt, dict)
    return {
        "active": active,
        "source": CAPTURE if cap is not None else None,
        "standard_example_present": (ctx.root / "calibration/capture.example.json").is_file(),
        "nextronic_template": {
            "path": CAPTURE_NEXTRONIC,
            "present": nxt_st is None and nxt_ok,
            "profile": nxt.get("profile") if nxt_ok else None,
            "controls_set": _nextronic_controls_ok(nxt),
            "devices_set": bool(nxt_ok and nxt.get("top_device") and nxt.get("side_device")),
            "thresholds_set": _thresholds_set(nxt),
        },
        "nextronic_active_thresholds_set": bool(
            cap is not None and active == "nextronic" and _thresholds_set(cap)),
        "nextronic_template_path": CAPTURE_NEXTRONIC,
    }


# --------------------------------------------------------------------------- capture
def _check_capture_file(ctx: Context) -> tuple[str, str]:
    cap, st, det = _capture_or_error(ctx)
    if st:
        return st, det
    return READY, "calibration/capture.json présent"


def _check_capture_devices(ctx: Context) -> tuple[str, str]:
    cap, st, det = _capture_or_error(ctx)
    if st:
        return st, det
    issues: list[tuple[str, str]] = []
    values: dict[str, str] = {}
    for role, key in (("Top", "top_device"), ("Side", "side_device")):
        state, value = _field(cap, key)
        if state == "ABSENT":
            issues.append((MISSING, f"{key} absent"))
        elif state == "NULL":
            issues.append((HOLD, f"{key} null"))
        elif not isinstance(value, str) or not value.strip():
            issues.append((HOLD, f"{key} vide"))
        else:
            values[role] = value
            if not (value.startswith("/dev/v4l/by-path/") or value.startswith("/dev/v4l/by-id/")):
                issues.append((INVALID, f"{key} n'est pas un chemin USB stable (by-path/by-id)"))
    if len(values) == 2:
        try:
            same = os.path.realpath(values["Top"]) == os.path.realpath(values["Side"])
        except OSError:
            same = False
        if same or values["Top"] == values["Side"]:
            issues.append((INVALID, "top_device et side_device désignent la même caméra"))
    status = _combine(issues)
    if status == READY:
        return READY, f"Top={values['Top']} ; Side={values['Side']}"
    return status, _detail(issues, "caméras non renseignées")


def _check_capture_thresholds(ctx: Context) -> tuple[str, str]:
    cap, st, det = _capture_or_error(ctx)
    if st:
        return st, det
    issues: list[tuple[str, str]] = []
    good: dict[str, Any] = {}
    for key in THRESHOLDS:
        state, value = _field(cap, key)
        if state == "ABSENT":
            issues.append((MISSING, f"{key} absent"))
        elif state == "NULL":
            issues.append((HOLD, f"{key} null"))
        elif not _is_num(value):
            issues.append((INVALID, f"{key} non numérique"))
        elif float(value) <= 0:
            issues.append((INVALID, f"{key} doit être > 0"))
        else:
            good[key] = value
    status = _combine(issues)
    defined = ", ".join(f"{k}={_fmt(good[k])}" for k in THRESHOLDS if k in good)
    if status == READY:
        return READY, f"seuils non nuls : {defined}"
    return status, _detail(issues) + (f" ; définis : {defined}" if defined else "")


def _check_capture_controls(ctx: Context) -> tuple[str, str]:
    cap, st, det = _capture_or_error(ctx)
    if st:
        return st, det
    profile, _ = _profile_of(cap)
    state, controls = _field(cap, "controls")
    if state == "ABSENT":
        return MISSING, "controls absent (les valeurs par défaut de CaptureConfig contiennent des null)"
    if state == "NULL":
        return HOLD, "controls null"
    if not isinstance(controls, dict):
        return INVALID, "controls : objet attendu"
    if not controls:
        return HOLD, "controls vide"
    issues: list[tuple[str, str]] = []
    if profile == "nextronic":
        missing = [k for k in NEXTRONIC_CONTROLS if k not in controls]
        extra = [k for k in controls if k not in NEXTRONIC_CONTROLS]
        if missing:
            issues.append((MISSING, "contrôles Nextronic absents : " + ", ".join(missing)))
        if extra:
            issues.append((INVALID, "contrôles hors profil Nextronic : " + ", ".join(extra)))
    nulls = [k for k, v in controls.items() if v is None]
    if nulls:
        issues.append((HOLD, "contrôles null : " + ", ".join(nulls)))
    bad = [k for k, v in controls.items()
           if v is not None and not (isinstance(v, (int, float, bool)))]
    if bad:
        issues.append((INVALID, "valeurs non numériques : " + ", ".join(bad)))
    status = _combine(issues)
    if status == READY:
        shown = ", ".join(f"{k}={_fmt(controls[k])}" for k in sorted(controls))
        return READY, f"profil {profile or 'inconnu'} : {shown}"
    return status, _detail(issues)


def _check_capture_profile(ctx: Context) -> tuple[str, str]:
    cap, st, det = _capture_or_error(ctx)
    if st:
        return st, det
    profile, issues = _profile_of(cap)
    mode, mode_issues = _effective_mode(cap)
    issues = list(issues) + mode_issues
    if profile == "nextronic":
        if mode.get("fourcc") not in (None, "MJPG"):
            issues.append((INVALID, f"Nextronic : fourcc {mode['fourcc']!r} différent de MJPG"))
        if mode.get("fps") not in (None, *NEXTRONIC_FPS):
            issues.append((INVALID, f"Nextronic : fps {mode['fps']!r} hors 15/30"))
        if mode.get("width") is not None and (mode.get("width"), mode.get("height")) not in NEXTRONIC_SIZES:
            issues.append((INVALID, "Nextronic : résolution hors 1280x720 / 640x480"))
    status = _combine(issues)
    if status == READY:
        return READY, (f"profil actif : {profile} ; mode effectif "
                       f"{mode['width']}x{mode['height']} {mode['fourcc']} @ {_fmt(mode['fps'])} i/s")
    return status, _detail(issues)


def _check_capture_nextronic(ctx: Context) -> tuple[str, str]:
    """Template Nextronic + seuils du profil actif. Requis seulement si Nextronic est actif."""
    cap, _, _ = _capture_or_error(ctx)
    active = None
    if cap is not None:
        active, _ = _profile_of(cap)
    nxt, nxt_st, nxt_det = ctx.doc(CAPTURE_NEXTRONIC)
    issues: list[tuple[str, str]] = []
    notes: list[str] = []
    if nxt_st:
        issues.append((nxt_st, f"calibration/capture.nextronic.json : {nxt_det}"))
    elif not isinstance(nxt, dict):
        issues.append((INVALID, "capture.nextronic.json : objet attendu"))
    else:
        if nxt.get("profile") != "nextronic":
            issues.append((INVALID, f"capture.nextronic.json : profile={nxt.get('profile')!r} "
                                     "(nextronic attendu)"))
        mode, mode_issues = _effective_mode(nxt)
        issues.extend((s, f"template : {m}") for s, m in mode_issues)
        if mode.get("fourcc") not in (None, "MJPG"):
            issues.append((INVALID, f"template : fourcc {mode['fourcc']!r} différent de MJPG"))
        if mode.get("fps") not in (None, *NEXTRONIC_FPS):
            issues.append((INVALID, f"template : fps {mode['fps']!r} hors 15/30"))
        if mode.get("width") is not None and (mode.get("width"), mode.get("height")) not in NEXTRONIC_SIZES:
            issues.append((INVALID, "template : résolution hors 1280x720 / 640x480"))
        controls = nxt.get("controls")
        if not isinstance(controls, dict):
            issues.append((MISSING if "controls" not in nxt else HOLD, "template : controls absent/null"))
        else:
            missing = [k for k in NEXTRONIC_CONTROLS if k not in controls]
            extra = [k for k in controls if k not in NEXTRONIC_CONTROLS]
            nulls = [k for k in controls if controls[k] is None]
            if missing:
                issues.append((MISSING, "template : contrôles Nextronic absents " + ", ".join(missing)))
            if extra:
                issues.append((INVALID, "template : contrôles hors profil " + ", ".join(extra)))
            if nulls:
                issues.append((HOLD, "template : contrôles null " + ", ".join(nulls)))
        if _thresholds_set(nxt):
            notes.append("seuils du template définis")
        else:
            unset = [k for k in THRESHOLDS if not (_is_num(nxt.get(k)) and float(nxt.get(k)) > 0)]
            if active != "nextronic":
                # Profil standard : non bloquant, mais ne jamais présenter des seuils null comme prêts.
                issues.append((HOLD, "seuils Nextronic non définis : " + ", ".join(unset)))
            else:
                notes.append("seuils du template non définis (" + ", ".join(unset) + ") — attendu avant caractérisation")
        if not (nxt.get("top_device") and nxt.get("side_device")):
            notes.append("devices du template null (bind les renseigne)")
    if active == "nextronic":
        if cap is not None:
            missing = [k for k in THRESHOLDS if not (_is_num(cap.get(k)) and float(cap.get(k)) > 0)]
            if missing:
                issues.append((HOLD, "seuils Nextronic actifs null : " + ", ".join(missing)))
            if cap.get("profile") != "nextronic":
                issues.append((INVALID, f"profil actif {cap.get('profile')!r} différent de nextronic"))
    status = _combine(issues)
    prefix = ("profil Nextronic actif" if active == "nextronic"
              else f"profil Nextronic non requis (profil actif : {active or 'inconnu'})")
    if status == READY:
        return READY, prefix + (" ; template et seuils actifs définis" if active == "nextronic"
                                else " ; template Nextronic valide") + (" ; " + " ; ".join(notes) if notes else "")
    return status, prefix + " ; " + _detail(issues) + (" ; " + " ; ".join(notes) if notes else "")


# --------------------------------------------------------------------------- intrinsèques / rig
def _check_intrinsics(ctx: Context, role: str, rel: str) -> tuple[str, str]:
    name = Path(rel).name
    doc, st, det = ctx.doc(rel)
    if st:
        return st, f"{name} : {det}"
    if not isinstance(doc, dict):
        return INVALID, f"{name} : objet JSON/YAML attendu"
    issues: list[tuple[str, str]] = []
    info: list[str] = []
    if "role" in doc:
        rv = doc["role"]
        if rv is None:
            issues.append((HOLD, "role null"))
        elif rv != role:
            issues.append((INVALID, f"role {rv!r} différent de {role!r}"))
    src, sta = doc.get("source"), doc.get("status")
    if src is None and sta is None:
        issues.append((HOLD, "source/status absents : provenance réelle non garantie"))
    for label, value, allowed in (("source", src, {"REAL", "MEASURED"}),
                                  ("status", sta, {"MEASURED", "REAL"})):
        if label not in doc:
            continue
        if value is None:
            issues.append((HOLD, f"{label} null"))
            continue
        if not isinstance(value, str):
            issues.append((INVALID, f"{label} non textuel"))
            continue
        upper = value.upper()
        if upper == "SYN":
            issues.append((INVALID, f"{label}=SYN : étalonnage synthétique, pas une mesure réelle"))
        elif upper in ("DESIGN", "DESIGN_NOMINAL"):
            issues.append((HOLD, f"{label}={value}"))
        elif value not in allowed:
            issues.append((INVALID, f"{label}={value!r} inattendu"))
    size: tuple[int, int] | None = None
    size_key = "size_px" if "size_px" in doc else ("size" if "size" in doc else None)
    if size_key is None:
        issues.append((MISSING, "size_px absent"))
    else:
        state, value = _field(doc, size_key)
        if state == "NULL":
            issues.append((HOLD, f"{size_key} null"))
        elif state == "ABSENT":
            issues.append((MISSING, f"{size_key} absent"))
        else:
            issue = _size_issue(value, size_key)
            if issue:
                issues.append(issue)
            else:
                size = (int(value[0]), int(value[1]))
    for key in ("K", "D"):
        state, value = _field(doc, key)
        if state == "ABSENT":
            issues.append((MISSING, f"{key} absent"))
        elif state == "NULL":
            issues.append((HOLD, f"{key} null"))
        else:
            issue = _K_issue(value, size, "K") if key == "K" else _D_issue(value, "D")
            if issue:
                issues.append(issue)
            else:
                info.append(f"{key} {'3x3' if key == 'K' else f'[{len(value)}]'}")
    cap, _, _ = _capture_or_error(ctx)
    state, camera_id = _field(doc, "camera_id")
    if state == "ABSENT":
        issues.append((MISSING, "camera_id absent"))
    elif state == "NULL" or (isinstance(camera_id, str) and not camera_id.strip()):
        issues.append((HOLD, "camera_id null/vide"))
    elif not isinstance(camera_id, str):
        issues.append((INVALID, "camera_id non textuel"))
    else:
        info.append(f"camera_id={camera_id}")
        if cap is not None:
            device_key = "top_device" if role == "Top" else "side_device"
            device = cap.get(device_key)
            if isinstance(device, str) and device.strip() and device != camera_id:
                issues.append((INVALID, f"camera_id {camera_id!r} différent de capture.{device_key} {device!r}"))
    if cap is not None and size is not None:
        mode, _ = _effective_mode(cap)
        if mode.get("width") and mode.get("height") and (mode["width"], mode["height"]) != size:
            issues.append((INVALID, f"size_px {size[0]}x{size[1]} différent de capture "
                                     f"{mode['width']}x{mode['height']}"))
    status = _combine(issues)
    if status == READY:
        return READY, f"{name} : " + ", ".join(info)
    return status, f"{name} : " + _detail(issues)


def _check_intrinsics_quality(ctx: Context) -> tuple[str, str]:
    """Contrôles de qualité déclarés par intrinsics.py (indicatif, non bloquant)."""
    issues: list[tuple[str, str]] = []
    for rel in (TOP, SIDE):
        name = Path(rel).name
        doc, st, det = ctx.doc(rel)
        if st:
            issues.append((st, f"{name} : {det}"))
            continue
        if not isinstance(doc, dict):
            issues.append((INVALID, f"{name} : objet attendu"))
            continue
        checks = doc.get("checks")
        if isinstance(checks, dict):
            bad = [k for k, v in checks.items() if v is not True]
            if bad:
                issues.append((INVALID, f"{name} : contrôles non satisfaits ({', '.join(bad)})"))
        else:
            issues.append((HOLD, f"{name} : bloc checks absent"))
        rms = doc.get("rms_px")
        if _is_num(rms):
            if float(rms) > 0.5:
                issues.append((INVALID, f"{name} : rms_px {float(rms):.3f} > 0.5"))
        else:
            issues.append((HOLD, f"{name} : rms_px absent"))
        holdout = doc.get("holdout")
        hrms = holdout.get("rms_px") if isinstance(holdout, dict) else None
        if _is_num(hrms):
            if float(hrms) > 0.5:
                issues.append((INVALID, f"{name} : holdout.rms_px {float(hrms):.3f} > 0.5"))
        else:
            issues.append((HOLD, f"{name} : holdout.rms_px absent"))
        n_fit = doc.get("n_fit_views")
        if isinstance(n_fit, int) and not isinstance(n_fit, bool):
            if n_fit < MIN_FIT:
                issues.append((INVALID, f"{name} : n_fit_views {n_fit} < {MIN_FIT}"))
        else:
            issues.append((HOLD, f"{name} : n_fit_views absent"))
    status = _combine(issues)
    if status == READY:
        return READY, "RMS fit/holdout <= 0.5 px et contrôles intrinsèques satisfaits"
    return status, _detail(issues)


def _check_rig(ctx: Context) -> tuple[str, str]:
    doc, st, det = ctx.doc(RIG)
    if st:
        return st, f"calibration/rig.yaml : {det}"
    if not isinstance(doc, dict):
        return INVALID, "calibration/rig.yaml : objet attendu"
    issues: list[tuple[str, str]] = []
    info: list[str] = []
    status_value = doc.get("status")
    if "status" not in doc:
        issues.append((MISSING, "status absent"))
    elif status_value is None:
        issues.append((HOLD, "status null"))
    elif status_value == "VALIDATED":
        info.append("status=VALIDATED")
    elif status_value in ("DESIGN", "MEASURED_UNVALIDATED", "SYN"):
        issues.append((HOLD, f"status={status_value} (VALIDATED requis)"))
    else:
        issues.append((INVALID, f"status={status_value!r} inconnu"))
    state, source = _field(doc, "source")
    if state == "ABSENT":
        issues.append((MISSING, "source absent"))
    elif state == "NULL":
        issues.append((HOLD, "source null"))
    elif source == "REAL":
        info.append("source=REAL")
    elif source == "SYN":
        issues.append((INVALID, "source=SYN : étalonnage réel requis"))
    else:
        issues.append((INVALID, f"source={source!r} inattendu"))
    state, allowed = _field(doc, "physical_use_allowed")
    if state == "ABSENT":
        issues.append((MISSING, "physical_use_allowed absent"))
    elif state == "NULL":
        issues.append((HOLD, "physical_use_allowed null"))
    elif allowed is True:
        info.append("physical_use_allowed=true")
    elif allowed is False:
        issues.append((HOLD, "physical_use_allowed=false"))
    else:
        issues.append((INVALID, "physical_use_allowed booléen attendu"))
    state, fingerprint = _field(doc, "fingerprint")
    if state == "ABSENT":
        issues.append((MISSING, "fingerprint absent"))
    elif state == "NULL" or (isinstance(fingerprint, str) and not fingerprint.strip()):
        issues.append((HOLD, "fingerprint null/vide"))
    elif not isinstance(fingerprint, str):
        issues.append((INVALID, "fingerprint non textuel"))
    else:
        info.append(f"empreinte {fingerprint[:12]}…")
    state, cal_id = _field(doc, "calibration_id")
    if state == "ABSENT":
        issues.append((MISSING, "calibration_id absent"))
    elif state == "NULL" or (isinstance(cal_id, str) and not cal_id.strip()):
        issues.append((HOLD, "calibration_id null/vide"))
    elif not isinstance(cal_id, str):
        issues.append((INVALID, "calibration_id non textuel"))
    else:
        info.append(f"calibration_id={cal_id}")
    cams = doc.get("cameras")
    if cams is None:
        issues.append((HOLD if "cameras" in doc else MISSING, "cameras absent/null"))
        cams = {}
    elif not isinstance(cams, dict):
        issues.append((INVALID, "cameras : objet attendu"))
        cams = {}
    for role in ("Top", "Side"):
        cam = cams.get(role)
        if not isinstance(cam, dict):
            issues.append((MISSING if role not in cams else HOLD, f"cameras.{role} absent/null"))
            continue
        size: tuple[int, int] | None = None
        state, value = _field(cam, "size_px")
        if state != "OK":
            issues.append((HOLD if state == "NULL" else MISSING, f"cameras.{role}.size_px absent/null"))
        else:
            issue = _size_issue(value, f"cameras.{role}.size_px")
            if issue:
                issues.append(issue)
            else:
                size = (int(value[0]), int(value[1]))
        for key in ("K", "D", "B_T_C"):
            state, value = _field(cam, key)
            if state != "OK":
                issues.append((HOLD if state == "NULL" else MISSING,
                               f"cameras.{role}.{key} absent/null"))
                continue
            if key == "K":
                issue = _K_issue(value, size, f"cameras.{role}.K")
            elif key == "D":
                issue = _D_issue(value, f"cameras.{role}.D")
            else:
                issue = _matrix_issue(value, 4, 4, f"cameras.{role}.B_T_C", se3=True)
            if issue:
                issues.append(issue)
            else:
                info.append(f"{role}.{key}")
    status = _combine(issues)
    if status == READY:
        return READY, "rig réel VALIDATED, physical_use_allowed=true, K/D/B_T_C non nuls (" + ", ".join(info) + ")"
    return status, _detail(issues)


def _check_rig_consistency(ctx: Context) -> tuple[str, str]:
    rig, st, det = ctx.doc(RIG)
    if st:
        return st, f"calibration/rig.yaml : {det}"
    if not isinstance(rig, dict):
        return INVALID, "calibration/rig.yaml : objet attendu"
    issues: list[tuple[str, str]] = []
    cams = rig.get("cameras") if isinstance(rig.get("cameras"), dict) else {}
    cap, _, _ = _capture_or_error(ctx)
    mode = _effective_mode(cap)[0] if cap is not None else None
    if cap is None:
        issues.append((HOLD, "capture.json indisponible : cohérence non vérifiable"))
    for role in ("Top", "Side"):
        cam = cams.get(role) if isinstance(cams, dict) else None
        if not isinstance(cam, dict):
            issues.append((MISSING, f"rig.cameras.{role} absent"))
            continue
        rid = cam.get("camera_id")
        rsize = cam.get("size_px")
        if rid is None:
            issues.append((HOLD, f"rig.cameras.{role}.camera_id null"))
        if rsize is None:
            issues.append((HOLD, f"rig.cameras.{role}.size_px null"))
        if cap is not None:
            device_key = "top_device" if role == "Top" else "side_device"
            device = cap.get(device_key)
            if device is None:
                issues.append((HOLD, f"capture.{device_key} null : cohérence rig non vérifiable"))
            elif isinstance(rid, str) and rid.strip() and device != rid:
                issues.append((INVALID, f"rig.cameras.{role}.camera_id {rid!r} différent de "
                                         f"capture.{device_key} {device!r}"))
            if mode and mode.get("width") and mode.get("height") and rsize is not None:
                if isinstance(rsize, (list, tuple)) and len(rsize) == 2 \
                        and (mode["width"], mode["height"]) != (rsize[0], rsize[1]):
                    issues.append((INVALID, f"rig.cameras.{role}.size_px {rsize[0]}x{rsize[1]} différent de "
                                             f"capture {mode['width']}x{mode['height']}"))
        idoc, ist, _ = ctx.doc(TOP if role == "Top" else SIDE)
        if ist is not None or not isinstance(idoc, dict):
            issues.append((HOLD, f"intrinsèques {role} indisponibles : cohérence non vérifiable"))
        else:
            idd = idoc.get("camera_id")
            isz = idoc.get("size_px", idoc.get("size"))
            if isinstance(rid, str) and rid.strip() and isinstance(idd, str) and idd.strip() and rid != idd:
                issues.append((INVALID, f"rig.cameras.{role}.camera_id {rid!r} différent des "
                                         f"intrinsèques {idd!r}"))
            if (isinstance(rsize, (list, tuple)) and len(rsize) == 2
                    and isinstance(isz, (list, tuple)) and len(isz) == 2
                    and (rsize[0], rsize[1]) != (isz[0], isz[1])):
                issues.append((INVALID, f"rig.cameras.{role}.size_px {rsize[0]}x{rsize[1]} différent des "
                                         f"intrinsèques {isz[0]}x{isz[1]}"))
    status = _combine(issues)
    if status == READY:
        return READY, "Top/Side cohérents entre rig, capture.json et intrinsèques"
    return status, _detail(issues)


# --------------------------------------------------------------------------- données / jig
def _check_data_split(ctx: Context, kind: str, minimum: int) -> tuple[str, str]:
    issues: list[tuple[str, str]] = []
    counts: list[str] = []
    for role in ("Top", "Side"):
        rel = f"data/REAL/{role}/{kind}"
        count, _ = _count_images(ctx.root / rel)
        if count is None:
            issues.append((MISSING, f"{rel} absent"))
            continue
        counts.append(f"{role} {kind}={count}/{minimum}")
        if count < minimum:
            issues.append((MISSING, f"{rel} : {count} image(s), {minimum} attendues"))
    status = _combine(issues)
    if status == READY:
        return READY, ", ".join(counts)
    return status, _detail(issues) + (f" ; comptés : {', '.join(counts)}" if counts else "")


def _check_data_jig(ctx: Context) -> tuple[str, str]:
    rel = "data/REAL/jig"
    count, names = _count_images(ctx.root / rel)
    if count is None:
        return MISSING, f"{rel} absent"
    issues: list[tuple[str, str]] = []
    for role in ("Top", "Side"):
        if not any(Path(name).stem.lower().startswith(role.lower()) for name in names):
            issues.append((MISSING, f"{rel} : image {role} absente (top.png / side.png attendues)"))
    status = _combine(issues)
    if status == READY:
        return READY, "images jig : " + ", ".join(names)
    return status, _detail(issues) + (f" ; présentes : {', '.join(names)}" if names else "")


def _check_data_shots(ctx: Context) -> tuple[str, str]:
    doc, st, det = ctx.doc(SHOTS)
    if st:
        return st, f"data/REAL/shots.json : {det}"
    if not isinstance(doc, dict):
        return INVALID, "data/REAL/shots.json : objet attendu"
    issues: list[tuple[str, str]] = []
    info: list[str] = []
    rig, rig_st, _ = ctx.doc(RIG)
    rig_id = rig.get("calibration_id") if rig_st is None and isinstance(rig, dict) else None
    state, spec_id = _field(doc, "calibration_id")
    if state == "ABSENT":
        issues.append((MISSING, "calibration_id absent"))
    elif state == "NULL":
        issues.append((HOLD, "calibration_id null"))
    elif not isinstance(spec_id, str):
        issues.append((INVALID, "calibration_id non textuel"))
    elif isinstance(rig_id, str) and rig_id.strip() and spec_id != rig_id:
        issues.append((INVALID, f"calibration_id {spec_id!r} différent du rig {rig_id!r}"))
    else:
        info.append(f"calibration_id={spec_id}")
    state, face = _field(doc, "face")
    if state == "ABSENT":
        issues.append((MISSING, "face absent"))
    elif state == "NULL":
        issues.append((HOLD, "face null"))
    elif face not in ("top", "side"):
        issues.append((INVALID, f"face={face!r} (top ou side attendu)"))
    state, shots = _field(doc, "shots")
    if state == "ABSENT":
        issues.append((MISSING, "shots absent"))
    elif state == "NULL":
        issues.append((HOLD, "shots null"))
    elif not isinstance(shots, list):
        issues.append((INVALID, "shots : liste attendue"))
    elif not shots:
        issues.append((MISSING, "shots : liste vide"))
    else:
        names: set[str] = set()
        for index, item in enumerate(shots, 1):
            if not isinstance(item, dict):
                issues.append((INVALID, f"shots[{index}] : objet attendu"))
                continue
            name = item.get("name")
            if not isinstance(name, str) or not name.strip():
                label = f"#{index}"
                issues.append((MISSING, f"shots[{index}].name absent"))
            else:
                label = name
                if name in names:
                    issues.append((INVALID, f"nom de shot dupliqué {name!r}"))
                names.add(name)
            images = item.get("images")
            if not isinstance(images, dict):
                issues.append((MISSING, f"shot {label} : images absent"))
            else:
                for role in ("Top", "Side"):
                    state, rel = _field(images, role)
                    if state == "ABSENT":
                        issues.append((MISSING, f"shot {label} : images.{role} absent"))
                    elif state == "NULL":
                        issues.append((HOLD, f"shot {label} : images.{role} null"))
                    elif not isinstance(rel, str) or not rel.strip():
                        issues.append((INVALID, f"shot {label} : images.{role} chemin attendu"))
                    else:
                        img_path = Path(rel)
                        if not img_path.is_absolute():
                            img_path = ctx.root / "data/REAL" / img_path
                        if not img_path.is_file():
                            issues.append((INVALID, f"shot {label} : image {role} absente ({rel})"))
            state, board = _field(item, "B_T_board")
            if state == "ABSENT":
                issues.append((MISSING, f"shot {label} : B_T_board absent"))
            elif state == "NULL":
                issues.append((HOLD, f"shot {label} : B_T_board null"))
            else:
                issue = _matrix_issue(board, 4, 4, f"shot {label} : B_T_board", se3=True)
                if issue:
                    issues.append(issue)
        info.append(f"{len(shots)} shot(s)")
    status = _combine(issues)
    if status == READY:
        return READY, "shots.json valide : " + ", ".join(info)
    return status, "data/REAL/shots.json : " + _detail(issues)


def _check_jig(ctx: Context) -> tuple[str, str]:
    doc, st, det = ctx.doc(JIG)
    if st:
        return st, f"calibration/jig.yaml : {det}"
    if not isinstance(doc, dict):
        return INVALID, "calibration/jig.yaml : objet attendu"
    state, real = _field(doc, "real")
    if state == "ABSENT":
        return MISSING, "calibration/jig.yaml : bloc real absent"
    if state == "NULL":
        return HOLD, "calibration/jig.yaml : real null"
    if not isinstance(real, dict):
        return INVALID, "calibration/jig.yaml : real objet attendu"
    issues: list[tuple[str, str]] = []
    info: list[str] = []
    for key in ("B_T_J_as_built", "J_T_faces_as_built", "printed_pitch"):
        state, value = _field(real, key)
        if state == "ABSENT":
            issues.append((MISSING, f"real.{key} absent"))
        elif state == "NULL":
            issues.append((HOLD, f"real.{key} null"))
    state, b_t_j = _field(real, "B_T_J_as_built")
    if state == "OK":
        issue = _matrix_issue(b_t_j, 4, 4, "real.B_T_J_as_built", se3=True)
        if issue:
            issues.append(issue)
        else:
            info.append("B_T_J_as_built")
    state, faces = _field(real, "J_T_faces_as_built")
    if state == "OK":
        if not isinstance(faces, dict):
            issues.append((INVALID, "real.J_T_faces_as_built : objet {top, side} attendu"))
        else:
            for face in ("top", "side"):
                fstate, matrix = _field(faces, face)
                if fstate == "ABSENT":
                    issues.append((MISSING, f"real.J_T_faces_as_built.{face} absent"))
                elif fstate == "NULL":
                    issues.append((HOLD, f"real.J_T_faces_as_built.{face} null"))
                else:
                    issue = _matrix_issue(matrix, 4, 4, f"real.J_T_faces_as_built.{face}", se3=True)
                    if issue:
                        issues.append(issue)
            if all(face in faces and faces[face] is not None for face in ("top", "side")):
                info.append("J_T_faces_as_built")
    state, pitch = _field(real, "printed_pitch")
    if state == "OK":
        def _pitch_ok(value: Any) -> bool:
            return _is_num(value) and 0.0 < float(value) <= 0.5

        if isinstance(pitch, dict):
            for face in ("top", "side"):
                fstate, value = _field(pitch, face)
                if fstate == "ABSENT":
                    issues.append((MISSING, f"real.printed_pitch.{face} absent"))
                elif fstate == "NULL":
                    issues.append((HOLD, f"real.printed_pitch.{face} null"))
                elif not _pitch_ok(value):
                    issues.append((INVALID, f"real.printed_pitch.{face} : mètres attendus (0 < p <= 0.5)"))
            if all(face in pitch and _pitch_ok(pitch[face]) for face in ("top", "side")):
                info.append("printed_pitch")
        elif _pitch_ok(pitch):
            info.append("printed_pitch")
        else:
            issues.append((INVALID, "real.printed_pitch : mètres attendus (0 < p <= 0.5)"))
    status = _combine(issues)
    if status == READY:
        return READY, "cotes as-built présentes : " + ", ".join(info)
    return status, _detail(issues)


# --------------------------------------------------------------------------- poids / build
def _check_weights(ctx: Context) -> tuple[str, str]:
    active = [name for name in WEIGHT_FILES if (ctx.root / "weights" / name).is_file()]
    if not active:
        return MISSING, "aucun poids actif (attendu : un seul parmi weights/model.onnx, best.pt, model.engine)"
    if len(active) > 1:
        return INVALID, "plusieurs poids actifs (run_yolo exige un seul) : " + ", ".join(active)
    return READY, f"poids actif unique : weights/{active[0]}"


def _check_refine(ctx: Context) -> tuple[str, str]:
    path = ctx.root / REFINE
    if not path.exists():
        return MISSING, "build/refine absent (compiler avec make native)"
    if not path.is_file():
        return INVALID, "build/refine n'est pas un fichier"
    if not (path.stat().st_mode & 0o111):
        return INVALID, "build/refine présent mais non exécutable"
    return READY, "build/refine présent et exécutable"


# --------------------------------------------------------------------------- configs réelles
def _check_mounts_m2(ctx: Context) -> tuple[str, str]:
    doc, st, det = ctx.doc(MOUNTS)
    if st:
        return st, f"config/mounts.yaml : {det}"
    if not isinstance(doc, dict):
        return INVALID, "config/mounts.yaml : objet attendu"
    state, real = _field(doc, "real")
    if state == "ABSENT":
        return MISSING, "config/mounts.yaml : real absent"
    if state == "NULL":
        return HOLD, "config/mounts.yaml : real null"
    if not isinstance(real, dict):
        return INVALID, "config/mounts.yaml : real objet attendu"
    key = "M2_per_reproducible_mount_and_class"
    state, m2 = _field(real, key)
    if state == "ABSENT":
        return MISSING, f"real.{key} absent"
    if state == "NULL":
        return HOLD, f"real.{key} null"
    if not isinstance(m2, dict):
        return INVALID, f"real.{key} : objet par classe attendu"
    issues: list[tuple[str, str]] = []
    info: list[str] = []
    for class_name in ctx.class_names:
        state, by_mount = _field(m2, class_name)
        if state == "ABSENT":
            issues.append((MISSING, f"classe {class_name} absente"))
            continue
        if state == "NULL":
            issues.append((HOLD, f"M2.{class_name} null"))
            continue
        if not isinstance(by_mount, dict):
            issues.append((INVALID, f"M2.{class_name} : objet par montage attendu"))
            continue
        for degrees in ctx.mount_degrees:
            candidates = [str(degrees), f"{float(degrees):g}", str(float(degrees))]
            found = next((key for key in dict.fromkeys(candidates) if key in by_mount), None)
            if found is None:
                issues.append((MISSING, f"M2.{class_name}[{degrees}] absent"))
                continue
            matrix = by_mount[found]
            if matrix is None:
                issues.append((HOLD, f"M2.{class_name}[{found}] null"))
                continue
            issue = _matrix_issue(matrix, 4, 4, f"M2.{class_name}[{found}]", se3=True)
            if issue:
                issues.append(issue)
        info.append(class_name)
    status = _combine(issues)
    if status == READY:
        return READY, "M2 réel par classe et montage : " + ", ".join(info)
    return status, _detail(issues)


def _check_mounts_datum(ctx: Context) -> tuple[str, str]:
    doc, st, det = ctx.doc(MOUNTS)
    if st:
        return st, f"config/mounts.yaml : {det}"
    if not isinstance(doc, dict):
        return INVALID, "config/mounts.yaml : objet attendu"
    state, real = _field(doc, "real")
    if state != "OK" or not isinstance(real, dict):
        return (MISSING if state == "ABSENT" else HOLD), "config/mounts.yaml : real absent/null"
    state, value = _field(real, "F1_mount_datum")
    if state == "ABSENT":
        return MISSING, "real.F1_mount_datum absent (M3 réel exige ce champ)"
    if state == "NULL":
        return HOLD, "real.F1_mount_datum null (M3 réel exige ce champ)"
    if isinstance(value, (dict, list, str)) and not value:
        return HOLD, "real.F1_mount_datum vide"
    return READY, "real.F1_mount_datum renseigné"


def _check_golden(ctx: Context) -> tuple[str, str]:
    doc, st, det = ctx.doc(GOLDEN)
    if st:
        return st, f"config/golden.yaml : {det}"
    if not isinstance(doc, dict):
        return INVALID, "config/golden.yaml : objet attendu"
    state, real = _field(doc, "real_Gc")
    if state == "ABSENT":
        return MISSING, "config/golden.yaml : real_Gc absent"
    if state == "NULL":
        return HOLD, "config/golden.yaml : real_Gc null"
    if not isinstance(real, dict):
        return INVALID, "config/golden.yaml : real_Gc objet attendu"
    issues: list[tuple[str, str]] = []
    info: list[str] = []
    for class_name in ctx.class_names:
        state, entry = _field(real, class_name)
        if state == "ABSENT":
            issues.append((MISSING, f"real_Gc.{class_name} absent"))
            continue
        if state == "NULL":
            issues.append((HOLD, f"real_Gc.{class_name} null"))
            continue
        if not isinstance(entry, dict):
            issues.append((INVALID, f"real_Gc.{class_name} : objet attendu"))
            continue
        for key in ("F1_T_F2_at_approved_reduction", "measured_gap_m", "uncertainty_m"):
            fstate, value = _field(entry, key)
            if fstate == "ABSENT":
                issues.append((MISSING, f"real_Gc.{class_name}.{key} absent"))
            elif fstate == "NULL":
                issues.append((HOLD, f"real_Gc.{class_name}.{key} null"))
            elif key == "F1_T_F2_at_approved_reduction":
                issue = _matrix_issue(value, 4, 4, f"real_Gc.{class_name}.{key}", se3=True)
                if issue:
                    issues.append(issue)
            elif not _is_num(value):
                issues.append((INVALID, f"real_Gc.{class_name}.{key} : numérique attendu"))
        info.append(class_name)
    status = _combine(issues)
    if status == READY:
        return READY, "Gc réels présents pour : " + ", ".join(info)
    return status, _detail(issues)


# --------------------------------------------------------------------------- mouvement
def _check_frames_home(ctx: Context) -> tuple[str, str]:
    doc, st, det = ctx.doc(FRAMES)
    if st:
        return st, f"config/frames.yaml : {det}"
    if not isinstance(doc, dict):
        return INVALID, "config/frames.yaml : objet attendu"
    state, real = _field(doc, "real")
    if state == "ABSENT":
        return MISSING, "config/frames.yaml : real absent"
    if state == "NULL":
        return HOLD, "config/frames.yaml : real null"
    if not isinstance(real, dict):
        return INVALID, "config/frames.yaml : real objet attendu"
    state, value = _field(real, "P_home_measured")
    if state == "ABSENT":
        return MISSING, "real.P_home_measured absent"
    if state == "NULL":
        return HOLD, "real.P_home_measured null"
    issue = _matrix_issue(value, 4, 4, "real.P_home_measured", se3=True)
    if issue:
        return issue
    return READY, "real.P_home_measured renseigné (SE3 4x4)"


def _check_carriage_settings(ctx: Context) -> tuple[str, str]:
    doc, st, det = ctx.doc(CARRIAGE)
    if st:
        return st, f"config/carriage.yaml : {det}"
    if not isinstance(doc, dict):
        return INVALID, "config/carriage.yaml : objet attendu"
    issues: list[tuple[str, str]] = []
    info: list[str] = []
    state, maximum = _field(doc, "CARRIAGE_MAX_MM")
    if state == "ABSENT":
        issues.append((MISSING, "CARRIAGE_MAX_MM absent"))
    elif state == "NULL":
        issues.append((HOLD, "CARRIAGE_MAX_MM null"))
    elif not _is_num(maximum) or float(maximum) <= 0:
        issues.append((INVALID, "CARRIAGE_MAX_MM > 0 attendu"))
    else:
        info.append(f"CARRIAGE_MAX_MM={_fmt(maximum)}")
    for axis, expected in (("X", True), ("Z", False)):
        state, block = _field(doc, axis)
        if state == "ABSENT":
            issues.append((MISSING, f"{axis} absent"))
            continue
        if state == "NULL":
            issues.append((HOLD, f"{axis} null"))
            continue
        if not isinstance(block, dict):
            issues.append((INVALID, f"{axis} : objet attendu"))
            continue
        enabled = block.get("enabled")
        if enabled is expected:
            info.append(f"{axis}.enabled={_fmt(enabled)}")
        elif enabled is None:
            issues.append((HOLD, f"{axis}.enabled null"))
        elif enabled is (not expected):
            issues.append((HOLD, f"{axis}.enabled={_fmt(enabled)} ({_fmt(expected)} attendu)"))
        else:
            issues.append((INVALID, f"{axis}.enabled booléen attendu"))
        if axis == "X" and block.get("channel") != 6:
            issues.append((INVALID if block.get("channel") is not None else HOLD,
                           f"X.channel={block.get('channel')!r} (6 attendu)"))
    status = _combine(issues)
    if status == READY:
        return READY, "; ".join(info)
    return status, _detail(issues)


def _check_carriage_course(ctx: Context) -> tuple[str, str]:
    doc, st, det = ctx.doc(CARRIAGE)
    if st:
        return st, f"config/carriage.yaml : {det}"
    if not isinstance(doc, dict):
        return INVALID, "config/carriage.yaml : objet attendu"
    state, real = _field(doc, "real")
    if state == "ABSENT":
        return MISSING, "config/carriage.yaml : real absent"
    if state == "NULL":
        return HOLD, "config/carriage.yaml : real null"
    if not isinstance(real, dict):
        return INVALID, "config/carriage.yaml : real objet attendu"
    issues: list[tuple[str, str]] = []
    info: list[str] = []
    state, verified = _field(real, "course_verified")
    if state == "ABSENT":
        issues.append((MISSING, "real.course_verified absent"))
    elif state == "NULL":
        issues.append((HOLD, "real.course_verified null"))
    elif verified is True:
        info.append("course_verified=true")
    elif verified is False:
        issues.append((HOLD, "real.course_verified=false"))
    else:
        issues.append((INVALID, f"real.course_verified={verified!r} booléen attendu"))
    state, x_max = _field(real, "x_max_m")
    if state == "ABSENT":
        issues.append((MISSING, "real.x_max_m absent"))
    elif state == "NULL":
        issues.append((HOLD, "real.x_max_m null"))
    elif not _is_num(x_max) or float(x_max) <= 0:
        issues.append((INVALID, "real.x_max_m numérique > 0 attendu"))
    else:
        info.append(f"x_max_m={_fmt(x_max)}")
        maximum = doc.get("CARRIAGE_MAX_MM")
        if _is_num(maximum) and abs(float(x_max) * 1000.0 - float(maximum)) > 1e-5:
            issues.append((INVALID, f"real.x_max_m ({_fmt(x_max)} m) incohérent avec "
                                     f"CARRIAGE_MAX_MM ({_fmt(maximum)} mm)"))
    state, x_min = _field(real, "x_min_m")
    if state == "ABSENT":
        issues.append((MISSING, "real.x_min_m absent"))
    elif state == "NULL":
        issues.append((HOLD, "real.x_min_m null"))
    elif not _is_num(x_min) or float(x_min) != 0.0:
        issues.append((INVALID, f"real.x_min_m={x_min!r} (0 attendu par le pont)"))
    else:
        info.append("x_min_m=0")
    status = _combine(issues)
    if status == READY:
        return READY, "; ".join(info)
    return status, _detail(issues)


def _check_carriage_s7(ctx: Context) -> tuple[str, str]:
    doc, st, det = ctx.doc(CARRIAGE)
    if st:
        return st, f"config/carriage.yaml : {det}"
    if not isinstance(doc, dict):
        return INVALID, "config/carriage.yaml : objet attendu"
    state, real = _field(doc, "real")
    if state != "OK" or not isinstance(real, dict):
        return (MISSING if state == "ABSENT" else HOLD), "config/carriage.yaml : real absent/null"
    issues: list[tuple[str, str]] = []
    info: list[str] = []
    state, verified = _field(real, "S7_channel_verified")
    if state == "ABSENT":
        issues.append((MISSING, "real.S7_channel_verified absent"))
    elif state == "NULL":
        issues.append((HOLD, "real.S7_channel_verified null"))
    elif verified is True:
        info.append("S7_channel_verified=true")
    elif verified is False:
        issues.append((HOLD, "real.S7_channel_verified=false"))
    else:
        issues.append((INVALID, f"real.S7_channel_verified={verified!r} booléen attendu"))
    state, table = _field(real, "S7_us_to_x_table_both_directions")
    if state == "ABSENT":
        issues.append((MISSING, "real.S7_us_to_x_table_both_directions absent"))
    elif state == "NULL":
        issues.append((HOLD, "real.S7_us_to_x_table_both_directions null"))
    elif not isinstance(table, dict):
        issues.append((INVALID, "real.S7_us_to_x_table_both_directions : objet {advance, return} attendu"))
    else:
        for direction in ("advance", "return"):
            fstate, points = _field(table, direction)
            if fstate == "ABSENT":
                issues.append((MISSING, f"S7_us_to_x_table_both_directions.{direction} absent"))
            elif fstate == "NULL" or not points:
                issues.append((HOLD, f"S7_us_to_x_table_both_directions.{direction} vide/null"))
            else:
                info.append(f"table {direction}")
    status = _combine(issues)
    if status == READY:
        return READY, "; ".join(info)
    return status, _detail(issues)


def _check_carriage_extra(ctx: Context) -> tuple[str, str]:
    """Champs réels complémentaires du guide (référence, répétabilité, arrêt) : indicatif."""
    doc, st, det = ctx.doc(CARRIAGE)
    if st:
        return st, f"config/carriage.yaml : {det}"
    if not isinstance(doc, dict):
        return INVALID, "config/carriage.yaml : objet attendu"
    state, real = _field(doc, "real")
    if state != "OK" or not isinstance(real, dict):
        return (MISSING if state == "ABSENT" else HOLD), "config/carriage.yaml : real absent/null"
    issues: list[tuple[str, str]] = []
    info: list[str] = []
    for key in ("home_or_feedback", "repeatability_m", "braking_clearance_m"):
        fstate, value = _field(real, key)
        if fstate == "ABSENT":
            issues.append((MISSING, f"real.{key} absent"))
        elif fstate == "NULL" or (isinstance(value, (dict, list, str)) and not value):
            issues.append((HOLD, f"real.{key} null/vide"))
        else:
            info.append(key)
    status = _combine(issues)
    if status == READY:
        return READY, "champs complémentaires renseignés : " + ", ".join(info)
    return status, _detail(issues)


def _check_limits_motion(ctx: Context) -> tuple[str, str]:
    doc, st, det = ctx.doc(LIMITS)
    if st:
        return st, f"config/limits.yaml : {det}"
    if not isinstance(doc, dict):
        return INVALID, "config/limits.yaml : objet attendu"
    state, value = _field(doc, "motion_enabled")
    if state == "ABSENT":
        return MISSING, "motion_enabled absent"
    if state == "NULL":
        return HOLD, "motion_enabled null"
    if value is True:
        return READY, "motion_enabled=true"
    if value is False:
        return HOLD, "motion_enabled=false : émission physique interdite par conception"
    return INVALID, f"motion_enabled={value!r} booléen attendu"


def _check_limits_real(ctx: Context) -> tuple[str, str]:
    doc, st, det = ctx.doc(LIMITS)
    if st:
        return st, f"config/limits.yaml : {det}"
    if not isinstance(doc, dict):
        return INVALID, "config/limits.yaml : objet attendu"
    state, real = _field(doc, "real")
    if state == "ABSENT":
        return MISSING, "config/limits.yaml : real absent"
    if state == "NULL":
        return HOLD, "config/limits.yaml : real null"
    if not isinstance(real, dict):
        return INVALID, "config/limits.yaml : real objet attendu"
    issues: list[tuple[str, str]] = []
    info: list[str] = []
    fstate, home = _field(real, "measured_home_us_polarities_and_stops")
    if fstate == "ABSENT":
        issues.append((MISSING, "real.measured_home_us_polarities_and_stops absent"))
    elif fstate == "NULL":
        issues.append((HOLD, "real.measured_home_us_polarities_and_stops null"))
    elif isinstance(home, (dict, list, str)) and not home:
        issues.append((HOLD, "real.measured_home_us_polarities_and_stops vide"))
    fstate, settle = _field(real, "settling_threshold")
    if fstate == "ABSENT":
        issues.append((MISSING, "real.settling_threshold absent"))
    elif fstate == "NULL":
        issues.append((HOLD, "real.settling_threshold null"))
    elif not _is_num(settle) or float(settle) <= 0:
        issues.append((INVALID, "real.settling_threshold numérique > 0 attendu"))
    state, order = _field(real, "physical_channel_order")
    if state == "ABSENT":
        issues.append((MISSING, "real.physical_channel_order absent"))
    elif state == "NULL":
        issues.append((HOLD, "real.physical_channel_order null"))
    elif not isinstance(order, dict):
        issues.append((INVALID, "real.physical_channel_order : objet attendu"))
    else:
        expected = {f"S{i}": i for i in range(6)}
        bad = [k for k, v in expected.items() if order.get(k) != v]
        extra = [k for k in order if k not in expected and k != "S7"]
        bad_s7 = "S7" in order and order["S7"] != 6
        if bad:
            issues.append((HOLD, "real.physical_channel_order incomplet/incorrect : " + ", ".join(bad)))
        if extra:
            issues.append((INVALID, "real.physical_channel_order clés inattendues : " + ", ".join(extra)))
        if bad_s7:
            issues.append((INVALID, "real.physical_channel_order.S7 != 6"))
        if not bad and not extra and not bad_s7:
            info.append("physical_channel_order")
    state, collision = _field(real, "collision_limits")
    if state == "ABSENT":
        issues.append((MISSING, "real.collision_limits absent"))
    elif state == "NULL":
        issues.append((HOLD, "real.collision_limits null"))
    elif not isinstance(collision, dict):
        issues.append((INVALID, "real.collision_limits : objet attendu"))
    else:
        state, boxes = _field(collision, "keepout_boxes_B")
        if state == "ABSENT":
            issues.append((MISSING, "real.collision_limits.keepout_boxes_B absent"))
        elif state == "NULL":
            issues.append((HOLD, "real.collision_limits.keepout_boxes_B null"))
        elif not isinstance(boxes, list) or not boxes:
            issues.append((HOLD if boxes in (None, []) else INVALID,
                           "keepout_boxes_B : liste non vide de boîtes attendue"))
        else:
            for index, box in enumerate(boxes, 1):
                matrix = _as_matrix(box, 2, 3)
                if matrix is None:
                    issues.append((INVALID, f"keepout_boxes_B[{index}] : [[xmin,ymin,zmin],[xmax,ymax,zmax]] attendu"))
                    continue
                if any(matrix[0][j] >= matrix[1][j] for j in range(3)):
                    issues.append((INVALID, f"keepout_boxes_B[{index}] : minimum >= maximum sur un axe"))
            info.append(f"{len(boxes)} boîte(s) keepout")
        state, rod = _field(collision, "rod_rod_min_m")
        if state == "ABSENT":
            issues.append((MISSING, "real.collision_limits.rod_rod_min_m absent"))
        elif state == "NULL":
            issues.append((HOLD, "real.collision_limits.rod_rod_min_m null"))
        elif not _is_num(rod) or float(rod) <= 0:
            issues.append((INVALID, "real.collision_limits.rod_rod_min_m > 0 attendu"))
        else:
            info.append(f"rod_rod_min_m={_fmt(rod)}")
    state, envelope = _field(real, "commissioned_control_envelope")
    if state == "ABSENT":
        issues.append((MISSING, "real.commissioned_control_envelope absent"))
    elif state == "NULL":
        issues.append((HOLD, "real.commissioned_control_envelope null"))
    elif not isinstance(envelope, dict):
        issues.append((INVALID, "real.commissioned_control_envelope : objet attendu"))
    else:
        for axis in ("x_mm", "y_mm", "z_mm", "rx_deg", "ry_deg", "rz_deg"):
            fstate, value = _field(envelope, axis)
            if fstate == "ABSENT":
                issues.append((MISSING, f"envelope.{axis} absent"))
            elif fstate == "NULL":
                issues.append((HOLD, f"envelope.{axis} null"))
            else:
                issue = _pair_issue(value, f"envelope.{axis}")
                if issue:
                    issues.append(issue)
        for flag in ("p08_checked", "firmware_axes_checked", "path_checked"):
            fstate, value = _field(envelope, flag)
            if fstate == "ABSENT":
                issues.append((MISSING, f"envelope.{flag} absent"))
            elif fstate == "NULL":
                issues.append((HOLD, f"envelope.{flag} null"))
            elif value is not True:
                issues.append((HOLD, f"envelope.{flag}={value!r} (true requis)"))
            else:
                info.append(flag)
    status = _combine(issues)
    if status == READY:
        return READY, "champs réels des limites présents : " + ", ".join(info)
    return status, _detail(issues)


def _check_limits_combined(ctx: Context) -> tuple[str, str]:
    """ALIGN combiné : indicatif, requis seulement pour une commande combinée."""
    doc, st, det = ctx.doc(LIMITS)
    if st:
        return st, f"config/limits.yaml : {det}"
    if not isinstance(doc, dict):
        return INVALID, "config/limits.yaml : objet attendu"
    real = doc.get("real")
    envelope = real.get("commissioned_control_envelope") if isinstance(real, dict) else None
    if not isinstance(envelope, dict):
        return HOLD, "commissioned_control_envelope indisponible"
    state, value = _field(envelope, "combined_checked")
    if state == "ABSENT":
        return MISSING, "envelope.combined_checked absent"
    if state == "NULL":
        return HOLD, "envelope.combined_checked null"
    if value is True:
        return READY, "envelope.combined_checked=true (ALIGN combiné qualifié)"
    if value is False:
        return HOLD, "envelope.combined_checked=false (ALIGN combiné non qualifié ; requis seulement pour ALIGN)"
    return INVALID, f"envelope.combined_checked={value!r} booléen attendu"


def _check_workspace_real(ctx: Context) -> tuple[str, str]:
    doc, st, det = ctx.doc(WORKSPACE)
    if st:
        return st, f"config/workspace.yaml : {det}"
    if not isinstance(doc, dict):
        return INVALID, "config/workspace.yaml : objet attendu"
    state, real = _field(doc, "real")
    if state == "ABSENT":
        return MISSING, "config/workspace.yaml : real absent"
    if state == "NULL":
        return HOLD, "config/workspace.yaml : real null"
    if not isinstance(real, dict):
        return INVALID, "config/workspace.yaml : real objet attendu"
    issues: list[tuple[str, str]] = []
    info: list[str] = []
    for key in ("coupled_collision_free_envelope", "P08_clearance_by_pair",
                "carriage_clearance", "path_margin"):
        fstate, value = _field(real, key)
        if fstate == "ABSENT":
            issues.append((MISSING, f"real.{key} absent"))
        elif fstate == "NULL":
            issues.append((HOLD, f"real.{key} null"))
        elif isinstance(value, (dict, list, str)) and not value:
            issues.append((HOLD, f"real.{key} vide"))
        else:
            info.append(key)
    status = _combine(issues)
    if status == READY:
        return READY, "champs réels présents : " + ", ".join(info)
    return status, _detail(issues)


# --------------------------------------------------------------------------- exécution
def _add(checks: list[Check], id_: str, group: str, title: str, result: tuple[str, str],
         *, required: bool = True) -> None:
    status, detail = result
    checks.append(Check(id_, group, title, status, detail, required))


def run_checks(root: str | Path = REPO_ROOT) -> dict:
    """Inspecte la racine et retourne le rapport structuré (aucune écriture)."""
    root = Path(root)
    ctx = Context(root=root)
    ctx.class_names = _class_names(ctx)
    ctx.mount_degrees = _mount_degrees(ctx)

    vision: list[Check] = []
    _add(vision, "capture.file", VISION, "calibration/capture.json", _check_capture_file(ctx))
    _add(vision, "capture.devices", VISION, "Caméras Top/Side (chemins USB stables)",
         _check_capture_devices(ctx))
    _add(vision, "capture.thresholds", VISION, "Seuils de capture non nuls",
         _check_capture_thresholds(ctx))
    _add(vision, "capture.controls", VISION, "Contrôles V4L2 verrouillables", _check_capture_controls(ctx))
    _add(vision, "capture.profile", VISION, "Profil de capture deux caméras", _check_capture_profile(ctx))
    nextronic_required = _active_profile(ctx) == "nextronic"
    _add(vision, "capture.nextronic", VISION, "Profil Nextronic (template et seuils)",
         _check_capture_nextronic(ctx), required=nextronic_required)
    _add(vision, "intrinsics.top", VISION, "Intrinsèques Top (K/D/camera_id/taille)",
         _check_intrinsics(ctx, "Top", TOP))
    _add(vision, "intrinsics.side", VISION, "Intrinsèques Side (K/D/camera_id/taille)",
         _check_intrinsics(ctx, "Side", SIDE))
    _add(vision, "intrinsics.quality", VISION, "Qualité des intrinsèques (RMS/contrôles)",
         _check_intrinsics_quality(ctx), required=False)
    _add(vision, "rig", VISION, "Rig calibré VALIDATED", _check_rig(ctx))
    _add(vision, "rig.consistency", VISION, "Cohérence rig / capture / intrinsèques",
         _check_rig_consistency(ctx))
    _add(vision, "data.fit", VISION, "Images fit Top/Side (>= 25)", _check_data_split(ctx, "fit", MIN_FIT))
    _add(vision, "data.holdout", VISION, "Images holdout Top/Side (>= 5)",
         _check_data_split(ctx, "holdout", MIN_HOLDOUT))
    _add(vision, "data.jig", VISION, "Images de la mire (jig)", _check_data_jig(ctx))
    _add(vision, "data.shots", VISION, "Validation indépendante data/REAL/shots.json",
         _check_data_shots(ctx))
    _add(vision, "jig", VISION, "Cotes as-built du gabarit", _check_jig(ctx))
    _add(vision, "weights", VISION, "Poids YOLO actif unique", _check_weights(ctx))
    _add(vision, "build.refine", VISION, "Binaire build/refine", _check_refine(ctx))
    _add(vision, "mounts.M2", VISION, "M2 réel par classe et montage", _check_mounts_m2(ctx))
    _add(vision, "mounts.F1_mount_datum", VISION, "Référence de montage F1 (M3 réel)",
         _check_mounts_datum(ctx))
    _add(vision, "golden.Gc", VISION, "Références Gc réelles par classe", _check_golden(ctx))

    movement: list[Check] = []
    _add(movement, "frames.home", MOVEMENT, "P_home_measured", _check_frames_home(ctx))
    _add(movement, "carriage.settings", MOVEMENT, "Réglages chariot (CARRIAGE_MAX_MM, X/Z)",
         _check_carriage_settings(ctx))
    _add(movement, "carriage.course", MOVEMENT, "Course X vérifiée et cohérente", _check_carriage_course(ctx))
    _add(movement, "carriage.s7", MOVEMENT, "Canal S7 et table µs→mm", _check_carriage_s7(ctx))
    _add(movement, "carriage.extra_real", MOVEMENT, "Champs réels complémentaires du chariot",
         _check_carriage_extra(ctx), required=False)
    _add(movement, "limits.motion_enabled", MOVEMENT, "motion_enabled", _check_limits_motion(ctx))
    _add(movement, "limits.real", MOVEMENT, "Champs réels des limites", _check_limits_real(ctx))
    _add(movement, "limits.combined", MOVEMENT, "Commande combinée ALIGN (indicatif)",
         _check_limits_combined(ctx), required=False)
    _add(movement, "workspace.real", MOVEMENT, "Champs réels de l'espace de travail",
         _check_workspace_real(ctx))

    def summary(checks: list[Check]) -> dict:
        required = [c for c in checks if c.required]
        blocked = [c for c in required if c.status != READY]
        return {
            "ready": not blocked,
            "required_total": len(required),
            "required_ready": len(required) - len(blocked),
            "blockers": [c.to_dict() for c in blocked],
        }

    vision_summary = summary(vision)
    movement_summary = summary(movement)
    measurement_ready = vision_summary["ready"]
    movement_config_ready = movement_summary["ready"]
    movement_ready = measurement_ready and movement_config_ready
    exit_code = 0 if measurement_ready else 1
    return {
        "root": str(root.resolve()) if root.exists() else str(root),
        "read_only": True,
        "profiles": _profile_summary(ctx),
        "measurement_ready": measurement_ready,
        "movement_config_ready": movement_config_ready,
        "movement_ready": movement_ready,
        "exit_code": exit_code,
        "vision": {
            "label": "Mesures (vision)",
            "ready": measurement_ready,
            **vision_summary,
            "checks": [c.to_dict() for c in vision],
        },
        "movement": {
            "label": "Mouvement (servos)",
            "ready": movement_ready,
            "config_ready": movement_config_ready,
            "prerequisites_ready": measurement_ready,
            "required_total": movement_summary["required_total"],
            "required_ready": movement_summary["required_ready"],
            "blockers": movement_summary["blockers"],
            "checks": [c.to_dict() for c in movement],
        },
    }


# --------------------------------------------------------------------------- sortie
def render_text(report: dict) -> str:
    profiles = report["profiles"]
    template = profiles["nextronic_template"]
    nxt = "présent" if template["present"] else "absent"
    nxt += (f", profil={template['profile']!r}, contrôles={'ok' if template['controls_set'] else 'incomplets'}, "
            f"devices={'ok' if template['devices_set'] else 'null'}, "
            f"seuils={'définis' if template['thresholds_set'] else 'null'}")
    lines = [
        "OrthoAlign · disponibilité avant mesures réelles (lecture seule, aucun fichier modifié)",
        f"Racine : {report['root']}",
        f"Profil caméra actif : {profiles['active'] or 'inconnu (capture.json absent ou invalide)'} ; "
        f"template Nextronic : {nxt}.",
        "Les vérifications marquées « optionnel » sont informatives et ne bloquent pas la synthèse.",
        "",
    ]
    for key, title in (("vision", "Mesures (vision)"), ("movement", "Mouvement (servos)")):
        section = report[key]
        state = "PRÊT" if section["ready"] else "NON PRÊT"
        lines.append(f"=== {title} — {state} "
                     f"({section['required_ready']}/{section['required_total']} vérifications requises OK) ===")
        for check in section["checks"]:
            label = _LABEL.get(check["status"], check["status"])
            suffix = "" if check["required"] else " (optionnel, non bloquant)"
            lines.append(f"  [{label}] {check['title']}{suffix}")
            if check["detail"]:
                lines.append(f"          {check['detail']}")
        if section["blockers"]:
            lines.append("  Bloquants : " + ", ".join(b["id"] for b in section["blockers"]))
        lines.append("")
    lines.extend([
        "=== SYNTHÈSE ===",
        f"Mesures (vision) : {'PRÊTES' if report['measurement_ready'] else 'NON PRÊTES'}",
        f"Mouvement (servos) : {'PRÊT' if report['movement_ready'] else 'NON PRÊT'} "
        f"(config mouvement {'prête' if report['movement_config_ready'] else 'non prête'} ; "
        f"prérequis chaîne de mesure {'prêts' if report['vision']['ready'] else 'non prêts'})",
        f"Code de sortie : {report['exit_code']} (0 seulement si les mesures sont prêtes ; "
        "le mouvement est rapporté séparément)",
    ])
    return "\n".join(lines)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--root", type=Path, default=REPO_ROOT,
                        help="racine du projet OrthoAlign (défaut : %(default)s)")
    parser.add_argument("--json", action="store_true", help="sortie JSON uniquement")
    args = parser.parse_args(argv)
    if not args.root.is_dir():
        print(f"ERREUR: racine introuvable : {args.root}", file=sys.stderr)
        return 2
    try:
        report = run_checks(args.root)
    except Exception as exc:  # noqa: BLE001 - ne jamais masquer une erreur interne
        print(f"ERREUR interne: {type(exc).__name__}: {exc}", file=sys.stderr)
        return 2
    if args.json:
        print(json.dumps(report, indent=2, ensure_ascii=False))
    else:
        print(render_text(report))
    return int(report["exit_code"])


if __name__ == "__main__":
    sys.exit(main())
