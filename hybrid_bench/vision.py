"""Vision hybride OrthoAlign : SEG (3 classes) + POSE (T01/T02, 7 repères).

Remplace l'ancien YOLO ``best.pt`` du digital twin. Sorties ONNX brutes,
NMS externe, letterbox générique 114 (l'image garde son ratio). Aucun
``ultralytics`` ni ``torch`` : seul ``onnxruntime`` est nécessaire.

Le module est volontairement sans état global importé : onnxruntime n'est
chargé qu'au premier appel à :func:`predict`. Les tests hors ligne peuvent donc
tester le décodage et l'appariement sans modèle.
"""
from __future__ import annotations

import os
import threading
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

import numpy as np
import cv2 as cv

INPUT_SIZE = 768
PAD_VALUE = 114
CONF_THRESHOLD = 0.30
NMS_THRESHOLD = 0.50
MAX_INSTANCES = 20
CLASS_NAMES = ["Transversale", "Oblique 30", "Chevron"]
ROLE_NAMES = ["T01", "T02"]

ROOT = Path(__file__).resolve().parent.parent
_MODEL_DIRS = [
    ROOT / "models",
    ROOT.parent / "orthoalign_p09" / "weights",
    ROOT / "orthoalign_p09" / "weights",
]
_SEG_NAMES = ("seg/best.onnx", "model.onnx", "best.onnx")
_POSE_NAMES = ("pose/best.onnx", "pose.onnx")

_lock = threading.RLock()
_sessions: Dict[str, Tuple[Any, Any]] = {}


def _model_dirs() -> List[Path]:
    dirs: List[Path] = []
    env = os.environ.get("HYBRID_MODELS_DIR")
    if env:
        dirs.append(Path(env).expanduser())
    dirs.extend(_MODEL_DIRS)
    return dirs


def model_path(kind: str) -> Optional[Path]:
    """Chemins acceptés : ``models/seg/best.onnx``, ``weights/model.onnx``, etc."""
    names = _SEG_NAMES if kind == "seg" else _POSE_NAMES
    for base in _model_dirs():
        for name in names:
            path = base / name
            if path.is_file():
                return path
    return None


def models_ready() -> bool:
    """Les deux fichiers ONNX sont présents (sans les charger)."""
    return model_path("seg") is not None and model_path("pose") is not None


def _session(kind: str) -> Tuple[Any, Any]:
    with _lock:
        if kind in _sessions:
            return _sessions[kind]
        if kind not in ("seg", "pose"):
            raise ValueError(f"modèle inconnu : {kind}")
        path = model_path(kind)
        if path is None:
            raise ValueError(f"modèle {kind} absent (models/{kind}/best.onnx)")
        import onnxruntime as ort
        ort.disable_telemetry_events()
        opt = ort.SessionOptions()
        opt.intra_op_num_threads = max(1, int(os.environ.get("HYBRID_THREADS", "2")))
        opt.enable_cpu_mem_arena = False
        session = ort.InferenceSession(str(path), opt, providers=["CPUExecutionProvider"])
        inp = session.get_inputs()[0]
        shape = [int(v) if isinstance(v, int) else -1 for v in inp.shape]
        if shape != [1, 3, INPUT_SIZE, INPUT_SIZE]:
            raise ValueError(f"{path.name} : entrée {inp.shape}, 1x3x768x768 attendue")
        _sessions[kind] = (session, inp)
        return _sessions[kind]


def letterbox(image: np.ndarray, size: int = INPUT_SIZE, pad_value: int = PAD_VALUE) -> Tuple[np.ndarray, Dict[str, Any]]:
    """Lettebox centré en conservant le ratio. Retourne (canvas BGR, méta)."""
    h, w = image.shape[:2]
    if h <= 0 or w <= 0:
        raise ValueError("image vide")
    scale = min(size / w, size / h)
    nw, nh = int(round(w * scale)), int(round(h * scale))
    nw, nh = max(1, min(size, nw)), max(1, min(size, nh))
    resized = cv.resize(image, (nw, nh), interpolation=cv.INTER_LINEAR)
    px, py = (size - nw) // 2, (size - nh) // 2
    canvas = np.full((size, size, 3), pad_value, np.uint8)
    canvas[py:py + nh, px:px + nw] = resized
    meta = {"scale": scale, "px": px, "py": py, "nw": nw, "nh": nh, "w": w, "h": h, "size": size}
    return canvas, meta


def _scores(row: np.ndarray, n: int) -> np.ndarray:
    return row[4:4 + n]


def decode(kind: str, outputs: Sequence[np.ndarray], meta: Dict[str, Any]) -> List[Dict[str, Any]]:
    """Décode la sortie brute ONNX en instances à la taille d'origine."""
    if kind not in ("seg", "pose"):
        raise ValueError("kind doit être seg ou pose")
    seg = kind == "seg"
    n = 3 if seg else 2
    expected = 39 if seg else 27
    if len(outputs) < (2 if seg else 1):
        raise ValueError(f"{kind} : sorties ONNX incompatibles")
    if not all(np.isfinite(np.asarray(o, dtype=np.float32)).all() for o in outputs[:2 if seg else 1]):
        raise ValueError("Sortie non finie")
    raw = np.asarray(outputs[0], dtype=np.float32)
    if raw.ndim != 3 or raw.shape[0] != 1:
        raise ValueError(f"{kind} : tenseur principal inattendu {raw.shape}")
    channels = raw.shape[1]
    if channels != expected:
        raise ValueError(f"{kind} : {channels} canaux, {expected} attendus")
    y = raw[0].T
    scores_all = y[:, 4:4 + n]
    keep_rows = scores_all.max(1) > CONF_THRESHOLD
    y = y[keep_rows]
    if not len(y):
        return []
    scale = float(meta["scale"])
    px, py = float(meta["px"]), float(meta["py"])
    w, h = int(meta["w"]), int(meta["h"])
    boxes_model = y[:, :4].copy()
    # cx,cy,w,h -> x1,y1,w,h pour NMSBoxes, en coordonnées modèle.
    nms_boxes = np.c_[boxes_model[:, 0] - boxes_model[:, 2] / 2,
                      boxes_model[:, 1] - boxes_model[:, 3] / 2,
                      boxes_model[:, 2], boxes_model[:, 3]]
    row_scores = scores_all.max(1)[keep_rows]
    ids = cv.dnn.NMSBoxes(nms_boxes.tolist(), row_scores.astype(float).tolist(),
                          CONF_THRESHOLD, NMS_THRESHOLD)
    ids = np.asarray(ids).reshape(-1)[:MAX_INSTANCES]
    proto = None
    if seg:
        proto = np.asarray(outputs[1], dtype=np.float32)[0]
        if proto.ndim != 3 or proto.shape[0] != 32:
            raise ValueError(f"seg : prototypes inattendus {proto.shape}")
    parts: List[Dict[str, Any]] = []
    for k in ids:
        row = y[int(k)]
        x1 = (nms_boxes[int(k), 0] - px) / scale
        y1 = (nms_boxes[int(k), 1] - py) / scale
        bw = nms_boxes[int(k), 2] / scale
        bh = nms_boxes[int(k), 3] / scale
        l = int(np.clip(np.floor(x1), 0, w - 1))
        u = int(np.clip(np.floor(y1), 0, h - 1))
        a = int(np.clip(np.ceil(x1 + bw), 0, w))
        d = int(np.clip(np.ceil(y1 + bh), 0, h))
        if a <= l or d <= u:
            continue
        cls_scores = _scores(row, n)
        cls = int(cls_scores.argmax())
        part: Dict[str, Any] = {
            "cls": cls,
            "conf": float(cls_scores[cls]),
            "box": [l, u, a, d],
        }
        if seg:
            logits = np.einsum("i,ijk->jk", row[7:7 + 32], proto)
            logits = cv.resize(logits, (INPUT_SIZE, INPUT_SIZE), interpolation=cv.INTER_LINEAR)
            logits = logits[int(meta["py"]):int(meta["py"]) + int(meta["nh"]),
                            int(meta["px"]):int(meta["px"]) + int(meta["nw"])]
            logits = cv.resize(logits, (w, h), interpolation=cv.INTER_LINEAR)
            mask = np.zeros((h, w), np.uint8)
            mask[u:d, l:a] = (logits[u:d, l:a] > 0).astype(np.uint8)
            part["mask"] = mask
        else:
            kp = row[6:].reshape(7, 3).copy()
            kp[:, 0] = (kp[:, 0] - px) / scale
            kp[:, 1] = (kp[:, 1] - py) / scale
            part["kp"] = kp
        parts.append(part)
    return parts


def predict(kind: str, image: np.ndarray) -> List[Dict[str, Any]]:
    """Inférence d'un modèle sur une image BGR (format OpenCV)."""
    canvas, meta = letterbox(image)
    session, inp = _session(kind)
    blob = cv.dnn.blobFromImage(canvas, 1.0 / 255.0, swapRB=True)
    with _lock:
        outputs = session.run(None, {inp.name: blob})
    return decode(kind, outputs, meta)


def inspect(image: np.ndarray, with_pose: bool = True):
    """Retourne (image annotée, instances SEG, instances POSE)."""
    seg = predict("seg", image)
    pose = predict("pose", image) if with_pose else []
    vis = image.copy()
    for m in seg:
        mask = m.get("mask")
        if mask is not None:
            sel = mask > 0
            if sel.any():
                vis[sel] = (vis[sel] * 0.55 + np.array([200, 210, 30], np.float32) * 0.45).astype(np.uint8)
        x, y, _, _ = m["box"]
        cv.putText(vis, "%s %.0f%%" % (CLASS_NAMES[m["cls"] % len(CLASS_NAMES)], m["conf"] * 100),
                   (x, max(18, y - 8)), 0, 0.53, (80, 255, 245), 2, cv.LINE_AA)
    for k, p in enumerate(pose):
        x, y, _, b = p["box"]
        cv.putText(vis, "%s %.0f%%" % (ROLE_NAMES[p["cls"] % len(ROLE_NAMES)], 100 * p["conf"]),
                   (x, min(vis.shape[0] - 10, b + 22)), 0, 0.6, (240, 240, 255), 2, cv.LINE_AA)
        colors = [(0, 0, 255), (0, 255, 0), (0, 145, 255), (255, 100, 20),
                  (255, 0, 200), (0, 255, 255), (255, 255, 255)]
        for (u, v, conf), col in zip(p["kp"], colors):
            cv.circle(vis, (int(round(u)), int(round(v))), 5, col,
                      -1 if conf >= 0.5 else 1, cv.LINE_AA)
    return vis, seg, pose


def overlap(a: Sequence[int], b: Sequence[int]) -> float:
    x, y, r, s = a
    l, u, h, k = b
    t = max(0, min(r, h) - max(x, l)) * max(0, min(s, k) - max(y, u))
    return t / max(1, (r - x) * (s - y) + (h - l) * (k - u) - t)


def pairing(seg: List[Dict[str, Any]], pose: List[Dict[str, Any]]) -> List[Dict[str, Any]]:
    """Associe les 2 rôles POSE aux 2 masques SEG (T01/T02)."""
    if len(seg) != 2 or sorted(p["cls"] for p in pose) != [0, 1]:
        raise ValueError(f'{len(seg)} masques, rôles POSE {[p["cls"] for p in pose]} (attendus 0 et 1)')
    pose_sorted = sorted(pose, key=lambda p: p["cls"])
    trials = []
    for order in [(0, 1), (1, 0)]:
        score = sum(overlap(seg[k]["box"], p["box"]) for k, p in zip(order, pose_sorted))
        trials.append((score, order))
    trials.sort()
    if trials[1][0] - trials[0][0] < 0.15:
        raise ValueError("association ambiguë")
    result = []
    for k, p in zip(trials[1][1], pose_sorted):
        s = seg[k]
        if overlap(s["box"], p["box"]) < 0.45:
            raise ValueError("désaccord SEG / POSE")
        result.append(dict(s=s, kp=p["kp"], role=p["cls"], roleconf=p["conf"], cls=s["cls"]))
    return result


def features(seg: List[Dict[str, Any]], pose: List[Dict[str, Any]], cls: int) -> np.ndarray:
    """Retourne les 2x7 repères (x,y) validés dans la classe demandée."""
    parts = pairing(seg, pose)
    for p in parts:
        if p["cls"] != cls:
            raise ValueError("Classe incohérente")
        if min(p["s"]["conf"], p["roleconf"]) < 0.55:
            raise ValueError("Confiance faible")
        z = p["kp"]
        if np.min(z[:, 2]) < 0.5:
            raise ValueError("Repère incertain")
        mask = p["s"]["mask"]
        if mask.sum() < 300:
            raise ValueError("Masque trop petit")
        h, w = mask.shape[:2]
        x, y = np.rint(z[:, :2]).astype(int).T
        if min(x) < 0 or min(y) < 0 or max(x) >= w or max(y) >= h:
            raise ValueError("Hors champ")
        if not cv.dilate(mask, np.ones((31, 31), np.uint8))[y, x].all():
            raise ValueError("Repères hors masque")
    return np.array([p["kp"][:, :2] for p in parts])
