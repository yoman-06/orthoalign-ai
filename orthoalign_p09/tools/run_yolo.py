#!/usr/bin/env python3
"""tools/run_yolo.py — M3 : inférence du modèle SEG hybride 768 -> runs/<id>/observations.json (source=MODEL).

Poids attendus : weights/model.onnx (OrthoAlign Hybrid SEG, onnxruntime, NMS externe).
L'ancien best.pt n'est plus distribué ; le .pt reste accepté pour compatibilité
(Ultralytics) et weights/model.engine pour le moteur Jetson. Si aucun poids n'est
présent : code 3 (essai réel EN ATTENTE), rien n'est inventé.

Points examinés (à confirmer sur le VRAI modèle avec `inspect` ; les formats ci-dessous sont des hypothèses codées,
pas des constats) :
  * NMS intégrée (end2end, un-à-un) : sortie [N, 6+nm] = x1,y1,x2,y2,score,classe,coeffs... + proto [nm,ph,pw] ;
  * sortie brute : [4+nc+nm, A] = cx,cy,w,h,scores classes,coeffs... -> NMS numpy ici (IoU 0.7, par classe) ;
  * prototype des masques : sigmoid(coeffs @ proto) à (ph,pw), mis à l'échelle 768, recadré à la boîte ;
  * letterbox : redimensionnement conservant le ratio, remplissage 114 centré ; le padding est INVERSÉ avant toute
    projection (boîtes ET masques) — jamais de projection directe des coordonnées 768.
Parité : `parity()` compare la chaîne complète à des masques connus d'une paire.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import sys
from pathlib import Path
from typing import Callable, Dict, List, Optional, Sequence, Tuple

import numpy as np
import yaml
from PIL import Image

ROOT_DEFAULT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT_DEFAULT))

INPUT_SIZE = 768
PAD_VALUE = 114
EXIT_OK, EXIT_PENDING = 0, 3


class ModelUnavailable(Exception):
    pass


# ----------------------------------------------------------------------------------- letterbox
def letterbox(img: np.ndarray, size: int = INPUT_SIZE, pad_value: int = PAD_VALUE):
    """img (H,W,3) uint8 -> (canvas size x size, scale, (pad_x, pad_y)) ; remplissage centré (arrondi bas)."""
    h, w = img.shape[:2]
    s = min(size / h, size / w)
    nw, nh = int(round(w * s)), int(round(h * s))
    resized = np.asarray(Image.fromarray(img).resize((nw, nh), Image.BILINEAR))
    px, py = (size - nw) // 2, (size - nh) // 2
    canvas = np.full((size, size, 3), pad_value, np.uint8)
    canvas[py:py + nh, px:px + nw] = resized
    return canvas, s, (px, py), (nw, nh)


def unletterbox_box(xyxy, scale, pad, orig_wh):
    x0, y0, x1, y1 = (np.asarray(xyxy, float) - np.array([pad[0], pad[1], pad[0], pad[1]])) / scale
    W, H = orig_wh
    return [float(np.clip(x0, 0, W)), float(np.clip(y0, 0, H)), float(np.clip(x1, 0, W)), float(np.clip(y1, 0, H))]


def unletterbox_mask(mask_lb: np.ndarray, scale, pad, new_wh, orig_wh) -> np.ndarray:
    """Masque 768x768 (float 0..1) -> masque booléen à la taille d'origine : on RECADRE le padding puis on redimensionne."""
    px, py = pad
    nw, nh = new_wh
    crop = mask_lb[py:py + nh, px:px + nw].astype(np.float32)
    im = Image.fromarray(crop, mode="F").resize(tuple(orig_wh), Image.BILINEAR)
    return np.asarray(im) >= 0.5


# ---------------------------------------------------------------------------------- décodage
def _sigmoid(x):
    return 1.0 / (1.0 + np.exp(-np.clip(x, -50, 50)))


def _iou(a, b):
    ix0, iy0, ix1, iy1 = max(a[0], b[0]), max(a[1], b[1]), min(a[2], b[2]), min(a[3], b[3])
    inter = max(0, ix1 - ix0) * max(0, iy1 - iy0)
    u = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter
    return inter / u if u > 0 else 0.0


def nms(boxes, scores, classes, iou=0.7):
    order = np.argsort(-scores)
    keep = []
    for i in order:
        if all(classes[i] != classes[j] or _iou(boxes[i], boxes[j]) < iou for j in keep):
            keep.append(int(i))
    return keep


def detect_format(det: np.ndarray, proto: np.ndarray, nc: int) -> str:
    nm = proto.shape[-3]
    d = det[0] if det.ndim == 3 else det
    if d.shape[-1] == 6 + nm:
        return "end2end"
    if d.shape[0] == 4 + nc + nm:
        return "raw"
    if d.shape[-1] == 4 + nc + nm:
        return "raw_T"
    raise ValueError(f"format de sortie inconnu : det{det.shape} proto{proto.shape} nc={nc}")


def decode_seg(det, proto, orig_wh, scale, pad, new_wh, nc=3, conf=0.25, size=INPUT_SIZE, nms_iou=0.7) -> List[Dict]:
    """Décode une sortie seg en instances à la TAILLE D'ORIGINE : {class_id, score, bbox_xyxy_px, mask(bool)}."""
    det = np.asarray(det, np.float32)
    proto = np.asarray(proto, np.float32)
    proto = proto[0] if proto.ndim == 4 else proto
    nm, ph, pw = proto.shape
    fmt = detect_format(det, proto[None], nc)
    d = det[0] if det.ndim == 3 else det
    if fmt == "end2end":
        boxes, sc, cl, co = d[:, :4], d[:, 4], d[:, 5].astype(int), d[:, 6:]
    else:
        d = d.T if fmt == "raw" else d            # -> [A, 4+nc+nm]
        xywh, cls_sc, co = d[:, :4], d[:, 4:4 + nc], d[:, 4 + nc:]
        boxes = np.c_[xywh[:, 0] - xywh[:, 2] / 2, xywh[:, 1] - xywh[:, 3] / 2, xywh[:, 0] + xywh[:, 2] / 2, xywh[:, 1] + xywh[:, 3] / 2]
        cl, sc = cls_sc.argmax(1), cls_sc.max(1)
        k = sc >= conf
        boxes, sc, cl, co = boxes[k], sc[k], cl[k], co[k]
        keep = nms(boxes, sc, cl, nms_iou)
        boxes, sc, cl, co = boxes[keep], sc[keep], cl[keep], co[keep]
    out = []
    for b, s, c, cf in zip(boxes, sc, cl, co):
        if s < conf:
            continue
        m = _sigmoid(cf @ proto.reshape(nm, -1)).reshape(ph, pw)
        m = np.asarray(Image.fromarray(m.astype(np.float32), mode="F").resize((size, size), Image.BILINEAR))
        x0, y0, x1, y1 = (int(max(0, np.floor(b[0]))), int(max(0, np.floor(b[1]))),
                          int(min(size, np.ceil(b[2]))), int(min(size, np.ceil(b[3]))))
        crop = np.zeros_like(m)
        crop[y0:y1, x0:x1] = m[y0:y1, x0:x1]                    # recadrage à la boîte (comme Ultralytics)
        mask = unletterbox_mask(crop, scale, pad, new_wh, orig_wh)
        out.append({"class_id": int(c), "score": float(s), "bbox_xyxy_px": unletterbox_box(b, scale, pad, orig_wh),
                    "mask": mask})
    return sorted(out, key=lambda i: -i["score"])


# ---------------------------------------------------------------------------------- détecteurs
class DetectorBase:
    """Interface : __call__(canvas_uint8_HxWx3) -> (det, proto). Une implémentation Jetson/TensorRT s'y branche."""
    model_id = "unset"
    nc = 3

    def __call__(self, canvas):
        raise NotImplementedError


class OnnxDetector(DetectorBase):
    def __init__(self, path: Path, nc: int = 3):
        import onnxruntime as ort
        self.sess = ort.InferenceSession(str(path), providers=["CPUExecutionProvider"])
        self.nc = nc
        self.model_id = f"onnx:{hashlib.sha256(path.read_bytes()).hexdigest()[:12]}"
        self.inp = self.sess.get_inputs()[0]

    def inspect(self) -> Dict:
        return {"inputs": [(i.name, i.shape, i.type) for i in self.sess.get_inputs()],
                "outputs": [(o.name, o.shape, o.type) for o in self.sess.get_outputs()]}

    def __call__(self, canvas):
        x = canvas.astype(np.float32).transpose(2, 0, 1)[None] / 255.0           # RGB, [0,1], NCHW (à vérifier)
        outs = self.sess.run(None, {self.inp.name: x})
        proto = next(o for o in outs if o.ndim == 4)
        det = next(o for o in outs if o.ndim in (2, 3))
        return det, proto


class UltralyticsDetector:
    """Utilise le post-traitement de l’export PyTorch ou TensorRT."""
    def __init__(self, path):
        from ultralytics import YOLO
        self.model = YOLO(str(path), task='segment')
        self.model_id = path.name + ':' + hashlib.sha256(path.read_bytes()).hexdigest()[:12]

    def inspect(self):
        return dict(model=self.model_id, names=self.model.names)

    def predict(self, img, conf):
        result = self.model.predict(np.ascontiguousarray(img[:, :, ::-1]), imgsz=768, conf=conf,
                                    retina_masks=True, verbose=False)[0]
        names = [str(result.names[i]).lower() for i in range(len(result.names))]
        if names != ['transversale', 'oblique_30', 'chevron']:
            raise ValueError(f'Dictionnaire inattendu : {names}')
        if result.masks is None:
            return []
        masks = result.masks.data.cpu().numpy()
        if masks.shape[1:] != img.shape[:2] or len(masks)!=len(result.boxes):
            raise ValueError('Dimensions de masques incompatibles')
        return [dict(mask=m>0.5, class_id=int(b.cls.item()), score=float(b.conf.item()),
                     bbox_xyxy_px=b.xyxy[0].cpu().tolist()) for b,m in zip(result.boxes,masks)]


def load_detector(root: Path) -> DetectorBase:
    w = root / "weights"
    paths = [w/name for name in ("model.onnx","best.pt","model.engine") if (w/name).is_file()]
    if len(paths)>1:
        raise ModelUnavailable("Un seul modèle actif à la fois dans weights/")
    if paths:
        if paths[0].suffix == ".onnx":
            return OnnxDetector(paths[0])
        return UltralyticsDetector(paths[0])
    raise ModelUnavailable("aucun poids : weights/best.pt, weights/model.onnx ou moteur Jetson requis")


def infer_image(det_fn: DetectorBase, img: np.ndarray, conf=0.25) -> List[Dict]:
    if isinstance(det_fn, UltralyticsDetector):
        return det_fn.predict(img, conf)
    canvas, s, pad, new_wh = letterbox(img)
    det, proto = det_fn(canvas)
    return decode_seg(det, proto, (img.shape[1], img.shape[0]), s, pad, new_wh, nc=getattr(det_fn, "nc", 3), conf=conf)


# -------------------------------------------------------------------------------------- parité
def parity(det_fn, img: np.ndarray, gt_masks: Sequence[np.ndarray], min_iou=0.9) -> Dict:
    """Parité sur une paire connue : chaque masque connu doit avoir une instance détectée d'IoU >= min_iou."""
    insts = infer_image(det_fn, img)
    res = []
    for g in gt_masks:
        best = max((float(np.logical_and(i["mask"], g).sum() / max(np.logical_or(i["mask"], g).sum(), 1)) for i in insts), default=0.0)
        res.append(best)
    return {"best_iou_per_gt_mask": res, "n_detected": len(insts), "ok": bool(res and min(res) >= min_iou)}


# ------------------------------------------------------------------------------------ pipeline
def run_pair(root: Path, run_rel: str, det_fn: DetectorBase, conf=0.25, out_name="observations.json") -> Dict:
    root = Path(root)
    d = root / run_rel
    pair = json.loads((d / "pair.json").read_text())
    if (d/out_name).exists():
        raise FileExistsError(d/out_name)
    obs = {"schema_version": "1.0", "pair_id": pair["pair_id"], "calibration_id": pair["calibration_id"],
           "status": "MODEL_RUN", "source": "MODEL", "model_id": det_fn.model_id, "views": {}}
    for v in ("Top", "Side"):
        img = np.asarray(Image.open(root / pair["views"][v]["image"]).convert("RGB"))
        insts = infer_image(det_fn, img, conf)
        lst = []
        for k, i in enumerate(insts, 1):
            rel = f"{run_rel}/masques_yolo/{v.lower()}_inst{k}.png"
            (root / rel).parent.mkdir(parents=True, exist_ok=True)
            Image.fromarray(i["mask"].astype(np.uint8) * 255, "L").save(root / rel)
            lst.append({"class_id": i["class_id"], "score": round(i["score"], 5), "bbox_xyxy_px": i["bbox_xyxy_px"],
                        "mask_png": rel, "instance_id": k})
        obs["views"][v] = {"instances": lst}
    p = d / out_name
    if p.exists():
        raise FileExistsError(f"{p} existe : pas de réutilisation silencieuse")
    p.write_text(json.dumps(obs, indent=2, sort_keys=True, allow_nan=False) + "\n")
    return obs


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--root", default=str(ROOT_DEFAULT))
    ap.add_argument("--run", help="runs/<id> contenant pair.json")
    ap.add_argument("--inspect", action="store_true", help="affiche entrées/sorties du modèle (NMS intégrée ? proto ?)")
    ap.add_argument("--conf", type=float, default=0.25)
    a = ap.parse_args(argv)
    try:
        det = load_detector(Path(a.root))
        if a.inspect:
            print(json.dumps(det.inspect(), indent=2, default=str))
            return EXIT_OK
        run_pair(Path(a.root), a.run, det, a.conf)
    except ModelUnavailable as e:
        print(f"[run_yolo] POIDS ABSENTS: {e}\n[run_yolo] essai réel EN ATTENTE — aucune détection fabriquée.", file=sys.stderr)
        return EXIT_PENDING
    return EXIT_OK


if __name__ == "__main__":
    sys.exit(main())
