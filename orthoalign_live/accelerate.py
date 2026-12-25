"""Accélération GPU honnête de la segmentation OrthoAlign.

Ordre de sélection : TensorRT (si les bindings Python et ``trtexec`` sont
disponibles), puis OpenCV DNN CUDA, puis ONNX Runtime CPU. Le moteur réellement
utilisé est toujours celui annoncé dans ``status`` ; aucun basculement CPU
silencieux n'est présenté comme GPU. Le moteur TensorRT est construit
localement, mis en cache par modèle, version de TensorRT et machine, et jamais
versionné.
"""
from __future__ import annotations

import ctypes as C
import ctypes.util
import hashlib
import json
import math
import os
import platform
import shutil
import socket
import subprocess
import threading
import time
from pathlib import Path
from typing import Any, Callable, Dict, List, Optional, Sequence, Tuple

import numpy as np

from .hardware_lock import HardwareLease

try:
    import cv2 as cv
except Exception:  # pragma: no cover
    cv = None  # type: ignore[assignment]

ROOT = Path(__file__).resolve().parent.parent
MODEL_PATH = ROOT / "orthoalign_p09" / "weights" / "model.onnx"
ENGINE_DIR = ROOT / "engines"
INPUT_SIZE = 768
PAD_VALUE = 114
CONF_THRESHOLD = 0.30
NMS_THRESHOLD = 0.50
MAX_INSTANCES = 20
CLASS_NAMES = ("Transversale", "Oblique 30", "Chevron")


class InferenceError(RuntimeError):
    """Aucun moteur d'inférence exploitable."""


class Resizer:
    """Redimensionnement d'image : OpenCV CUDA, noyau natif, puis CPU."""

    def __init__(self) -> None:
        self.backend = "OpenCV CPU"
        self.cuda = False
        self.native = None
        self.error = ""
        self._lock = threading.Lock()
        self._probe()

    def _probe(self) -> None:
        if cv is None:
            self.error = "OpenCV absent"
            return
        if os.environ.get("ORTHO_DISABLE_CUDA", "0") in ("1", "true", "yes"):
            return
        try:
            if hasattr(cv, "cuda") and cv.cuda.getCudaEnabledDeviceCount() > 0 and hasattr(cv.cuda, "resize"):
                sample = np.random.default_rng(17).integers(0, 256, (120, 160, 3), dtype=np.uint8)
                gpu = cv.cuda_GpuMat()
                gpu.upload(sample)
                out = cv.cuda.resize(gpu, (89, 65)).download()
                if np.max(np.abs(out.astype(float) - cv.resize(sample, (89, 65)))) > 3:
                    raise RuntimeError("écart de redimensionnement CUDA")
                self.cuda = True
                self.backend = "OpenCV CUDA"
                return
        except Exception as exc:  # noqa: BLE001
            self.error = str(exc)[:160]
        for folder in (ENGINE_DIR, ROOT / "orthoalign_live" / "native"):
            so = folder / "resize.so"
            txt = folder / "resize.txt"
            if so.is_file():
                try:
                    native = C.CDLL(str(so))
                    self.native = native.oa_resize
                    self.backend = (txt.read_text(encoding="utf-8").strip()
                                    if txt.is_file() else "CUDA natif")
                    sample = np.random.default_rng(17).integers(0, 256, (120, 160, 3), dtype=np.uint8)
                    out = np.empty((65, 89, 3), dtype=np.uint8)
                    code = self.native(C.c_void_p(sample.ctypes.data), 160, 120,
                                       C.c_void_p(out.ctypes.data), 89, 65)
                    if code == 0 and np.max(np.abs(out.astype(float) - cv.resize(sample, (89, 65)))) <= 3:
                        return
                    self.native = None
                    self.backend = "OpenCV CPU"
                except Exception as exc:  # noqa: BLE001
                    self.error = str(exc)[:160]
                    self.native = None
                    self.backend = "OpenCV CPU"

    def resize(self, image: np.ndarray, size: Tuple[int, int],
               interpolation: int = 1) -> np.ndarray:
        width, height = int(size[0]), int(size[1])
        if self.cuda:
            try:
                gpu = cv.cuda_GpuMat()
                gpu.upload(np.ascontiguousarray(image))
                return cv.cuda.resize(gpu, (width, height), interpolation=interpolation).download()
            except Exception as exc:  # noqa: BLE001
                self.error = f"OpenCV CUDA indisponible : {exc}"[:160]
                self.cuda = False
                self.backend = "OpenCV CPU"
        if (self.native is not None and image.dtype == np.uint8 and image.ndim == 3
                and image.shape[2] == 3 and interpolation == 1 and not self._lock.locked()):
            with self._lock:
                try:
                    source = np.ascontiguousarray(image)
                    out = np.empty((height, width, 3), dtype=np.uint8)
                    code = self.native(C.c_void_p(source.ctypes.data), source.shape[1], source.shape[0],
                                       C.c_void_p(out.ctypes.data), width, height)
                    if code == 0:
                        return out
                    self.error = f"échec du noyau natif (code {code})"
                except Exception as exc:  # noqa: BLE001
                    self.error = str(exc)[:160]
                self.native = None
                self.backend = "OpenCV CPU"
        return cv.resize(image, (width, height), interpolation=interpolation)


def _cuda_check(lib: Any, code: int) -> None:
    if code:
        raise InferenceError(f"CUDA code {code}")


class TensorRTEngine:
    """Un moteur TensorRT local pour un modèle ONNX, avec cache sur disque."""

    def __init__(self, model: Path, expected_outputs: int = 2,
                 precision: Optional[str] = None) -> None:
        import tensorrt as trt
        self.trt = trt
        self.model = Path(model)
        self.expected_outputs = int(expected_outputs)
        self.precision = precision
        self.lib = C.CDLL(ctypes.util.find_library("cudart") or "libcudart.so")
        _cuda_check(self.lib, self.lib.cudaSetDevice(0))
        self.stream = C.c_void_p()
        self.logger = trt.Logger(trt.Logger.WARNING)
        trt.init_libnvinfer_plugins(self.logger, "")
        self.rt = trt.Runtime(self.logger)
        self.engine = self._load_or_build()
        if self.engine is None:
            raise InferenceError("moteur TensorRT introuvable ou invalide")
        self.context = self.engine.create_execution_context()
        names = [self.engine.get_tensor_name(i) for i in range(self.engine.num_io_tensors)]
        inputs = [name for name in names if self.engine.get_tensor_mode(name) == trt.TensorIOMode.INPUT]
        outputs = [name for name in names if self.engine.get_tensor_mode(name) == trt.TensorIOMode.OUTPUT]
        if len(inputs) != 1:
            raise InferenceError(f"TensorRT : une seule entrée attendue, reçu {inputs}")
        if len(outputs) != self.expected_outputs:
            raise InferenceError(f"TensorRT : {len(outputs)} sorties reçues, {self.expected_outputs} attendues")
        self.input = inputs[0]
        self.outputs = sorted(outputs, key=lambda name: 0 if name == "output0" else 1)
        if not self.context.set_input_shape(self.input, (1, 3, INPUT_SIZE, INPUT_SIZE)):
            raise InferenceError("TensorRT : entrée 1x3x768x768 incompatible")
        _cuda_check(self.lib, self.lib.cudaStreamCreate(C.byref(self.stream)))
        self.host: Dict[str, np.ndarray] = {}
        self.device: Dict[str, C.c_void_p] = {}
        dtype_map = {
            trt.float32: np.float32, trt.float16: np.float16,
            trt.int32: np.int32, trt.int8: np.int8, trt.bool: np.bool_,
        }
        for name in [self.input, *self.outputs]:
            shape = tuple(self.context.get_tensor_shape(name))
            if any(int(dim) <= 0 for dim in shape):
                raise InferenceError(f"TensorRT : forme dynamique non résolue pour {name} : {shape}")
            dtype = self.engine.get_tensor_dtype(name)
            if dtype not in dtype_map:
                raise InferenceError(f"TensorRT : type non géré pour {name} : {dtype}")
            array = np.empty(shape, dtype=dtype_map[dtype])
            self.host[name] = array
            pointer = C.c_void_p()
            _cuda_check(self.lib, self.lib.cudaMalloc(C.byref(pointer), C.c_size_t(array.nbytes)))
            self.device[name] = pointer
            if not self.context.set_tensor_address(name, pointer.value):
                raise InferenceError(f"TensorRT : adresse tensor invalide pour {name}")

    def _cache_key(self) -> str:
        digest = hashlib.sha256(self.model.read_bytes()).hexdigest()
        text = "|".join((digest, self.trt.__version__, platform.node(),
                         platform.machine(), os.environ.get("ORTHO_TRT_CACHE_TAG", "")))
        return hashlib.sha256(text.encode()).hexdigest()[:20]

    def _load_or_build(self) -> Any:
        import tensorrt as trt
        cmd_exe = shutil.which("trtexec") or "/usr/src/tensorrt/bin/trtexec"
        if not Path(cmd_exe).is_file():
            raise InferenceError("trtexec introuvable")
        cache = ENGINE_DIR
        cache.mkdir(parents=True, exist_ok=True)
        key = self._cache_key()
        major = int(self.trt.__version__.split(".")[0])
        wanted = self.precision
        if wanted is None:
            wanted = "fp16" if (major < 11 and os.environ.get("ORTHO_TRT_FP16", "1") != "0") else "onnx"
        choices = [wanted] + ([choice for choice in ("fp16", "onnx") if choice != wanted] if major < 11 else [])
        for label in choices:
            output = cache / f"{key}-{label}.engine"
            if output.is_file():
                try:
                    engine = self.rt.deserialize_cuda_engine(output.read_bytes())
                    if engine is not None:
                        self.precision = label
                        return engine
                except Exception:
                    pass
                output.unlink(missing_ok=True)
            temporary = output.with_suffix(".partial")
            command = [str(cmd_exe), "--onnx=" + str(self.model),
                       "--saveEngine=" + str(temporary), "--skipInference",
                       "--memPoolSize=workspace:768"]
            if label == "fp16":
                command.append("--fp16")
            try:
                with (cache / "gpu-build.log").open("a", encoding="utf-8") as log:
                    log.write("\n" + " ".join(command) + "\n")
                    result = subprocess.run(command, stdout=log, stderr=subprocess.STDOUT,
                                            timeout=1800, check=False)
                if result.returncode == 0 and temporary.is_file():
                    engine = self.rt.deserialize_cuda_engine(temporary.read_bytes())
                    if engine is not None:
                        os.replace(temporary, output)
                        self.precision = label
                        return engine
            except Exception:
                pass
            temporary.unlink(missing_ok=True)
        raise InferenceError("construction TensorRT impossible, voir engines/gpu-build.log")

    def run(self, blob: np.ndarray) -> List[np.ndarray]:
        _cuda_check(self.lib, self.lib.cudaSetDevice(0))
        array = np.ascontiguousarray(blob, dtype=np.float32)
        if array.shape != self.host[self.input].shape:
            raise InferenceError(f"TensorRT : entrée {array.shape} au lieu de {self.host[self.input].shape}")
        _cuda_check(self.lib, self.lib.cudaMemcpy(
            self.device[self.input], C.c_void_p(array.ctypes.data),
            C.c_size_t(array.nbytes), 1))
        if not self.context.execute_async_v3(self.stream.value):
            raise InferenceError("TensorRT : execute_async_v3 a échoué")
        _cuda_check(self.lib, self.lib.cudaStreamSynchronize(self.stream))
        for name in self.outputs:
            target = self.host[name]
            _cuda_check(self.lib, self.lib.cudaMemcpy(
                C.c_void_p(target.ctypes.data), self.device[name],
                C.c_size_t(target.nbytes), 2))
        return [np.asarray(self.host[name], dtype=np.float32) for name in self.outputs]

    def close(self) -> None:
        for pointer in self.device.values():
            try:
                self.lib.cudaFree(pointer)
            except Exception:
                pass
        if getattr(self, "stream", None):
            try:
                self.lib.cudaStreamDestroy(self.stream)
            except Exception:
                pass
        self.device.clear()

    def __del__(self) -> None:  # pragma: no cover
        self.close()


class OpenCvDnnEngine:
    """Repli GPU lorsque TensorRT n'a pas de bindings Python."""

    def __init__(self, model: Path, outputs: Sequence[str] = ("output0", "output1")) -> None:
        if cv is None:
            raise InferenceError("OpenCV absent")
        self.model = str(model)
        self.outputs = tuple(outputs)
        self.net = cv.dnn.readNetFromONNX(self.model)
        targets = cv.dnn.getAvailableTargets(cv.dnn.DNN_BACKEND_CUDA) if hasattr(cv.dnn, "getAvailableTargets") else []
        if cv.dnn.DNN_TARGET_CUDA_FP16 not in targets:
            raise InferenceError("OpenCV DNN CUDA indisponible")
        self.net.setPreferableBackend(cv.dnn.DNN_BACKEND_CUDA)
        self.net.setPreferableTarget(cv.dnn.DNN_TARGET_CUDA_FP16)

    def run(self, blob: np.ndarray) -> List[np.ndarray]:
        self.net.setInput(blob)
        outputs = self.net.forward(list(self.outputs))
        if not isinstance(outputs, (list, tuple)):
            outputs = [outputs]
        return [np.asarray(item, dtype=np.float32) for item in outputs]


class OrtEngine:
    """Repli CPU explicite du modèle ONNX existant."""

    def __init__(self, model: Path) -> None:
        import onnxruntime as ort
        ort.disable_telemetry_events()
        options = ort.SessionOptions()
        options.intra_op_num_threads = max(1, int(os.environ.get("ORTHO_ORT_THREADS", "2")))
        options.enable_cpu_mem_arena = False
        self.session = ort.InferenceSession(str(model), options, providers=["CPUExecutionProvider"])
        self.input = self.session.get_inputs()[0].name

    def run(self, blob: np.ndarray) -> List[np.ndarray]:
        outputs = self.session.run(None, {self.input: blob})
        return [np.asarray(item, dtype=np.float32) for item in outputs]


class SegmentationRuntime:
    """Charge une seule instance du modèle SEG et expose le moteur réel."""

    def __init__(self, model_path: Optional[Path | str] = None,
                 *, resizer: Optional[Resizer] = None) -> None:
        self.model_path = Path(model_path) if model_path else MODEL_PATH
        self.resizer = resizer or Resizer()
        self._lock = threading.RLock()
        self._loaded = False
        self._loading = False
        self._load_error = ""
        self._engine: Any = None
        self._backend = "non chargé"
        self._device = "aucun"
        self._precision = ""
        self._last_ms: Optional[float] = None
        self._load_ms: Optional[float] = None
        self._tensorrt_version = ""
        self._ort_version = ""
        self._warmup_ms: Optional[float] = None
        self._backend_errors: List[str] = []
        self._gpu_available = False
        self._locked = False

    def _init_status(self) -> Dict[str, Any]:
        return {
            "model": str(self.model_path),
            "model_exists": self.model_path.is_file(),
            "ready": bool(self._loaded),
            "loading": bool(self._loading),
            "error": self._load_error,
            "backend": self._backend,
            "device": self._device,
            "engine": self._backend,
            "precision": self._precision,
            "last_inference_ms": self._last_ms,
            "load_ms": self._load_ms,
            "warmup_ms": self._warmup_ms,
            "tensorrt_python": bool(self._tensorrt_version),
            "tensorrt_version": self._tensorrt_version,
            "onnxruntime_version": self._ort_version,
            "resize_backend": self.resizer.backend,
            "gpu_available": self._gpu_available,
            "gpu_active": self._device == "GPU",
            "backend_errors": list(self._backend_errors),
            "honest": True,
        }

    def status(self) -> Dict[str, Any]:
        with self._lock:
            return self._init_status()

    @property
    def ready(self) -> bool:
        return bool(self._loaded)

    @property
    def backend(self) -> str:
        return self._backend

    def preload(self, *, warmup: bool = False) -> Dict[str, Any]:
        with self._lock:
            if self._loaded:
                return self._init_status()
            if self._loading:
                return self._init_status()
            self._loading = True
            self._load_error = ""
        try:
            if not self.model_path.is_file():
                raise InferenceError(f"modèle absent : {self.model_path}")
            if self.resizer.backend != "OpenCV CPU" or self.resizer.cuda or self.resizer.native:
                self._gpu_available = True
            if cv is not None and hasattr(cv, "cuda"):
                try:
                    self._gpu_available = self._gpu_available or cv.cuda.getCudaEnabledDeviceCount() > 0
                except Exception:
                    pass
            self._backend_errors = []
            requested = os.environ.get("ORTHO_INFER_BACKEND", "auto").strip().lower()
            start = time.monotonic()
            engine, backend, device, precision = None, "", "", ""
            if requested in ("auto", "trt", "tensorrt"):
                try:
                    import tensorrt as trt
                    self._tensorrt_version = str(trt.__version__)
                    engine = TensorRTEngine(self.model_path, expected_outputs=2)
                    backend = f"TensorRT GPU · {engine.precision.upper()}"
                    device, precision = "GPU", engine.precision
                except Exception as exc:  # noqa: BLE001
                    message = f"TensorRT indisponible : {exc}"
                    self._backend_errors.append(message)
                    engine = None
            if engine is None and requested in ("auto", "trt", "tensorrt", "opencv"):
                try:
                    engine = OpenCvDnnEngine(self.model_path)
                    backend, device, precision = "OpenCV DNN CUDA", "GPU", "FP16"
                except Exception as exc:  # noqa: BLE001
                    self._backend_errors.append(f"OpenCV DNN CUDA indisponible : {exc}")
                    engine = None
            if engine is None:
                engine = OrtEngine(self.model_path)
                try:
                    import onnxruntime as ort
                    self._ort_version = str(ort.__version__)
                except Exception:
                    pass
                backend, device, precision = "ONNX Runtime CPU", "CPU", "FP32"
            self._engine = engine
            self._backend = backend
            self._device = device
            self._precision = precision
            self._loaded = True
            self._load_ms = round((time.monotonic() - start) * 1000.0, 1)
            if warmup:
                self._warmup_locked()
        except Exception as exc:  # noqa: BLE001
            self._load_error = str(exc)
            self._loaded = False
            self._backend = "indisponible"
            self._device = "aucun"
            self._backend_errors.append(str(exc))
        finally:
            self._loading = False
        return self._init_status()

    def _warmup_locked(self) -> None:
        if not self._loaded:
            return
        blank = np.full((540, 960, 3), 114, dtype=np.uint8)
        start = time.monotonic()
        try:
            self._infer_locked(blank)
            self._warmup_ms = round((time.monotonic() - start) * 1000.0, 1)
        except Exception as exc:  # noqa: BLE001
            self._warmup_ms = None
            self._backend_errors.append(f"préchauffage : {exc}")
            raise

    def _letterbox(self, image: np.ndarray) -> Tuple[np.ndarray, Dict[str, Any]]:
        height, width = image.shape[:2]
        if height <= 0 or width <= 0:
            raise InferenceError("image vide")
        scale = min(INPUT_SIZE / width, INPUT_SIZE / height)
        nw, nh = max(1, int(round(width * scale))), max(1, int(round(height * scale)))
        h, w = image.shape[:2]
        resized = self.resizer.resize(image, (nw, nh))
        px, py = (INPUT_SIZE - nw) // 2, (INPUT_SIZE - nh) // 2
        canvas = np.full((INPUT_SIZE, INPUT_SIZE, 3), PAD_VALUE, dtype=np.uint8)
        canvas[py:py + nh, px:px + nw] = resized
        return canvas, {"scale": scale, "px": px, "py": py, "nw": nw, "nh": nh,
                        "w": w, "h": h, "size": INPUT_SIZE}

    def _infer_locked(self, image: np.ndarray) -> List[np.ndarray]:
        if not self._loaded:
            raise InferenceError(self._load_error or "modèle non chargé")
        canvas, meta = self._letterbox(image)
        blob = cv.dnn.blobFromImage(canvas, 1.0 / 255.0, swapRB=True)
        start = time.monotonic()
        try:
            outputs = self._engine.run(blob)
        except Exception as exc:  # noqa: BLE001
            self._backend_errors.append(f"{self._backend} : {exc}")
            if self._device == "GPU":
                self._engine = OrtEngine(self.model_path)
                self._backend = "ONNX Runtime CPU (repli après erreur GPU)"
                self._backend_errors.append(f"repli CPU explicite : {exc}")
                self._device, self._precision = "CPU", "FP32"
                self._wall_backend_changed()
                outputs = self._engine.run(blob)
            else:
                raise
        self._last_ms = round((time.monotonic() - start) * 1000.0, 1)
        self._last_meta = meta
        return outputs

    def _wall_backend_changed(self) -> None:
        # Le statut est relu à chaque requête : aucun drapeau "GPU actif" n'est conservé.
        self._warmup_ms = None

    def infer(self, image: np.ndarray) -> List[np.ndarray]:
        with self._lock:
            return self._infer_locked(image)

    def predict(self, image: np.ndarray) -> List[Dict[str, Any]]:
        """Inférence SEG et décodage vers des masques à la taille d'origine."""
        with self._lock:
            outputs = self._infer_locked(image)
            meta = self._last_meta
            return decode_seg(outputs, meta, self.resizer)

    def close(self) -> None:
        with self._lock:
            engine = self._engine
            self._engine = None
            self._loaded = False
            if engine is not None and hasattr(engine, "close"):
                engine.close()


def decode_seg(outputs: Sequence[np.ndarray], meta: Dict[str, Any],
                resizer: Optional[Resizer] = None) -> List[Dict[str, Any]]:
    """Décode les sorties SEG 39/32 en instances locales (NMS externe)."""
    if len(outputs) < 2:
        raise InferenceError("SEG : sorties ONNX incompatibles")
    raw_output = np.asarray(outputs[0], dtype=np.float32)
    proto_output = np.asarray(outputs[1], dtype=np.float32)
    if not np.isfinite(raw_output[:1]).all() or not np.isfinite(proto_output[:1]).all():
        raise InferenceError("SEG : sortie non finie")
    if raw_output.ndim != 3 or raw_output.shape[0] != 1 or raw_output.shape[1] != 39:
        raise InferenceError(f"SEG : tenseur principal inattendu {raw_output.shape}")
    if proto_output.ndim != 4 or proto_output.shape[0] != 1 or proto_output.shape[1] != 32:
        raise InferenceError(f"SEG : prototypes inattendus {proto_output.shape}")
    y_all = raw_output[0].T
    scores_all = y_all[:, 4:7]
    keep = scores_all.max(1) > CONF_THRESHOLD
    y = y_all[keep]
    if not len(y):
        return []
    boxes_model = y[:, :4].copy()
    nms_boxes = np.c_[boxes_model[:, 0] - boxes_model[:, 2] / 2,
                      boxes_model[:, 1] - boxes_model[:, 3] / 2,
                      boxes_model[:, 2], boxes_model[:, 3]]
    row_scores = scores_all.max(1)[keep].astype(float)
    ids = cv.dnn.NMSBoxes(nms_boxes.tolist(), row_scores.tolist(), CONF_THRESHOLD, NMS_THRESHOLD)
    ids = np.asarray(ids).reshape(-1)[:MAX_INSTANCES]
    scale = float(meta["scale"])
    px, py = float(meta["px"]), float(meta["py"])
    w, h = int(meta["w"]), int(meta["h"])
    resize = resizer.resize if resizer is not None else None
    proto = proto_output[0]
    parts: List[Dict[str, Any]] = []
    for k in ids:
        row = y[int(k)]
        x1 = (nms_boxes[int(k), 0] - px) / scale
        y1 = (nms_boxes[int(k), 1] - py) / scale
        bw = nms_boxes[int(k), 2] / scale
        bh = nms_boxes[int(k), 3] / scale
        left = int(np.clip(np.floor(x1), 0, w - 1))
        top = int(np.clip(np.floor(y1), 0, h - 1))
        right = int(np.clip(np.ceil(x1 + bw), 0, w))
        bottom = int(np.clip(np.ceil(y1 + bh), 0, h))
        if right <= left or bottom <= top:
            continue
        cls_scores = row[4:7]
        cls = int(cls_scores.argmax())
        logits = np.einsum("i,ijk->jk", row[7:39], proto)
        if resize is not None:
            logits = resize(logits, (INPUT_SIZE, INPUT_SIZE))
            logits = logits[int(py):int(py) + int(meta["nh"]),
                            int(px):int(px) + int(meta["nw"])]
            logits = resize(logits, (w, h))
        else:
            logits = cv.resize(logits, (INPUT_SIZE, INPUT_SIZE), interpolation=cv.INTER_LINEAR)
            logits = logits[int(py):int(py) + int(meta["nh"]),
                            int(px):int(px) + int(meta["nw"])]
            logits = cv.resize(logits, (w, h), interpolation=cv.INTER_LINEAR)
        mask = np.zeros((h, w), dtype=np.uint8)
        mask[top:bottom, left:right] = (logits[top:bottom, left:right] > 0).astype(np.uint8)
        parts.append({"cls": cls, "conf": float(cls_scores[cls]),
                      "box": [left, top, right, bottom], "mask": mask})
    return parts


_GLOBAL_RUNTIME: Optional[SegmentationRuntime] = None
_GLOBAL_LOCK = threading.Lock()


def get_runtime() -> SegmentationRuntime:
    global _GLOBAL_RUNTIME
    with _GLOBAL_LOCK:
        if _GLOBAL_RUNTIME is None:
            _GLOBAL_RUNTIME = SegmentationRuntime()
        return _GLOBAL_RUNTIME
