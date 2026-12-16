#!/usr/bin/env python3
"""M2 - Acquisition synchronisée des deux C920, verrouillage V4L2, rejets, relecture.

Hors ligne par défaut : aucune commande moteur n'est jamais émise. Le matériel (v4l2-ctl,
/dev/video*) n'est touché que par les sous-commandes `lock`, `capture`, `measure-sync`.
Les seuils sont configurables (config JSON) ; un seuil réel null interdit la fonction
qui en dépend (ConfigIncomplete). 300 ms est une attente initiale À TESTER, pas une mesure.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import re
import subprocess
import sys
import time
from dataclasses import dataclass, field, asdict
from pathlib import Path
from typing import Callable, Protocol

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from calibration.rig_to_base import REPO_ROOT, VIEWS, M2Error, MissingMeasurement, dump_doc  # noqa: E402


class ConfigIncomplete(MissingMeasurement):
    pass


class PairRejected(M2Error):
    def __init__(self, reasons: list[str]):
        super().__init__("; ".join(reasons))
        self.reasons = reasons


@dataclass
class CaptureConfig:
    top_device: str | None = None        # chemin USB STABLE (/dev/v4l/by-path/... ou by-id)
    side_device: str | None = None
    top_serial: str | None = None
    side_serial: str | None = None
    width: int = 1920
    height: int = 1080
    fourcc: str = "MJPG"
    fps: int = 30
    # contrôles à verrouiller : valeurs choisies à la mise au point du banc (null = à fixer)
    controls: dict = field(default_factory=lambda: {
        "focus_automatic_continuous": 0, "focus_absolute": None,
        "auto_exposure": 1, "exposure_time_absolute": None, "gain": None,
        "white_balance_automatic": 0, "white_balance_temperature": None,
        "exposure_dynamic_framerate": 0})
    # seuils de rejet (null = interdit tant que non mesuré)
    max_dt_ns: int | None = 300_000_000      # attente initiale à tester sur le matériel
    max_age_ns: int | None = None             # péremption d'une source
    max_jump_ns: int | None = None            # saut temporel entre images consécutives
    sharpness_min: float | None = None        # variance du Laplacien, mesurée sur banc
    motion_max_px: float | None = None        # décalage phase-corrélation entre images stables
    stability_frames: int = 5
    purge_frames: int = 6

    def require(self, *names):
        miss = [n for n in names if getattr(self, n) is None]
        if miss:
            raise ConfigIncomplete("seuils non mesurés (null) : " + ", ".join(miss))


def load_config(path: str | Path) -> CaptureConfig:
    d = json.loads(Path(path).read_text())
    c = CaptureConfig()
    for k, v in d.items():
        if not hasattr(c, k):
            raise M2Error(f"clé de config inconnue : {k}")
        setattr(c, k, v)
    return c


# ------------------------------------------------------------------ V4L2 / USB
Runner = Callable[[list[str]], str]


def _run(cmd: list[str]) -> str:
    return subprocess.run(cmd, capture_output=True, text=True, check=True, timeout=10).stdout


def resolve_stable_device(path: str, serial: str | None, runner: Runner = _run) -> dict:
    """Valide un chemin USB stable, retourne /dev/videoN réel + série udev et vérifie le série."""
    if not (path.startswith("/dev/v4l/by-path/") or path.startswith("/dev/v4l/by-id/")):
        raise M2Error(f"{path}: pas un chemin stable (by-path/by-id) ; /dev/videoN interdit")
    real = os.path.realpath(path)
    info = runner(["udevadm", "info", "-q", "property", "-n", real])
    props = dict(l.split("=", 1) for l in info.splitlines() if "=" in l)
    got = props.get("ID_SERIAL_SHORT")
    if serial is not None and got != serial:
        raise M2Error(f"{path}: numéro de série {got!r} != attendu {serial!r} (caméras permutées ?)")
    return {"stable_path": path, "device": real, "serial": got, "usb_path": props.get("ID_PATH")}


_CTRL_RE = re.compile(r"^\s*(\w+)\s+0x[0-9a-f]+\s+\((\w+)\)\s*:\s*(.*)$")


def parse_list_ctrls(text: str) -> dict:
    """Analyse la sortie de `v4l2-ctl --list-ctrls` -> {nom: {type, min, max, step, default, value}}."""
    out = {}
    for line in text.splitlines():
        m = _CTRL_RE.match(line)
        if not m:
            continue
        name, typ, rest = m.groups()
        kv = dict(re.findall(r"(\w+)=(-?\d+)", rest))
        out[name] = {"type": typ, **{k: int(v) for k, v in kv.items()}}
    return out


def read_controls(dev: str, runner: Runner = _run) -> dict:
    return parse_list_ctrls(runner(["v4l2-ctl", "-d", dev, "--list-ctrls"]))


def lock_controls(dev: str, desired: dict, runner: Runner = _run) -> dict:
    """Règle puis relit chaque commande. `locked_ok` n'est vrai que si la valeur RELUE == demandée.
    Les valeurs null sont refusées : elles doivent être choisies sur le banc."""
    nulls = [k for k, v in desired.items() if v is None]
    if nulls:
        raise ConfigIncomplete("contrôles à fixer sur le banc (null) : " + ", ".join(nulls))
    avail = read_controls(dev, runner)
    missing = [k for k in desired if k not in avail]
    if missing:
        raise M2Error(f"{dev}: commandes V4L2 indisponibles : {missing}")
    # ordre : modes auto d'abord, puis valeurs manuelles
    order = sorted(desired, key=lambda k: 0 if ("auto" in k and "absolute" not in k) else 1)
    runner(["v4l2-ctl", "-d", dev, "--set-ctrl=" + ",".join(f"{k}={desired[k]}" for k in order)])
    after = read_controls(dev, runner)
    readback = {k: after[k].get("value") for k in desired}
    ok = {k: readback[k] == desired[k] for k in desired}
    return {"device": dev, "desired": dict(desired), "readback": readback, "match": ok,
            "locked_ok": all(ok.values()), "available": sorted(avail)}


# --------------------------------------------------------------------- Sources
@dataclass
class Frame:
    image: np.ndarray
    t_ns: int


class CameraSource(Protocol):
    def grab(self) -> Frame: ...
    def negotiated_mode(self) -> dict: ...


class OpenCVV4L2Source:
    """Source réelle V4L2/OpenCV. Horodatage CLOCK_MONOTONIC pris au retour de grab() :
    inclut la latence USB/MJPG (non mesurée ici) -> à caractériser avec measure-sync."""

    def __init__(self, dev: str, cfg: CaptureConfig):
        self.cap = cv2.VideoCapture(dev, cv2.CAP_V4L2)
        if not self.cap.isOpened():
            raise M2Error(f"{dev}: ouverture V4L2 impossible")
        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*cfg.fourcc))
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, cfg.width)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, cfg.height)
        self.cap.set(cv2.CAP_PROP_FPS, cfg.fps)
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        self.cfg = cfg

    def negotiated_mode(self) -> dict:
        f = int(self.cap.get(cv2.CAP_PROP_FOURCC))
        return {"width": int(self.cap.get(cv2.CAP_PROP_FRAME_WIDTH)),
                "height": int(self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT)),
                "fourcc": "".join(chr((f >> 8 * i) & 0xFF) for i in range(4)),
                "fps": float(self.cap.get(cv2.CAP_PROP_FPS))}

    def grab(self) -> Frame:
        if not self.cap.grab():
            raise M2Error("grab() a échoué")
        t = time.monotonic_ns()
        ok, img = self.cap.retrieve()
        if not ok:
            raise M2Error("retrieve() a échoué")
        return Frame(img, t)


class ListSource:
    """Source déterministe SYN (tests) : rejoue des (image, t_ns) fournis avec horloge simulée."""

    def __init__(self, frames: list[Frame], mode: dict | None = None):
        self.frames, self.i = frames, 0
        self.mode = mode or {"width": frames[0].image.shape[1], "height": frames[0].image.shape[0],
                             "fourcc": "SYN", "fps": 30.0}

    def grab(self) -> Frame:
        f = self.frames[min(self.i, len(self.frames) - 1)]
        self.i += 1
        return f

    def negotiated_mode(self) -> dict:
        return self.mode


def check_mode(mode: dict, cfg: CaptureConfig) -> list[str]:
    bad = []
    if (mode["width"], mode["height"]) != (cfg.width, cfg.height):
        bad.append(f"mode négocié {mode['width']}x{mode['height']} != {cfg.width}x{cfg.height}")
    if mode["fourcc"] != cfg.fourcc and mode["fourcc"] != "SYN":
        bad.append(f"FOURCC négocié {mode['fourcc']} != {cfg.fourcc}")
    return bad


def purge_buffers(src: CameraSource, n: int) -> list[Frame]:
    """Jette n images pour vider les tampons du pilote ; retourne les images jetées."""
    return [src.grab() for _ in range(n)]


# ------------------------------------------------------------------ Métriques
def sharpness(gray: np.ndarray) -> float:
    g = gray if gray.ndim == 2 else cv2.cvtColor(gray, cv2.COLOR_BGR2GRAY)
    return float(cv2.Laplacian(g, cv2.CV_64F).var())


def motion_px(a: np.ndarray, b: np.ndarray) -> tuple[float, float]:
    """Décalage global (px) par phase-corrélation sur images réduites x2 ; (shift, response)."""
    ga = a if a.ndim == 2 else cv2.cvtColor(a, cv2.COLOR_BGR2GRAY)
    gb = b if b.ndim == 2 else cv2.cvtColor(b, cv2.COLOR_BGR2GRAY)
    ga = cv2.resize(ga, None, fx=0.5, fy=0.5, interpolation=cv2.INTER_AREA).astype(np.float32)
    gb = cv2.resize(gb, None, fx=0.5, fy=0.5, interpolation=cv2.INTER_AREA).astype(np.float32)
    win = cv2.createHanningWindow(ga.shape[::-1], cv2.CV_32F)
    (dx, dy), resp = cv2.phaseCorrelate(ga, gb, win)
    return 2.0 * math.hypot(dx, dy), float(resp)


def stability_report(frames: list[Frame], cfg: CaptureConfig) -> dict:
    cfg.require("motion_max_px", "sharpness_min", "max_jump_ns")
    if len(frames) < 2:
        raise M2Error("stabilité : au moins 2 images")
    shifts = [motion_px(frames[i].image, frames[i + 1].image)[0] for i in range(len(frames) - 1)]
    dts = [frames[i + 1].t_ns - frames[i].t_ns for i in range(len(frames) - 1)]
    sharp = [sharpness(f.image) for f in frames]
    reasons = []
    if any(d <= 0 for d in dts):
        reasons.append("horodatage non monotone")
    elif max(dts) > cfg.max_jump_ns:
        reasons.append(f"saut temporel {max(dts) / 1e6:.1f} ms > {cfg.max_jump_ns / 1e6:.1f} ms")
    if max(shifts) > cfg.motion_max_px:
        reasons.append(f"mouvement {max(shifts):.2f} px > {cfg.motion_max_px} px")
    if min(sharp) < cfg.sharpness_min:
        reasons.append(f"flou : netteté {min(sharp):.1f} < {cfg.sharpness_min}")
    return {"stable": not reasons, "reasons": reasons, "max_shift_px": max(shifts),
            "min_sharpness": min(sharp), "max_dt_ns": max(dts) if dts else None, "n": len(frames)}


def match_nearest(ts_top: list[int], ts_side: list[int]) -> list[tuple[int, int, int]]:
    """Association 1-1 aux timestamps monotones les plus proches : (i_top, i_side, dt_ns signé)."""
    for name, ts in (("Top", ts_top), ("Side", ts_side)):
        if any(b <= a for a, b in zip(ts, ts[1:])):
            raise PairRejected([f"{name}: timestamps non monotones"])
    out, j = [], 0
    for i, t in enumerate(ts_top):
        while j + 1 < len(ts_side) and abs(ts_side[j + 1] - t) <= abs(ts_side[j] - t):
            j += 1
        out.append((i, j, ts_side[j] - t))
    return out


def judge_pair(top: Frame, side: Frame, cfg: CaptureConfig, now_ns: int,
               prev: dict[str, Frame | None] | None = None) -> dict:
    """Rejette source périmée, saut temporel, flou, mouvement, écart hors limite."""
    cfg.require("max_dt_ns", "max_age_ns", "max_jump_ns", "sharpness_min", "motion_max_px")
    reasons = []
    dt = side.t_ns - top.t_ns
    if abs(dt) > cfg.max_dt_ns:
        reasons.append(f"écart Top/Side {abs(dt) / 1e6:.1f} ms > {cfg.max_dt_ns / 1e6:.1f} ms")
    age = now_ns - max(top.t_ns, side.t_ns)
    if age > cfg.max_age_ns or min(top.t_ns, side.t_ns) > now_ns:
        reasons.append(f"source périmée/incohérente (âge {age / 1e6:.1f} ms)")
    for name, fr in (("Top", top), ("Side", side)):
        s = sharpness(fr.image)
        if s < cfg.sharpness_min:
            reasons.append(f"{name}: flou (netteté {s:.1f} < {cfg.sharpness_min})")
        p = (prev or {}).get(name)
        if p is not None:
            if fr.t_ns - p.t_ns <= 0:
                reasons.append(f"{name}: timestamp non monotone")
            elif fr.t_ns - p.t_ns > cfg.max_jump_ns:
                reasons.append(f"{name}: saut temporel {(fr.t_ns - p.t_ns) / 1e6:.1f} ms")
            m, _ = motion_px(p.image, fr.image)
            if m > cfg.motion_max_px:
                reasons.append(f"{name}: mouvement {m:.2f} px")
    return {"accepted": not reasons, "reasons": reasons, "dt_ns": dt, "age_ns": age}


def acquire_pair(top_src: CameraSource, side_src: CameraSource, cfg: CaptureConfig,
                 now_fn: Callable[[], int] = time.monotonic_ns) -> dict:
    """Banc arrêté : vérifie le mode, purge, mesure la stabilité sur plusieurs images,
    puis apparie les timestamps les plus proches. Lève PairRejected avec les motifs."""
    reasons = []
    for n, s in (("Top", top_src), ("Side", side_src)):
        reasons += [f"{n}: {r}" for r in check_mode(s.negotiated_mode(), cfg)]
    if reasons:
        raise PairRejected(reasons)
    purge_buffers(top_src, cfg.purge_frames); purge_buffers(side_src, cfg.purge_frames)
    seq = {"Top": [], "Side": []}
    for _ in range(cfg.stability_frames):
        seq["Top"].append(top_src.grab()); seq["Side"].append(side_src.grab())
    stab = {}
    for v in VIEWS:
        stab[v] = stability_report(seq[v], cfg)
        reasons += [f"{v}: {r}" for r in stab[v]["reasons"]]
    if reasons:
        raise PairRejected(reasons)
    m = match_nearest([f.t_ns for f in seq["Top"]], [f.t_ns for f in seq["Side"]])
    i, j, _ = min(m, key=lambda x: abs(x[2]))
    top, side = seq["Top"][i], seq["Side"][j]
    verdict = judge_pair(top, side, cfg, now_fn(),
                         prev={"Top": seq["Top"][i - 1] if i > 0 else None,
                               "Side": seq["Side"][j - 1] if j > 0 else None})
    if not verdict["accepted"]:
        raise PairRejected(verdict["reasons"])
    return {"top": top, "side": side, "dt_ns": verdict["dt_ns"], "stability": stab}


# --------------------------------------------------------- Session & relecture
def save_session(dirpath: Path, entries: list[dict]) -> Path:
    """Enregistre des paires brutes (PNG sans perte + pairs.jsonl) pour relecture hors ligne."""
    dirpath.mkdir(parents=True, exist_ok=False)
    lines = []
    for k, e in enumerate(entries):
        row = {"index": k, "now_ns": e["now_ns"]}
        for v in VIEWS:
            p = dirpath / f"{k:04d}_{v.lower()}.png"
            cv2.imwrite(str(p), e[v].image)
            row[v] = {"image": p.name, "t_ns": e[v].t_ns}
        lines.append(json.dumps(row))
    (dirpath / "pairs.jsonl").write_text("\n".join(lines) + "\n")
    return dirpath / "pairs.jsonl"


def replay(dirpath: Path, cfg: CaptureConfig) -> dict:
    """Relit une session enregistrée et applique exactement les mêmes critères de rejet."""
    prev = {"Top": None, "Side": None}
    rows, acc = [], 0
    for line in (dirpath / "pairs.jsonl").read_text().splitlines():
        r = json.loads(line)
        fr = {v: Frame(cv2.imread(str(dirpath / r[v]["image"]), cv2.IMREAD_GRAYSCALE), r[v]["t_ns"])
              for v in VIEWS}
        verdict = judge_pair(fr["Top"], fr["Side"], cfg, r["now_ns"], prev)
        rows.append({"index": r["index"], **verdict})
        acc += verdict["accepted"]
        prev = dict(fr)
    dts = [abs(x["dt_ns"]) for x in rows]
    return {"n": len(rows), "accepted": acc, "rejected": len(rows) - acc,
            "dt_ms": {"median": float(np.median(dts) / 1e6), "p95": float(np.percentile(dts, 95) / 1e6),
                      "max": max(dts) / 1e6} if dts else None, "pairs": rows}


def measure_sync(top_src: CameraSource, side_src: CameraSource, n: int) -> dict:
    """Mesure l'écart de temps Top/Side sur n paires (matériel) : distribution, pas de seuil."""
    a = [top_src.grab() for _ in range(n)]
    b = [side_src.grab() for _ in range(n)]
    m = match_nearest([f.t_ns for f in a], [f.t_ns for f in b])
    d = np.abs(np.array([x[2] for x in m], float)) / 1e6
    return {"n": n, "dt_ms": {"median": float(np.median(d)), "p95": float(np.percentile(d, 95)),
                               "max": float(d.max())}, "note": "attente initiale max_dt=300 ms à confronter"}


# ------------------------------------------------------------------------- CLI
def _cmd_lock(a):
    cfg = load_config(a.config)
    rep = {}
    for role, dev, ser in (("Top", cfg.top_device, cfg.top_serial), ("Side", cfg.side_device, cfg.side_serial)):
        if dev is None:
            raise ConfigIncomplete(f"{role}: chemin USB stable null dans la config")
        ident = resolve_stable_device(dev, ser)
        rep[role] = {"identity": ident, "lock": lock_controls(ident["device"], cfg.controls)}
    Path(a.out).write_text(json.dumps(rep, indent=2))
    print(json.dumps({r: rep[r]["lock"]["locked_ok"] for r in rep}))


def _cmd_replay(a):
    cfg = load_config(a.config)
    rep = replay(Path(a.session), cfg)
    print(json.dumps({k: rep[k] for k in ("n", "accepted", "rejected", "dt_ms")}, indent=2))
    for p in rep["pairs"]:
        if not p["accepted"]:
            print(f"  paire {p['index']}: REJET " + " | ".join(p["reasons"]))


def _cmd_measure(a):
    cfg = load_config(a.config)
    srcs = [OpenCVV4L2Source(resolve_stable_device(d, s)["device"], cfg)
            for d, s in ((cfg.top_device, cfg.top_serial), (cfg.side_device, cfg.side_serial))]
    print(json.dumps(measure_sync(srcs[0], srcs[1], a.n), indent=2))


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    s = sub.add_parser("lock"); s.add_argument("--config", required=True); s.add_argument("--out", required=True)
    s.set_defaults(f=_cmd_lock)
    s = sub.add_parser("replay"); s.add_argument("--session", required=True); s.add_argument("--config", required=True)
    s.set_defaults(f=_cmd_replay)
    s = sub.add_parser("measure-sync"); s.add_argument("--config", required=True)
    s.add_argument("-n", type=int, default=100); s.set_defaults(f=_cmd_measure)
    a = ap.parse_args(argv)
    try:
        a.f(a)
    except (M2Error, subprocess.SubprocessError, FileNotFoundError) as e:
        print(f"REFUS: {type(e).__name__}: {e}", file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    sys.exit(main())
