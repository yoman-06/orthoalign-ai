"""Banc P09 : caméras synchronisées, station d'alignement et liaison ESP32.

Le protocole série est celui du firmware P09_REAL (firmware/P09_REAL) :
  -> id | arm | move x y z r p w | ping | stop
  <- P09 READY / P09 NVS / P09 FAULT / P09 ACTIVE / ACK / POS ... / DONE ... / ERR ...
Aucune commande n'est envoyée sans les contrôles d'enveloppe et de jeu du
firmware ; les gardes logicielles (fil d'Ariane, validation X+, calibration,
retour HOME) restent celles du banc réel.
"""
from __future__ import annotations

import json
import os
import threading as th
import time

import cv2 as cv
import numpy as np

from . import devices as devices_mod
from . import vision
from .control import (Z, axes, BASE, H, single, auto, rms, vec,
                      identify, correction, valid)

now = time.monotonic
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
LOG_DIR = os.path.join(ROOT, "logs")


def require(ok, msg):
    if not ok:
        raise ValueError(msg)


def log(s):
    try:
        os.makedirs(LOG_DIR, exist_ok=True)
        with open(os.path.join(LOG_DIR, "events.log"), "a", encoding="utf-8") as f:
            print(time.strftime("%F %T"), s, file=f)
    except OSError:
        pass
    print(s, flush=True)


def _capture_backend():
    if os.name == "nt":
        return cv.CAP_DSHOW
    if os.name == "posix" and os.uname().sysname == "Linux":
        return cv.CAP_V4L2
    return cv.CAP_ANY


def _capture_value(device):
    if isinstance(device, str) and device.strip().isdigit():
        return int(device.strip())
    return device


class Cameras:
    """Deux lecteurs continus, activés à la demande (flux mural ou banc)."""

    def __init__(self, device_map=None):
        self.devices = device_map or devices_mod.resolve()
        self.data = [None, None]
        self.seq = [0, 0]
        self.status = ["attente", "attente"]
        self.overlay = [None, None]
        self.exit = False
        self.enabled = False
        for i, name in enumerate(("TOP", "SIDE")):
            th.Thread(target=self.reader, args=(i, name), daemon=True).start()

    def start(self):
        self.enabled = True

    def stop(self):
        self.enabled = False
        self.data = [None, None]

    def reader(self, i, name):
        while not self.exit:
            device = self.devices.get(name)
            if not self.enabled or not device:
                self.data[i] = None
                self.status[i] = ("désactivée" if not device else "en veille")
                time.sleep(0.08)
                continue
            cap = None
            try:
                dev = _capture_value(device)
                cap = cv.VideoCapture(dev, _capture_backend())
                if not cap.isOpened():
                    cap.release()
                    # Sous Linux, ne pas retomber sur le backend FFMPEG/indice :
                    # cela peut faire planter OpenCV quand aucune caméra n'est présente.
                    if os.name == "nt":
                        cap = cv.VideoCapture(dev)
                require(cap.isOpened(), f"{device} indisponible")
                cap.set(cv.CAP_PROP_FOURCC, cv.VideoWriter_fourcc(*"MJPG"))
                for key, value in ((cv.CAP_PROP_FRAME_WIDTH, 1280),
                                   (cv.CAP_PROP_FRAME_HEIGHT, 720),
                                   (cv.CAP_PROP_FPS, 30),
                                   (cv.CAP_PROP_BUFFERSIZE, 1)):
                    cap.set(key, value)
                while not self.exit and self.enabled:
                    ok, img = cap.read()
                    require(ok, f"capture perdue {device}")
                    h, w = img.shape[:2]
                    require(w > 0 and h > 0, f"image vide {device}")
                    nw = 960
                    nh = int(round(h * nw / w))
                    self.seq[i] += 1
                    self.data[i] = (now(), cv.resize(img, (nw, nh)), self.seq[i])
                    self.status[i] = (f"{device} · {w}×{h} → {nw}×{nh} · "
                                      f"{cap.get(cv.CAP_PROP_FPS):.0f} fps demandés")
            except Exception as exc:  # noqa: BLE001 - le flux doit survivre
                self.data[i] = None
                self.status[i] = str(exc)
                time.sleep(0.8)
            finally:
                if cap is not None:
                    cap.release()

    def snapshot(self):
        t = now()
        while now() - t < 2:
            a, b = self.data
            if a and b and min(a[0], b[0]) > t and abs(a[0] - b[0]) < 0.09:
                return [a, b]
            time.sleep(0.015)
        raise ValueError("Paire Top/Side indisponible ou décalée")

    def live(self):
        return all(a and now() - a[0] < 0.65 for a in self.data)


class Station:
    def __init__(self, cams):
        self.c = cams
        self.busy = th.Lock()
        self.tx = th.Lock()
        self.abort = th.Event()
        self.port = None
        self.armed = False
        self.q = None
        self.ref = None
        self.J = None
        self.note = "Vision disponible sans ESP32"
        self.beat = 0
        self.cls = 0
        self.res = ""
        self.phase = "INIT"
        self.mode = ""
        self.snap = False
        self.port_name = None
        self.devices = cams.devices if cams is not None else devices_mod.resolve()
        self.visual_q = None
        self.bone_offset = None

    def set(self, t):
        self.note = t
        log(t)

    def check(self):
        require(not self.abort.is_set(), "Arrêt verrouillé")
        require(now() - self.beat < 2.5, "Dashboard déconnecté")
        require(self.c.live(), "Caméra déconnectée")

    def write(self, s):
        with self.tx:
            if s != "stop":
                self.check()
            self.port.write((s + "\n").encode())

    def stop(self):
        self.abort.set()
        self.armed = False
        self.phase = "STOP"
        if self.port:
            try:
                self.write("stop")
            except Exception:
                pass
        self.set("STOP · maintien si possible. Inspection et redémarrage nécessaires.")

    def open(self):
        if self.port:
            return
        dev = self.devices.get("ESP")
        require(dev, "Port ESP32 non configuré (ESP dans config/banc.env ou port unique)")
        import serial
        kwargs = dict(baudrate=115200, timeout=0.06, write_timeout=0.3)
        if os.name != "nt":
            kwargs["exclusive"] = True
        try:
            self.port = serial.Serial(dev, **kwargs)
        except TypeError:
            kwargs.pop("exclusive", None)
            self.port = serial.Serial(dev, **kwargs)
        self.port_name = dev
        time.sleep(2.1)
        self.port.reset_input_buffer()
        self.write("id")
        end = now() + 2
        while now() < end:
            line = self.port.readline().decode(errors="ignore").strip()
            if line.startswith("P09 "):
                require(line == "P09 READY",
                        "État ESP32 " + line + " · vérifier AU, NVS et firmware")
                return
        raise ValueError("Pas de réponse ID du P09_REAL")

    def send(self, target, arm=False):
        target = np.round(target, 4)
        require(valid(target), "Trajectoire hors enveloppe")
        require(arm or self.armed, "Armer au HOME")
        self.check()
        try:
            self.write("arm" if arm else "move " + " ".join("%.4f" % v for v in target))
            end = now() + 5
            ping = now()
            while now() < end:
                self.check()
                if now() - ping > 0.18:
                    self.write("ping")
                    ping = now()
                s = self.port.readline().decode(errors="replace").strip()
                if not s or s == "ACK":
                    continue
                require(s.startswith(("POS ", "DONE ")), "ESP32 " + s)
                q = np.array(list(map(float, s.split()[1:])))
                require(len(q) == 6 and np.isfinite(q).all(), "Trame POS")
                self.q = q
                if s.startswith("DONE "):
                    require(np.max(abs(q - target)) < 0.001, "Commande incomplète")
                    self.armed = True
                    log(s)
                    time.sleep(0.42)
                    self.check()
                    return
            raise ValueError("Délai ESP32")
        except Exception:
            self.stop()
            raise

    def _visual_estimate(self, m):
        """Position de l'os (q) estimée depuis les 28 repères, si J/ref existent."""
        if self.J is None or self.ref is None:
            return None
        e = vec(m) - vec(self.ref)
        A = self.J * H
        q5 = H * np.linalg.solve(A.T @ A + 1e-3 * np.eye(5), A.T @ e)
        q = np.insert(q5, 3, 0.0)
        return q if np.isfinite(q).all() else None

    def update_visual_pose(self, m, force=True):
        """Met à jour l'écart os/plateforme à partir d'une paire mesurée (sans mouvement)."""
        q_vis = self._visual_estimate(m)
        if q_vis is None:
            return
        q_p = np.zeros(6) if self.q is None else np.asarray(self.q, float)
        delta = q_vis - q_p
        if (not force and self.bone_offset is not None
                and np.max(np.abs(delta - self.bone_offset)) < 0.15):
            return
        self.visual_q = q_vis
        self.bone_offset = delta

    def measure(self, n=2):
        seq = []
        for _ in range(n):
            self.check()
            pair = self.c.snapshot()
            both = []
            for k, (_, im, _) in enumerate(pair):
                pic, s, p = vision.inspect(im)
                self.c.overlay[k] = pic
                both.append((s, p))
            self.snap = True
            seq.append(np.array([vision.features(s, p, self.cls) for s, p in both]))
        self.check()
        m = np.median(seq, axis=0)
        require(np.max(np.abs(seq - m)) < 5, "Instabilité des repères")
        if self.ref is not None:
            require(rms(m[:, 0] - self.ref[:, 0]) < 3, "T01 ou caméra déplacée")
        self.update_visual_pose(m)
        return m

    def zero(self):
        return self.q is not None and max(abs(self.q)) < 0.001

    def calib(self):
        require(self.zero() and self.ref is not None, "Référence HOME requise")
        self.J = None
        self.phase = "CALIBRATION"
        self.send(BASE)
        pairs = []
        for i, h in zip(axes, H):
            self.set("Identification " + ["X", "Y", "Z", "Roll", "Pitch", "Yaw"][i])
            a = []
            for sign in [-1, 1]:
                self.send(BASE + single(i, h * sign))
                a.append(self.measure())
                self.send(BASE)
            pairs.append(a)
        J = identify(pairs)
        # Vérification indépendante sur un déplacement non utilisé pour le calcul.
        test = np.array([2., 1.8, 1., 0, .35, -.8])
        self.send(test)
        seen = vec(self.measure()) - vec(self.ref)
        pred = J @ test[axes]
        self.send(BASE)
        self.send(Z)
        m = self.measure()
        require(rms(seen - pred) < min(3, .5 * rms(pred))
                and rms(vec(m) - vec(self.ref)) < 2.5,
                "Échec validation visuelle ou retour HOME")
        self.J = J
        self.phase = "PRÊT"
        try:
            np.savez(os.path.join(LOG_DIR, f"cal_{self.cls}.npz"),
                     J=J, reference=self.ref, observed=seen, predicted=pred)
        except OSError:
            pass

    def align(self, apply):
        require(self.J is not None and self.ref is not None, "Calibration nécessaire")
        old = None
        for i in range(13):
            obs = self.measure()
            e = vec(obs) - vec(self.ref)
            err = rms(e)
            self.res = "RMS %.2f px" % err
            self.set("Contrôle %d · " % i + self.res)
            if err < 2.5 and abs(e).max() < 6:
                e2 = vec(self.measure()) - vec(self.ref)
                require(rms(e2) < 2.5 and abs(e2).max() < 6, "Mesure instable")
                self.phase = "ALIGNÉ VISUELLEMENT"
                return
            require(old is None or err < old * .99, "Erreur non décroissante")
            old = err
            d = correction(self.J, e)
            target = self.q + d
            if target[0] < 0:
                target[0] = 0
            require(valid(target) and max(abs(target - self.q)) > 0.025,
                    "Pas hors enveloppe ou trop petit")
            self.res += " · prochain Δ " + str(np.round(target - self.q, 2).tolist())
            if not apply:
                return
            require(i < 12, "Limite de corrections")
            self.phase = "ALIGN"
            self.send(target)

    def approach(self):
        require(self.armed and self.J is not None
                and self.phase in ["ALIGNÉ VISUELLEMENT", "APPROCHE VÉRIFIÉE"],
                "Lancer ALIGN puis vérifier le jeu réel")
        q = self.q.copy()
        require(q[0] <= .4 and q[0] >= -1, "Hors plage pour approche")
        q[0] -= 1
        require(valid(q), "Revenir à HOME, vérifier alignement et jeu")
        a = vec(self.measure(3)) - vec(self.ref)
        require(rms(a - self.J[:, 0] * min(0, self.q[0])) < 2.5, "Écart visuel avant approche")
        self.phase = "CONTRÔLER LE JEU"
        self.send(q)
        b = vec(self.measure(3)) - vec(self.ref)
        require(rms(b - a + self.J[:, 0]) < 2
                and (b - a) @ self.J[:, 0] < 0
                and rms(b - q[0] * self.J[:, 0]) < 2.5,
                "Contrôler le jeu et revenir à HOME")
        self.phase = "APPROCHE VÉRIFIÉE"

    def execute(self, cmd, cls):
        try:
            self.c.start()
            self.check()
            self.set(cmd.upper() + " en cours")
            self.res = ""
            if cls != self.cls:
                require(cmd in ["vision", "reference", "arm"]
                        and (self.q is None or self.zero()), "Changer de pièce à HOME")
                self.cls = cls
                self.J = self.ref = None
                self.visual_q = None
                self.bone_offset = None
            if cmd == "vision":
                self.measure(1)
            elif cmd == "arm":
                require(not self.armed, "Déjà armé")
                self.open()
                self.send(Z, True)
                self.phase = "HOME"
            elif cmd == "probe":
                require(self.zero(), "HOME requis")
                self.send(single(0, 1))
                self.phase = "VÉRIFIER X+"
            elif cmd == "home":
                require(self.armed, "Armer avant HOME")
                if self.q[0] < 0:
                    t = self.q.copy()
                    t[0] = 0
                    self.send(t)
                self.send(single(0, self.q[0]))
                self.send(Z)
                self.phase = "HOME"
            elif cmd == "auto":
                require(self.zero() and self.armed, "HOME armé requis")
                self.phase = "AUTOTEST"
                for q in auto():
                    self.send(q)
                self.phase = "HOME"
            elif cmd == "reference":
                require(self.zero() and self.armed, "HOME armé requis")
                self.J = self.ref = None
                self.visual_q = None
                self.bone_offset = None
                self.ref = self.measure(4)
                self.phase = "RÉFÉRENCE"
            elif cmd == "cal":
                self.calib()
            elif cmd == "approach":
                self.approach()
            elif cmd in ["estimate", "align"]:
                require(self.q is not None and self.q[0] >= 0, "Retour HOME avant ALIGN")
                require(self.armed, "Non armé")
                self.align(cmd == "align")
            else:
                raise ValueError("Commande inconnue")
            self.set("Terminé · " + self.phase)
        except Exception as e:
            if cmd == "arm" and self.port and not self.armed:
                self.port.close()
                self.port = None
            self.set("HOLD · " + str(e))
        finally:
            self.busy.release()

    def status(self):
        q_p = None if self.q is None else np.asarray(self.q, float)
        offset = None if self.bone_offset is None else np.asarray(self.bone_offset, float)
        if q_p is not None:
            bone = q_p + (offset if offset is not None else np.zeros(6))
        else:
            bone = self.visual_q if self.visual_q is not None else None
        source = "vision" if offset is not None else ("firmware" if q_p is not None else None)
        return dict(note=self.note, phase=self.phase, busy=self.busy.locked(),
                    stop=self.abort.is_set(), ports=self.c.status, live=self.c.live(),
                    pose=None if q_p is None else q_p.tolist(),
                    platform_pose=None if q_p is None else q_p.tolist(),
                    bone_pose=None if bone is None else bone.tolist(),
                    bone_offset=None if offset is None else offset.tolist(),
                    bone_pose_source=source,
                    visual_ready=bool(self.J is not None and self.ref is not None),
                    visual_q=None if self.visual_q is None else self.visual_q.tolist(),
                    res=self.res, ref=self.ref is not None, cal=self.J is not None,
                    armed=self.armed, cls=self.cls, esp=self.port_name,
                    devices=self.devices, models=vision.models_ready())
