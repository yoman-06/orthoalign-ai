"""Liaison série avec le firmware de référence OA6-P09.

Protocole (115200, lignes LF) :
  -> id | limit 120 | arm | move x y z r p w | rail <deg> | ping | s7 | stop
  <- OA6 READY | LIMIT 120 | ACK | POS ... | DONE ... | RAIL <deg> | ERR ...

Le port série est ouvert en mode exclusif et protégé par un verrou de
processus. Une trame POS/DONE du firmware est une position de trajectoire
calculée par la carte, jamais une mesure d'encodeur : elle est publiée avec
``measured=false``. La NVS n'est ni lue en écriture, ni effacée.
"""
from __future__ import annotations

import os
import threading
import time
from typing import Any, Callable, Dict, List, Optional, Sequence, Tuple

import numpy as np

from .hardware_lock import HardwareBusy, HardwareLease
from .kinematics import encode_error


class BenchLinkError(RuntimeError):
    """Erreur de protocole, de sécurité ou de liaison série."""


def require(ok: bool, message: str) -> None:
    if not ok:
        raise BenchLinkError(message)


class OA5Link:
    def __init__(self, device: Optional[str], *, on_pose: Optional[Callable[[List[float], List[int], int], None]] = None,
                 on_log: Optional[Callable[[str], None]] = None,
                 check: Optional[Callable[[], None]] = None,
                 serial_factory: Optional[Callable[..., Any]] = None,
                 serial_lock: Optional[HardwareLease] = None) -> None:
        self.device = device
        self.on_pose = on_pose
        self.on_log = on_log or (lambda message: None)
        self.check = check or (lambda: None)
        self.serial_factory = serial_factory
        self.port: Any = None
        self.armed = False
        self.verified = False
        self.q: Optional[np.ndarray] = None
        self.ticks: Optional[List[int]] = None
        self.rail_ticks: Optional[int] = None
        self.last_tx = ""
        self.last_rx = ""
        self.last_parse_time = 0.0
        self._io_lock = threading.RLock()
        self._serial_lock = serial_lock or HardwareLease("serial")

    # ------------------------------------------------------------------ ouverture
    @property
    def connected(self) -> bool:
        return self.port is not None

    def open(self) -> None:
        with self._io_lock:
            if self.port is not None and self.verified:
                return
            require(bool(self.device), "port ESP32 non détecté (ORTHO_ESP)")
            if not os.path.exists(str(self.device)):
                raise BenchLinkError(f"port ESP32 absent : {self.device}")
            try:
                self._serial_lock.acquire()
            except HardwareBusy as exc:
                raise BenchLinkError(str(exc)) from exc
            try:
                if self.serial_factory is not None:
                    port = self.serial_factory(self.device, baudrate=115200, timeout=0.06,
                                               write_timeout=0.3, exclusive=True)
                else:
                    import serial
                    try:
                        port = serial.Serial(self.device, baudrate=115200, timeout=0.06,
                                             write_timeout=0.3, exclusive=True)
                    except TypeError:
                        port = serial.Serial(self.device, baudrate=115200, timeout=0.06,
                                             write_timeout=0.3)
                self.port = port
                self.armed = False
                self.verified = False
                time.sleep(2.1)  # ouverture / redémarrage ESP32
                self.port.reset_input_buffer()
                self._write_raw("id")
                deadline = time.monotonic() + 2.5
                while time.monotonic() < deadline:
                    line = self._readline()
                    if not line:
                        continue
                    if line.startswith("OA6 "):
                        self._log("RX " + line)
                        if line == "OA6 FAULT":
                            raise BenchLinkError("OA6 FAULT · défaut mémorisé par l’ESP32. Consulter le premier ERR série avant toute reprise.")
                        require(line == "OA6 READY",
                                "état ESP32 " + line + " · vérifier NVS, arrêt d'urgence et firmware OA6-P09")
                        self.verified = True
                        self.armed = False
                        self.on_log("OA6-P09 identifié · NVS non modifiée")
                        return
                raise BenchLinkError("identification OA6 absente (vérifier CH340, 115200 et firmware)")
            except Exception:
                if self.port is not None:
                    try:
                        self.port.close()
                    except Exception:
                        pass
                self.port = None
                self.verified = False
                self._serial_lock.release()
                raise

    # ------------------------------------------------------------------ bas niveau
    def _readline(self) -> str:
        if self.port is None:
            return ""
        try:
            raw = self.port.readline()
        except Exception as exc:  # noqa: BLE001
            raise BenchLinkError(f"lecture série impossible : {exc}") from exc
        if not raw:
            return ""
        line = raw.decode(errors="ignore").strip()
        if line:
            self.last_rx = line
        return line

    def _write_raw(self, line: str) -> None:
        if self.port is None:
            raise BenchLinkError("port série fermé")
        try:
            self.port.write((line + "\n").encode("ascii"))
        except Exception as exc:  # noqa: BLE001
            raise BenchLinkError(f"écriture série impossible : {exc}") from exc
        self.last_tx = line
        if line not in ("ping", "id", "s7"):
            self._log("TX " + line)

    def write(self, line: str) -> None:
        self.check()
        with self._io_lock:
            if self.port is None:
                raise BenchLinkError("port série fermé")
            self._write_raw(line)

    def _log(self, message: str) -> None:
        try:
            self.on_log(message)
        except Exception:
            pass

    def _parse_pose(self, line: str) -> None:
        fields = line.split()
        require(len(fields) == 14, "trame OA6 incomplète")
        try:
            q = [float(value) for value in fields[1:7]]
            ticks = [int(value) for value in fields[7:13]]
            rail_ticks = int(fields[13])
        except ValueError as exc:
            raise BenchLinkError(f"trame OA6 invalide : {exc}") from exc
        require(all(np.isfinite(q)), "trame POS non finie")
        self.q = np.array(q, dtype=float)
        self.ticks = ticks
        self.rail_ticks = rail_ticks
        self.last_parse_time = time.monotonic()
        if self.on_pose:
            try:
                self.on_pose(q, ticks, rail_ticks)
            except Exception:
                pass

    # ------------------------------------------------------------------ requêtes
    def query(self, command: str, expected: str, timeout: float = 2.5) -> str:
        self.check()
        with self._io_lock:
            require(self.port is not None, "port série fermé")
            self._write_raw(command)
            started = time.monotonic()
            ping_at = started
            while time.monotonic() - started < timeout:
                self.check()
                now = time.monotonic()
                if now - ping_at > 0.18:
                    self._write_raw("ping")
                    ping_at = now
                line = self._readline()
                if not line:
                    continue
                if line.startswith(("POS ", "DONE ")):
                    self._parse_pose(line)
                    if line.startswith("DONE "):
                        # Une requête de configuration ne doit pas produire de DONE de mouvement.
                        pass
                    continue
                if line == expected or (expected == "PWM" and line.startswith("PWM ")):
                    return line
                if line.startswith("ERR") or line.startswith("OA6 "):
                    raise BenchLinkError(f"ESP32 {line} (commande {command!r})")
                if line == "ACK":
                    continue
            raise BenchLinkError(f"réponse absente pour {command!r} (attendu {expected!r})")

    # ------------------------------------------------------------------ mouvements
    def move(self, target: Sequence[float], *, arm: bool = False, timeout: float = 5.0, combo: bool = False) -> np.ndarray:
        target_array = np.round(np.asarray(target, dtype=float), 4)
        require(target_array.shape == (6,), "cible 6D attendue")
        error = encode_error(target_array)
        require(error is None, f"cible refusée par l'enveloppe OA6 : {error}")
        require(arm or self.armed, "banc non armé")
        self.check()
        with self._io_lock:
            require(self.port is not None, "port série fermé")
            if combo:
                require(not arm and self.q is not None and np.max(np.abs(self.q)) < 1e-6
                        and np.all(target_array == 0), "COMBO réservé à HOME")
                timeout = 9.0
                line = "combo"
            elif arm:
                line = "arm"
            else:
                line = "move " + " ".join("%.4f" % value for value in target_array)
            self._write_raw(line)
            started = time.monotonic()
            ping_at = started
            done = False
            while time.monotonic() - started < timeout:
                self.check()
                now = time.monotonic()
                if now - ping_at > 0.18:
                    self._write_raw("ping")
                    ping_at = now
                line = self._readline()
                if not line or line == "ACK":
                    continue
                if line.startswith(("POS ", "DONE ")):
                    self._parse_pose(line)
                    if line.startswith("DONE "):
                        done = True
                        break
                    continue
                if line.startswith("ERR"):
                    raise BenchLinkError(f"ESP32 {line}")
                if line.startswith(("OA6 ", "RAIL ")):
                    self._log("RX " + line)
                    continue
                self._log("RX " + line)
            require(done, "délai ESP32 dépassé")
            require(self.q is not None and np.max(np.abs(self.q - target_array)) < 0.001,
                    "commande incomplète : la position de trajectoire reçue diffère de la cible")
            self.armed = True
            time.sleep(0.42)
            self.check()
            return self.q.copy()

    def raw_stop(self) -> bool:
        """Envoie STOP sans les contrôles de heartbeat (priorité à l'arrêt)."""
        if self.port is None:
            return False
        try:
            with self._io_lock:
                self.port.write(b"stop\n")
                self.last_tx = "stop"
                self.armed = False
            return True
        except Exception:
            return False

    def close(self) -> None:
        with self._io_lock:
            if self.port is not None:
                try:
                    self.port.close()
                except Exception:
                    pass
            self.port = None
            self.verified = False
            self.armed = False
            self._serial_lock.release()
