"""Verrou d'unicité du propriétaire du matériel OrthoAlign.

Le contrôleur intégré doit être le seul à ouvrir l'ESP32 et les deux caméras.
Ce verrou est partagé par le serveur de campagne, l'ancien serveur hybride et
les anciens points d'entrée matériels. Un deuxième processus reçoit un refus
explicite au lieu d'ouvrir une seconde fois le port ou les caméras.
"""
from __future__ import annotations

import errno
import os
import socket
import tempfile
from pathlib import Path
from typing import Optional

try:  # POSIX (Jetson / DGX)
    import fcntl
except ImportError:  # pragma: no cover - Windows
    fcntl = None


class HardwareBusy(RuntimeError):
    """Le matériel est déjà détenu par un autre processus du projet."""


def _safe(value: str) -> str:
    return "".join(character if character.isalnum() or character in "-_" else "_"
                   for character in value)


class HardwareLease:
    """Verrou exclusif non bloquant, libéré automatiquement à la sortie."""

    def __init__(self, name: str, lock_dir: Optional[str] = None) -> None:
        self.name = _safe(name)
        directory = Path(lock_dir or os.environ.get("ORTHO_LOCK_DIR")
                         or Path(tempfile.gettempdir()))
        directory.mkdir(parents=True, exist_ok=True)
        self.path = directory / f"orthoalign-{os.getuid() if hasattr(os, 'getuid') else 0}-{self.name}.lock"
        self._fd: Optional[int] = None
        self._held = False

    def holder(self) -> str:
        try:
            return self.path.read_text(encoding="utf-8").strip()
        except OSError:
            return ""

    def acquire(self) -> None:
        if self._held:
            return
        fd = os.open(self.path, os.O_RDWR | os.O_CREAT, 0o644)
        try:
            if fcntl is not None:
                fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
            else:  # pragma: no cover - Windows
                self._windows_lock(fd)
        except OSError as exc:
            os.close(fd)
            holder = self.holder() or "processus inconnu"
            if exc.errno in (errno.EACCES, errno.EAGAIN):
                raise HardwareBusy(
                    f"Matériel {self.name} déjà utilisé par {holder}. "
                    "Fermer l'autre contrôleur OrthoAlign (START_JETSON, ancien serveur, "
                    "pont série ou caméra) avant de relancer.") from exc
            raise
        os.ftruncate(fd, 0)
        os.write(fd, f"pid={os.getpid()} host={socket.gethostname()}".encode())
        os.fsync(fd)
        self._fd = fd
        self._held = True

    def release(self) -> None:
        if self._fd is None:
            return
        try:
            if fcntl is not None:
                fcntl.flock(self._fd, fcntl.LOCK_UN)
        except OSError:
            pass
        try:
            os.close(self._fd)
        except OSError:
            pass
        self._fd = None
        self._held = False

    # Windows : verrouillage d'un octet avec msvcrt.
    @staticmethod
    def _windows_lock(fd: int) -> None:  # pragma: no cover
        import msvcrt
        msvcrt.locking(fd, msvcrt.LK_NBLCK, 1)

    @property
    def held(self) -> bool:
        return self._held

    def __enter__(self) -> "HardwareLease":
        self.acquire()
        return self

    def __exit__(self, *_: object) -> None:
        self.release()

    def __del__(self) -> None:  # pragma: no cover - fermeture de secours
        self.release()


def try_acquire(name: str, lock_dir: Optional[str] = None) -> Optional[HardwareLease]:
    try:
        lease = HardwareLease(name, lock_dir)
        lease.acquire()
        return lease
    except HardwareBusy:
        return None
