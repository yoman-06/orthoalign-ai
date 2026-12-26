"""Run the supplied Range6 controller inside the Jetson hardware owner."""
from functools import lru_cache
from pathlib import Path
import secrets
import subprocess
import threading
import time

ROOT = Path(__file__).resolve().parents[1] / "range6"


@lru_cache(maxsize=1)
def load_demo():
    # Compile for the host architecture before learning.py loads the library.
    library = ROOT / "engines/ik.so"
    library.parent.mkdir(exist_ok=True)
    temporary = library.with_suffix(".tmp")
    subprocess.run([
        "g++", "-std=c++17", "-O2", "-shared", "-fPIC", "-Itests/stubs",
        "tests/check.cpp", "-o", str(temporary),
    ], cwd=ROOT, check=True)
    temporary.replace(library)
    from range6.app.demo import Demo
    return Demo


class CameraViews:
    def __init__(self, pair):
        self.pair = pair
        self.mode = (pair.width, pair.height, pair.fps)

    def live(self):
        return self.pair.live() and self.pair.mode_ok()

    @property
    def status(self):
        return [cam["error"] or cam["role"] for cam in self.pair.status()["cameras"]]

    def snapshot(self):
        frames = self.pair.snapshot()
        if abs(frames[0].stamp - frames[1].stamp) >= .09:
            raise ValueError("Paire TOP/SIDE décalée")
        return [(f.stamp, f.preview, f.seq, f.raw) for f in frames]


class RangeProfile:
    def __init__(self, controller):
        self.controller = controller
        self.demo = None
        self.owner = None
        self.lock = threading.RLock()
        self.threads = []
        self.model_lock = threading.Lock()
        self.model_ready = False
        self.acquiring = False

    def select(self, mode, owner):
        c = self.controller
        with self.lock:
            if not c.busy.acquire(False):
                raise ValueError("Opération en cours")
            try:
                if c.abort.is_set() or c.phase != "OFF" or c.armed or self.acquiring:
                    raise ValueError("Changer de profil avant de démarrer la session")
                if self.demo:
                    d = self.demo
                    if (d.phase != "OFF" or d.armed or d.abort.is_set() or d.busy.locked()
                            or d.port or (owner != self.owner and time.monotonic() - d.beat < 3)):
                        raise ValueError("Profil verrouillé pendant la campagne")
                    if mode == "preset":
                        self.close()
                    return
                if mode == "preset":
                    return
                if c.workflows and c.workflows.active:
                    raise ValueError("Session en cours")
                if c.synthetic:
                    raise ValueError("Range6 nécessite le contrôleur Jetson en mode réel")
                demo = load_demo()(CameraViews(c.cameras))
                demo.sink = self.publish
                demo.on_action = self.workflow_action
                demo.reverse = c.reverse
                demo.gen = secrets.randbits(48)
                demo.beat = time.monotonic()
                with c._state_lock:
                    if c.abort.is_set():
                        raise ValueError("STOP verrouillé")
                    self.demo, self.owner = demo, owner
                    c._generation += 1
            finally:
                c.busy.release()

    def start(self, demo):
        c = self.controller
        if self.acquiring or demo.abort.is_set() or c.abort.is_set():
            raise ValueError("Session indisponible")
        with c._session_lock:
            try:
                if c.workflows:
                    c.workflows.start()
                c.cameras.start()
                if demo.abort.is_set() or c.abort.is_set():
                    raise ValueError("STOP verrouillé")
                self.acquiring = True
                demo.gen += 1
                for work in (demo.guard, lambda: self.prepare_model(demo), demo.eye.run):
                    thread = threading.Thread(target=work, daemon=True)
                    thread.start()
                    self.threads.append(thread)
            except Exception:
                c.cameras.stop()
                if c.workflows:
                    c.workflows.finish("INTERRUPTED")
                raise

    def prepare_model(self, demo):
        # The supplied inference engine is process-wide, including the TensorRT cache.
        with self.model_lock:
            if not self.model_ready:
                demo.init_models()
                self.model_ready = demo.ready
            demo.ready = self.model_ready

    def end_idle(self):
        """Close an acquisition only if no serial operation has begun."""
        if not self.lock.acquire(False):
            return False
        try:
            d = self.demo
            if (not d or d.phase != "OFF" or d.armed or d.abort.is_set()
                    or d.busy.locked() or d.port or self.controller.abort.is_set()):
                return False
            self.close()
            self.controller._end_session(True)
            return True
        finally:
            self.lock.release()

    def workflow_action(self, action, phase):
        """Report the nominal HOME reference and the measured outcome separately."""
        d = self.demo
        wf = self.controller.workflows
        if not wf or not d or d.abort.is_set():
            return
        if action == "simulate" and phase == "OUT":
            if not wf.active:
                wf.start()
            wf.propose(d.q, [0.0] * 6)
        elif action == "correct" and phase == "BUSY":
            wf.decide("VALIDATE")
        elif action == "correct" and phase == "FIN":
            wf.finish("SUCCESS", d.q, {"profile": "range6", "max_px": d.worst.tolist()})
        elif action == "home" and phase == "READY":
            wf.decide("CANCEL")
            wf.finish("CANCELLED")

    def publish(self, row):
        c = self.controller
        with c._state_lock:
            prev = c.rail
            c.q, c.rail, c.ticks = row["pose_cmd"], row["rail_deg"], row["pwm"]
            c._last_pose_at = time.monotonic()
            if c.ticks and len(c.ticks) == 7:
                c.rail_ticks = c.ticks[-1]
                c.ticks = c.ticks[:6]
            if prev is not None and c.rail is not None and prev != c.rail:
                c.rail_direction = "return" if c.rail > prev else "approach"

    def event(self, data, owner):
        with self.lock:
            d = self.demo
            if not d or not secrets.compare_digest(owner, self.owner):
                raise ValueError("Session opérateur Range6 absente")
            action = data.get("a")
            if action == "beat":
                now = time.monotonic()
                if now - d.beat >= 2.5 and not d.abort.is_set():
                    if d.armed or d.busy.locked():
                        d.stop("Opérateur déconnecté")
                    else:
                        d.gen += 1
                d.beat = now
            elif data.get("g") != d.gen:
                raise ValueError("Étape périmée")
            elif action == "session":
                self.start(d)
            elif action in ("arm", "simulate", "correct", "home", "preview", "swap") and self.acquiring:
                d.launch(data)
            else:
                raise ValueError("Action Range6 indisponible")
            return dict(d.info(), acquiring=self.acquiring)

    def close(self):
        with self.lock:
            d = self.demo
            if d is None:
                return
            self.demo = self.owner = None
            if self.acquiring:
                d.stop("Fin de session")
                for thread in self.threads:
                    thread.join(timeout=3)
                if d.port:
                    d.port.close()
                self.controller.cameras.stop()
                self.threads.clear()
            self.acquiring = False
