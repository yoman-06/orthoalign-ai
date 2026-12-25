"""Tests hors ligne du banc P09 hybride (SEG+POSE, asservissement visuel)."""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from hybrid_bench.control import Z, axes, fracture, valid  # noqa: E402
from hybrid_bench.station import Station  # noqa: E402
from hybrid_bench import station as station_mod  # noqa: E402
from hybrid_bench.vision import decode, features, letterbox  # noqa: E402


def _fake(kind, n):
    raw = np.zeros((1, n, 3), np.float32)
    raw[0, :4] = [[220, 540, 220], [380] * 3, [150] * 3, [60] * 3]
    raw[0, 4] = [.9, .9 if kind == "seg" else 0, .55]
    if kind == "seg":
        raw[0, 7:] = 1
        return [raw, np.ones((1, 32, 192, 192), np.float32)]
    raw[0, 5, 1] = .95
    for j in range(7):
        raw[0, 6 + 3 * j:9 + 3 * j] = [[220 + j, 540 + j, 220 + j], [380] * 3, [.9] * 3]
    return [raw]


def test_hybrid_decode_and_pairing():
    _, meta = letterbox(np.zeros((540, 960, 3), np.uint8))
    seg = decode("seg", _fake("seg", 39), meta)
    pose = decode("pose", _fake("pose", 27), meta)
    assert features(seg, pose, 0).shape == (2, 7, 2)
    for a, b, c in [(seg, pose, 1), (seg[:1], pose, 0), (seg, [pose[0], pose[0]], 0)]:
        try:
            features(a, b, c)
        except ValueError:
            continue
        raise AssertionError("association invalide acceptée")


class Fake(Station):
    def __init__(self):
        super().__init__(None)
        self.phase = "HOME"
        self.q = Z.copy()
        self.armed = True
        self.a = np.random.default_rng(3).normal(size=(28, 5))

    def set(self, text):
        pass

    def send(self, q, arm=False):
        assert valid(q)
        self.q = q.copy()

    def measure(self, n=2):
        x = np.zeros((2, 2, 7, 2))
        x[:, 1] = (self.a @ self.q[axes]).reshape(2, 7, 2)
        return x


def test_hybrid_alignment_converges(tmp_path, monkeypatch):
    monkeypatch.setattr(station_mod, "LOG_DIR", str(tmp_path))
    s = Fake()
    s.ref = s.measure()
    s.calib()
    assert np.allclose(s.a, s.J)
    for pct in (30, 60, 85, 98):
        for _ in range(12):
            s.q = fracture(pct)
            s.phase = "FRACTURE"
            s.align(True)
            assert s.phase.startswith("ALIGNÉ")


def test_hybrid_envelope():
    unsafe = [
        np.array([8.0, 0, 0, 0, 0, 0]),
        np.array([0, 0, 0, 0, 0, 4.0]),
        np.array([-1, 0.8, 0, 0, 0, 0]),
        np.array([0, 0, 0, 0, 0, np.nan]),
    ]
    assert all(not valid(q) for q in unsafe)


def test_hybrid_models_present():
    from hybrid_bench import vision
    assert vision.models_ready()


class FakeCameras:
    devices = {"TOP": "top", "SIDE": "side", "ESP": "esp"}

    def __init__(self):
        self.status = ["ok", "ok"]

    def start(self):
        pass

    def stop(self):
        pass

    def live(self):
        return True


class FakePort:
    def __init__(self):
        self.written = []
        self.responses = iter([b"ACK\r\n", b"DONE 0.0000 0.0000 0.0000 0.0000 0.0000 0.0000\r\n"])

    def write(self, data):
        self.written.append(data.decode())

    def readline(self):
        return next(self.responses, b"")


def test_serial_arm_protocol():
    import time
    s = Station(FakeCameras())
    s.beat = time.monotonic()
    s.port = FakePort()
    s.send(Z, arm=True)
    assert s.armed and s.q is not None and np.allclose(s.q, Z)
    assert s.port.written[0] == "arm\n"


def test_visual_pose_and_live_plan():
    import pytest
    from hybrid_bench import cad
    s = Fake()
    s.ref = s.measure()
    s.J = s.a
    q = np.array([3.5, 1.8, 1.0, 0, 0.35, -0.8])
    m = np.zeros((2, 2, 7, 2))
    m[:, 1] = (s.a @ q[axes]).reshape(2, 7, 2)
    s.q = np.zeros(6)
    s.update_visual_pose(m)
    assert np.allclose(s.visual_q, q, atol=0.02)
    assert np.allclose(s.bone_offset, q, atol=0.02)
    plan = cad.build_live_plan([3.5, 0, 0, 0, 0, 0], [0] * 6)
    assert plan["initial_transforms"]["T02"][0][3] == pytest.approx(0.0035, abs=1e-9)
    assert plan["steps"][0]["transforms"]["T02"][0][3] == pytest.approx(0.0, abs=1e-9)
    assert plan["platform_target_pose_mm_deg"]["x"] == pytest.approx(-152.0, abs=1e-6)
    assert plan["random_fracture"] is False
    plan = cad.build_live_plan([0] * 6, [3.5, 0, 0, 0, 0, 0])
    assert plan["platform_target_pose_mm_deg"]["x"] == pytest.approx(-155.5, abs=1e-6)
    assert plan["initial_gap_mm"] > plan["final_gap_mm"]
