"""Protocole OA6-P09 simulé : trames POS/DONE, combo, requêtes, refus et arrêt."""
from __future__ import annotations

from collections import deque

import numpy as np
import pytest

from orthoalign_live.firmware import BenchLinkError, OA5Link


class FakeSerial:
    def __init__(self, responses):
        self.lines = deque(response.encode() for response in responses)
        self.writes = []

    def write(self, data):
        self.writes.append(data.decode())
        return len(data)

    def readline(self):
        return self.lines.popleft() if self.lines else b""

    def reset_input_buffer(self):
        return None

    def close(self):
        return None


def frame(kind, q=(0, 0, 0, 0, 0, 0)):
    ticks = " ".join(str(100 + index * 10) for index in range(6))
    return f"{kind} " + " ".join(f"{value:.4f}" for value in q) + " " + ticks + " 491"


def test_query_and_move_parse_the_oa6_protocol(monkeypatch):
    monkeypatch.setattr("orthoalign_live.firmware.time.sleep", lambda _: None)
    poses = []
    link = OA5Link("/dev/null", on_pose=lambda q, ticks, rail: poses.append((q, ticks, rail)),
                   check=lambda: None)
    link.port = FakeSerial(["LIMIT 120", "ACK", frame("POS", (0.5, 0, 0, 0, 0, 0)),
                            frame("DONE", (1.0, 0, 0, 0, 0, 0)), frame("DONE")])
    link.verified = True
    assert link.query("limit 120", "LIMIT 120") == "LIMIT 120"
    result = link.move((1.0, 0.0, 0.0, 0.0, 0.0, 0.0), arm=True)
    assert result.tolist() == [1.0, 0.0, 0.0, 0.0, 0.0, 0.0]
    assert link.armed is True
    assert link.ticks == [100, 110, 120, 130, 140, 150]
    assert link.rail_ticks == 491
    assert poses
    assert link.port.writes[0].strip() == "limit 120"
    assert link.port.writes[1].strip() == "arm"


def test_incomplete_frame_and_negative_reply_are_refused(monkeypatch):
    monkeypatch.setattr("orthoalign_live.firmware.time.sleep", lambda _: None)
    link = OA5Link("/dev/null", check=lambda: None)
    link.port = FakeSerial(["ERR LIMIT"])
    link.verified = True
    with pytest.raises(BenchLinkError, match="ERR LIMIT"):
        link.query("limit 120", "LIMIT 120")
    link.port = FakeSerial(["POS 1 2 3"])
    link.armed = True
    with pytest.raises(BenchLinkError, match="incomplète"):
        link.move((0.0, 0.0, 0.0, 0.0, 0.0, 0.0))


def test_out_of_envelope_target_is_refused_before_serial(monkeypatch):
    monkeypatch.setattr("orthoalign_live.firmware.time.sleep", lambda _: None)
    link = OA5Link("/dev/null", check=lambda: None)
    link.port = FakeSerial([])
    link.armed = True
    with pytest.raises(BenchLinkError, match="enveloppe"):
        link.move((9.0, 0.0, 0.0, 0.0, 0.0, 0.0))
    assert link.port.writes == []


def test_raw_stop_does_not_require_heartbeat():
    link = OA5Link("/dev/null", check=lambda: (_ for _ in ()).throw(BenchLinkError("heartbeat")))
    link.port = FakeSerial([])
    link.armed = True
    assert link.raw_stop() is True
    assert link.armed is False
    assert link.port.writes[-1] == "stop\n"


def test_open_requires_the_oa6_ready_banner_and_active_guard(monkeypatch):
    monkeypatch.setattr("orthoalign_live.firmware.time.sleep", lambda _: None)
    link = OA5Link("/dev/null", serial_factory=lambda *args, **kwargs: FakeSerial(["OA6 READY"]))
    try:
        link.open()
        assert link.verified is True and link.armed is False
        assert link.port.writes and link.port.writes[0].strip() == "id"
    finally:
        link.close()
    link = OA5Link("/dev/null", serial_factory=lambda *args, **kwargs: FakeSerial(["OA6 ACTIVE"]))
    try:
        with pytest.raises(BenchLinkError, match="OA6 ACTIVE"):
            link.open()
        assert link.port is None
    finally:
        link.close()


def test_combo_is_refused_outside_home_then_parsed(monkeypatch):
    monkeypatch.setattr("orthoalign_live.firmware.time.sleep", lambda _: None)
    link = OA5Link("/dev/null", check=lambda: None)
    link.port = FakeSerial([])
    link.armed = True
    link.q = np.ones(6)
    with pytest.raises(BenchLinkError, match="HOME"):
        link.move((0.0,) * 6, combo=True)
    assert link.port.writes == []
    link.q = np.zeros(6)
    link.port = FakeSerial(["ACK", frame("POS"), frame("DONE")])
    result = link.move((0.0,) * 6, combo=True)
    assert result.tolist() == [0.0] * 6
    assert link.port.writes[-1].strip() == "combo"
    assert link.armed is True
