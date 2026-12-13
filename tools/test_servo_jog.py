#!/usr/bin/env python3
"""Tests de tools/servo_jog.py, sans banc ni ESP32.

    python3 tools/test_servo_jog.py

Verifie :
  - le parsing des reponses serie CAL / WHERE ;
  - le bornage des impulsions dans la plage de calibration ;
  - STOP fige la carte, HOME la re-arme ;
  - le balayage passe par les extremes puis revient au home ;
  - l'identification fait bien les 6 servos.
"""

import contextlib
import io
import re
import sys
import threading
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import servo_jog as sj  # noqa: E402


def test_serial_parsing():
    """CAL et WHERE sont lus dans les reponses texte de l'ESP32."""
    link = object.__new__(sj.SerialLink)
    link._lines, link._lock, link.echo = [], threading.Lock(), False
    cur = [c.home for c in sj.DEFAULT_CALIB]

    def fake_write(line):
        if line == "CAL":
            for i, c in enumerate(sj.DEFAULT_CALIB):
                link._lines.append(f"CAL {i} {c.lo} {c.hi} {c.home} {c.sign}")
            link._lines.append("CAL END")
        elif line == "WHERE":
            link._lines.append("WHERE " + " ".join(map(str, cur)))

    link._write = fake_write
    assert link.cal() == sj.DEFAULT_CALIB
    cur[4] = 1700
    assert link.where() == cur


class FakeLink(sj.Link):
    """Reproduit les regles de esp32_firmware/src/main.cpp."""

    kind = "fake"

    def __init__(self):
        self.cur = [c.home for c in sj.DEFAULT_CALIB]
        self.halted = False
        self._err = None

    def set(self, ch, us):
        if self.halted:
            self._err = "ERR HALTED"
            return
        self.cur[ch] = sj.DEFAULT_CALIB[ch].clamp(us)

    def poll_errors(self, wait=0.0):
        if self._err:
            msg, self._err = self._err, None
            raise sj.HaltedError() if "HALTED" in msg else RuntimeError(msg)

    def home_all(self):
        self.cur = [c.home for c in sj.DEFAULT_CALIB]
        self.halted = False

    def home_one(self, ch, us):
        self.cur[ch] = us
        self.halted = False          # HOME explicite re-arme la carte

    def stop(self):
        self.halted = True

    def where(self):
        return list(self.cur)

    def cal(self):
        return sj.DEFAULT_CALIB


def test_clamp():
    link = FakeLink()
    jog = sj.Jog(link, sj.DEFAULT_CALIB)
    jog.set(2, 1600)
    assert link.cur[2] == 1600
    jog.set(2, 99999)
    assert link.cur[2] == sj.DEFAULT_CALIB[2].hi
    jog.set(2, 0)
    assert link.cur[2] == sj.DEFAULT_CALIB[2].lo


def test_stop_then_home():
    link = FakeLink()
    jog = sj.Jog(link, sj.DEFAULT_CALIB)
    link.stop()
    before = link.cur[1]
    jog.set(1, 1600)
    assert link.cur[1] == before, "le servo a bouge malgre STOP"
    jog.home(1)
    jog.set(1, 1600)
    assert link.cur[1] == 1600, "HOME n'a pas re-arme la carte"


def sweep_trace(jog, link, channel, **kwargs):
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        jog.sweep(channel, dwell=0.0, **kwargs)
    text = buf.getvalue().replace("\r", "\n")
    name = f"S{channel}"
    return [int(m.group(1)) for m in
            re.finditer(rf"^\s+{name}\s+(\d+)\s+us\s*$", text, re.M)]


def test_sweep():
    link = FakeLink()
    jog = sj.Jog(link, sj.DEFAULT_CALIB)
    c = sj.DEFAULT_CALIB[0]

    trace = sweep_trace(jog, link, 0, step=50)
    span = int(min(c.home - c.lo, c.hi - c.home) * 0.8)
    assert (min(trace), max(trace)) == (c.home - span, c.home + span), (min(trace), max(trace))
    assert link.cur[0] == c.home, "le balayage ne revient pas au home"

    trace = sweep_trace(jog, link, 0, step=50, full=True)
    assert (min(trace), max(trace)) == (c.lo, c.hi), (min(trace), max(trace))
    assert link.cur[0] == c.home


def test_identify():
    link = FakeLink()
    jog = sj.Jog(link, sj.DEFAULT_CALIB)
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        jog.identify(nudge=40, hold=0.0)
    assert buf.getvalue().count("ok") == 6
    assert link.cur == [c.home for c in sj.DEFAULT_CALIB]


def main():
    tests = [test_serial_parsing, test_clamp, test_stop_then_home,
             test_sweep, test_identify]
    failed = 0
    for test in tests:
        try:
            test()
            print(f"  ok   {test.__name__}")
        except AssertionError as exc:
            failed += 1
            print(f"  FAIL {test.__name__} : {exc}")
    print()
    print("tous les tests passent" if not failed else f"{failed} test(s) en echec")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
