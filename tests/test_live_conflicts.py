"""Propriétaire unique : le contrôleur live exclut les anciens chemins matériels."""
from __future__ import annotations

import os
import subprocess
import sys

from orthoalign_live.hardware_lock import HardwareLease


def test_second_controller_is_refused_while_lease_is_held():
    lease = HardwareLease("hardware")
    lease.acquire()
    try:
        child = subprocess.run([sys.executable, "-c", "import hybrid_bench.server"],
                               capture_output=True, text=True, timeout=20)
        assert child.returncode != 0
        output = child.stdout + child.stderr
        assert "déjà utilisé" in output and "START_JETSON.sh" in output
    finally:
        lease.release()


def test_legacy_camera_node_requires_explicit_opt_in():
    environment = dict(os.environ)
    environment.pop("ORTHO_LEGACY_HARDWARE", None)
    code = ("import sys; sys.path.insert(0, 'src/orthoalign_core'); "
            "from orthoalign_core.camera_node import main; main()")
    child = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True,
                           timeout=20, env=environment)
    assert child.returncode == 0
    assert "Ancien camera_node désactivé" in (child.stdout + child.stderr)
