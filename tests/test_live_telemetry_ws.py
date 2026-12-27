"""Passerelle WebSocket : télémétrie, lecture seule et reconnexion."""
from __future__ import annotations

import json
import socket

import pytest

websocket = pytest.importorskip("websocket")

from orthoalign_live.synthetic import SyntheticController  # noqa: E402
from orthoalign_live.telemetry_ws import TelemetryWebSocket  # noqa: E402


def free_port() -> int:
    sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    sock.bind(("127.0.0.1", 0))
    port = sock.getsockname()[1]
    sock.close()
    return port


def test_websocket_stream_read_only_and_reconnect(tmp_path):
    controller = SyntheticController(logs_root=tmp_path, fast=True)
    controller.start()
    port = free_port()
    server = TelemetryWebSocket(controller.telemetry, host="127.0.0.1", port=port,
                                touch=controller.touch)
    try:
        assert server.start(), server.error
        url = f"ws://127.0.0.1:{port}/ws"
        first = websocket.create_connection(url, timeout=4)
        try:
            message = json.loads(first.recv())
            assert message["schema"] == "orthoalign.live.telemetry.v1"
            assert message["source"] == "SYNTHETIC_TEST"
            first.send("commande interdite")
            refusal = json.loads(first.recv())
            assert refusal["type"] == "error"
        finally:
            first.close()
        second = websocket.create_connection(url, timeout=4)
        try:
            message = json.loads(second.recv())
            assert message["schema"] == "orthoalign.live.telemetry.v1"
            assert isinstance(message["sequence"], int)
        finally:
            second.close()
    finally:
        server.stop()
        controller.close()


def test_heartbeat_channel_touches_without_telemetry(tmp_path):
    controller = SyntheticController(logs_root=tmp_path, fast=True)
    controller.start()
    port = free_port()
    server = TelemetryWebSocket(controller.telemetry, host="127.0.0.1", port=port,
                                touch=controller.touch)
    try:
        assert server.start(), server.error
        # Aucun autre client : le contrôleur ne doit être touché que par le canal
        # de sécurité, indépendamment du thread principal d'une interface.
        controller._beat = 0.0  # type: ignore[attr-defined]
        socket = websocket.create_connection(f"ws://127.0.0.1:{port}/heartbeat", timeout=4)
        try:
            message = json.loads(socket.recv())
            assert message["type"] == "heartbeat"
            assert controller._beat_age() < 2.0  # type: ignore[attr-defined]
        finally:
            socket.close()
    finally:
        server.stop()
        controller.close()
