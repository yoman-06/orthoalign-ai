"""Passerelle WebSocket de télémétrie en lecture seule.

Le serveur HTTP reste sur ORTHO_API_PORT (5000 par défaut). Cette passerelle
écoute sur ORTHO_WS_PORT (8765 par défaut), en lecture seule : aucune commande
moteur n'est acceptée. Le navigateur reçoit le même JSON que /telemetry et que
le topic ROS 2 /ortho/twin/state. Si Tornado est absent ou le port occupé, le
serveur bascule sur Server-Sent Events (/telemetry/stream) sans interrompre le
contrôleur.
"""
from __future__ import annotations

import asyncio
import json
import threading
import time
from typing import Any, Callable, Optional

try:
    from tornado.httpserver import HTTPServer
    from tornado.web import Application, RequestHandler
    from tornado.websocket import WebSocketHandler, WebSocketClosedError
except Exception:  # pragma: no cover
    HTTPServer = Application = RequestHandler = WebSocketHandler = None  # type: ignore
    WebSocketClosedError = Exception  # type: ignore


class TelemetryWebSocket:
    def __init__(self, get_state: Callable[[], Any], *, host: str = "127.0.0.1",
                 port: int = 8765, interval_s: float = 0.1, allowed_origins: str = "*",
                 touch: Optional[Callable[[], None]] = None) -> None:
        self.get_state = get_state
        self.host = host
        self.port = int(port)
        self.interval_s = float(interval_s)
        self.allowed_origins = [item.strip() for item in allowed_origins.split(",") if item.strip()]
        self.touch = touch
        self._thread: Optional[threading.Thread] = None
        self._loop: Optional[asyncio.AbstractEventLoop] = None
        self._http: Any = None
        self._stop_event: Optional[asyncio.Event] = None
        self._ready = threading.Event()
        self._error = ""

    @property
    def available(self) -> bool:
        return bool(self._thread and self._thread.is_alive() and self._http is not None)

    @property
    def error(self) -> str:
        return self._error

    def _json(self) -> str:
        state = self.get_state()
        return json.dumps(state, ensure_ascii=False, allow_nan=False, separators=(",", ":"))

    def _allowed(self, origin: str) -> bool:
        return "*" in self.allowed_origins or not self.allowed_origins or origin in self.allowed_origins

    def start(self) -> bool:
        if WebSocketHandler is None:
            self._error = "Tornado absent · SSE uniquement"
            return False
        if self.port <= 0:
            self._error = "WebSocket désactivé"
            return False
        self._thread = threading.Thread(target=self._run, name="ortho-telemetry-ws", daemon=True)
        self._thread.start()
        self._ready.wait(timeout=3.0)
        return self.available

    def _run(self) -> None:
        outer = self

        class TelemetryHandler(WebSocketHandler):
            def check_origin(self, origin: str) -> bool:
                return outer._allowed(origin)

            def open(self, *args: Any, **kwargs: Any) -> None:
                self._closed = False
                self._next_at = time.monotonic()
                if outer.touch:
                    try:
                        outer.touch()
                    except Exception:
                        pass
                self._schedule()

            def _schedule(self) -> None:
                if getattr(self, "_closed", True):
                    return
                delay = max(0.0, getattr(self, "_next_at", time.monotonic()) - time.monotonic())
                asyncio.get_running_loop().call_later(delay, self._push)

            def _push(self) -> None:
                if getattr(self, "_closed", True):
                    return
                self._next_at = getattr(self, "_next_at", time.monotonic()) + outer.interval_s
                if self._next_at < time.monotonic():
                    self._next_at = time.monotonic() + outer.interval_s
                try:
                    data = outer._json()
                    if outer.touch:
                        outer.touch()
                    future = self.write_message(data)
                except WebSocketClosedError:
                    self._closed = True
                    return
                except Exception:
                    self._closed = True
                    return
                if future is None:
                    self._schedule()
                else:
                    future.add_done_callback(lambda _future: self._schedule())

            def on_message(self, message: str) -> None:
                # Lecture seule : seul un ping applicatif est accepté sans réponse.
                if message not in ("ping", '{"type":"ping"}'):
                    try:
                        self.write_message(json.dumps({"type": "error", "message": "lecture seule"}))
                    except Exception:
                        pass

            def on_close(self) -> None:
                self._closed = True

        class StatusHandler(RequestHandler):
            def set_default_headers(self) -> None:
                self.set_header("Cache-Control", "no-store")
                self.set_header("Content-Type", "application/json; charset=utf-8")

            def get(self) -> None:  # noqa: N802
                self.finish(outer._json())

        class HeartbeatHandler(WebSocketHandler):
            """Canal de sécurité : le client maintient la liaison, le serveur
            horodate le heartbeat toutes les 0,5 s, sans transmettre de télémétrie."""
            def check_origin(self, origin: str) -> bool:
                return outer._allowed(origin)

            def open(self, *args: Any, **kwargs: Any) -> None:
                self._closed = False
                self._touch()
                self._schedule()

            def _touch(self) -> None:
                if outer.touch:
                    try:
                        outer.touch()
                    except Exception:
                        pass

            def _schedule(self) -> None:
                if getattr(self, "_closed", True):
                    return
                asyncio.get_running_loop().call_later(0.5, self._push)

            def _push(self) -> None:
                if getattr(self, "_closed", True):
                    return
                self._touch()
                try:
                    future = self.write_message('{"type":"heartbeat"}')
                except Exception:
                    self._closed = True
                    return
                if future is None:
                    self._schedule()
                else:
                    future.add_done_callback(lambda _future: self._schedule())

            def on_message(self, message: str) -> None:
                # Lecture seule : aucun message n'est interprété.
                return

            def on_close(self) -> None:
                self._closed = True

        async def serve() -> None:
            app = Application([(r"/ws", TelemetryHandler), (r"/telemetry", StatusHandler),
                               (r"/heartbeat", HeartbeatHandler)])
            self._http = HTTPServer(app)
            self._http.listen(self.port, address=self.host)
            self._ready.set()
            self._stop_event = asyncio.Event()
            await self._stop_event.wait()

        try:
            loop = asyncio.new_event_loop()
            self._loop = loop
            asyncio.set_event_loop(loop)
            loop.run_until_complete(serve())
        except Exception as exc:  # noqa: BLE001
            self._error = str(exc)
            self._ready.set()
        finally:
            self._http = None
            try:
                if self._loop is not None:
                    self._loop.close()
            except Exception:
                pass

    def stop(self) -> None:
        try:
            if self._loop is not None and self._stop_event is not None:
                self._loop.call_soon_threadsafe(self._stop_event.set)
        except Exception:
            pass
        if self._thread is not None:
            self._thread.join(timeout=1.5)
