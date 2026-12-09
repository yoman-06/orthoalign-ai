"""Line-based USB-serial link with automatic reconnection (shared by both ESP32 bridges)."""
import threading
import time


class SerialLink:
    def __init__(self, port, baud, on_line, logger, mock=False, on_connect=None):
        self.port, self.baud, self.on_line = port, baud, on_line
        self.log, self.mock, self.on_connect = logger, mock, on_connect
        self.ser = None
        self.lock = threading.Lock()
        self._stop = False
        if not mock:
            threading.Thread(target=self._run, daemon=True).start()

    @property
    def connected(self):
        return self.mock or self.ser is not None

    def write(self, line: str) -> bool:
        if self.mock:
            self.log.info(f'[mock tx {self.port}] {line}')
            return True
        with self.lock:
            if self.ser is None:
                return False
            try:
                self.ser.write((line + '\n').encode())
                return True
            except Exception as ex:
                self.log.error(f'serial write failed: {ex}')
                self._drop()
                return False

    def _drop(self):
        try:
            if self.ser:
                self.ser.close()
        except Exception:
            pass
        self.ser = None

    def _run(self):
        import serial
        while not self._stop:
            if self.ser is None:
                try:
                    self.ser = serial.Serial(self.port, self.baud, timeout=0.1)
                    self.log.info(f'connected to {self.port}')
                    time.sleep(2.0)                 # ESP32 resets when the port opens
                    if self.on_connect:
                        self.on_connect()
                except Exception:
                    self.ser = None
                    time.sleep(1.0)
                    continue
            try:
                raw = self.ser.readline().decode(errors='ignore').strip()
            except Exception as ex:
                self.log.warn(f'serial read failed: {ex}')
                self._drop()
                continue
            if raw:
                self.on_line(raw)

    def close(self):
        self._stop = True
        self._drop()
