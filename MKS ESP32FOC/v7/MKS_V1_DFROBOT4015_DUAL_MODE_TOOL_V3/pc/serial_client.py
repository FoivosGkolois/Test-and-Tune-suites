from __future__ import annotations
import threading
import serial
from serial.tools import list_ports

class SerialClient:
    def __init__(self, on_line):
        self.on_line = on_line
        self.serial: serial.Serial | None = None
        self._reader_thread: threading.Thread | None = None
        self._stop = threading.Event()
        self._tx_lock = threading.Lock()
        self._command_id = 0

    @staticmethod
    def available_ports() -> list[str]:
        return [port.device for port in list_ports.comports()]

    @property
    def connected(self) -> bool:
        return self.serial is not None and self.serial.is_open

    def connect(self, port: str, baud: int = 115200) -> None:
        if not port:
            raise ValueError("Select a serial port")
        self.disconnect()
        self.serial = serial.Serial(
            port=port,
            baudrate=baud,
            timeout=0.05,
            write_timeout=0.5,
        )
        self._stop.clear()
        self._reader_thread = threading.Thread(target=self._reader, daemon=True)
        self._reader_thread.start()

    def disconnect(self) -> None:
        self._stop.set()
        if self.serial is not None:
            try:
                self.serial.close()
            except Exception:
                pass
        self.serial = None

    def _reader(self) -> None:
        while not self._stop.is_set() and self.connected:
            try:
                data = self.serial.readline()
                if data:
                    self.on_line(data.decode("utf-8", errors="replace").strip())
            except Exception as exc:
                self.on_line(f"CLIENT_ERROR,message={exc}")
                break

    def next_id(self) -> int:
        self._command_id += 1
        return self._command_id

    def send(self, line: str) -> None:
        if not self.connected or self.serial is None:
            raise RuntimeError("Serial port is not connected")
        payload = (line.rstrip() + "\n").encode("utf-8")
        with self._tx_lock:
            self.serial.write(payload)
