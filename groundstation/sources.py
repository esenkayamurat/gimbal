"""Bayt kaynakları: gerçek seri port veya donanımsız sanal düzenek."""
from __future__ import annotations

import ctypes
import sys
import threading
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
_LIB_NAME = "sim_device.dll" if sys.platform == "win32" else "sim_device.so"
_STEP_S = 0.002


class SerialSource:
    """STM32'nin USB CDC portu. Bağlantı koparsa kendini yeniden açmayı dener."""

    def __init__(self, port: str, baudrate: int = 230400) -> None:
        try:
            import serial
        except ImportError as exc:
            raise SystemExit("pyserial gerekli: pip install pyserial") from exc
        self._serial_module = serial
        self._port = port
        self._baudrate = baudrate
        self._handle = None
        self._lock = threading.Lock()

    def _open(self) -> bool:
        try:
            self._handle = self._serial_module.serial_for_url(
                self._port, baudrate=self._baudrate, timeout=0.05, write_timeout=0.2
            )
            return True
        except (OSError, self._serial_module.SerialException):
            self._handle = None
            return False

    def read(self) -> bytes:
        if self._handle is None and not self._open():
            time.sleep(1.0)
            return b""
        try:
            # Baytları birikince toplu oku: Pi 1'de her baytta uyanmak işlemciyi doldurur.
            time.sleep(0.02)
            return self._handle.read(self._handle.in_waiting or 1)
        except (OSError, self._serial_module.SerialException):
            self._close()
            return b""

    def write(self, data: bytes) -> None:
        with self._lock:
            if self._handle is None:
                raise ConnectionError("seri port acik degil")
            try:
                self._handle.write(data)
            except (OSError, self._serial_module.SerialException) as exc:
                self._close()
                raise ConnectionError(str(exc)) from exc

    def _close(self) -> None:
        handle, self._handle = self._handle, None
        if handle is not None:
            try:
                handle.close()
            except OSError:
                pass

    def close(self) -> None:
        self._close()


class SimSource:
    """sim_device kütüphanesini gerçek zamanlı (veya hızlandırılmış) çalıştırır."""

    def __init__(self, speed: float = 1.0, seed: int = 12345, path: Path | None = None) -> None:
        lib_path = path or ROOT / "build" / _LIB_NAME
        if not lib_path.exists():
            raise SystemExit(f"{lib_path} bulunamadi; once build.bat calistirin")
        self._lib = ctypes.CDLL(str(lib_path))
        self._lib.dev_init.argtypes = [ctypes.c_uint32]
        self._lib.dev_rx.argtypes = [ctypes.c_char_p, ctypes.c_int]
        self._lib.dev_advance.argtypes = [ctypes.c_int, ctypes.c_void_p, ctypes.c_int]
        self._lib.dev_advance.restype = ctypes.c_int
        self._lib.dev_true_platform_roll.restype = ctypes.c_float
        self._lib.dev_init(seed)
        self._buffer = ctypes.create_string_buffer(1024)
        self._speed = speed
        self._last = time.monotonic()
        self._owed_steps = 0.0
        self._lock = threading.Lock()

    def read(self) -> bytes:
        time.sleep(0.01)
        now = time.monotonic()
        self._owed_steps += (now - self._last) * self._speed / _STEP_S
        self._last = now
        output = bytearray()
        with self._lock:
            # Kuyruk taşmasın diye küçük parçalar halinde ilerlet.
            while self._owed_steps >= 1.0:
                steps = min(int(self._owed_steps), 40)
                self._owed_steps -= steps
                count = self._lib.dev_advance(steps, self._buffer, len(self._buffer))
                output += self._buffer.raw[:count]
        return bytes(output)

    def write(self, data: bytes) -> None:
        with self._lock:
            self._lib.dev_rx(data, len(data))

    def true_platform_roll(self) -> float:
        with self._lock:
            return self._lib.dev_true_platform_roll()

    def close(self) -> None:
        pass
