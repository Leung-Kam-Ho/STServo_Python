"""Persistent low-latency USB Serial client for the ESP32-S3 ST3215 controller."""

from __future__ import annotations

import os
import time
from typing import Mapping, Sequence

import serial

from .config import load_dotenv


def resolve_esp32_port(port: str | None = None) -> str:
    if port:
        return port
    load_dotenv()
    resolved = (os.environ.get("ESP32_PORT") or os.environ.get("STSERVO_PORT") or "").strip()
    if not resolved:
        raise SystemExit(
            "No ESP32 serial port configured.\n"
            "1. Run `uv run list-ports --usb-only` to find your ESP32-S3 port (e.g. /dev/cu.usbmodem5101).\n"
            "2. Set `ESP32_PORT=/dev/cu.usbmodem...` in .env or pass `--port /dev/cu.usbmodem...`."
        )
    return resolved


class ESP32ServoError(RuntimeError):
    """Raised when the ESP32-S3 controller returns an ERR response or times out."""


class ESP32ServoClient:
    """Keep a single USB Serial connection open for <2 ms ST3215 commands via ESP32-S3."""

    def __init__(self, port: str | None = None, baudrate: int = 115200, timeout: float = 0.2) -> None:
        self.port = resolve_esp32_port(port)
        self.baudrate = baudrate
        self.timeout = timeout
        self._ser: serial.Serial | None = None

    def open(self) -> ESP32ServoClient:
        if self._ser is not None and self._ser.is_open:
            return self
        ser = serial.Serial(self.port, self.baudrate, timeout=self.timeout)
        # Enable DTR for native USB CDC output, keep RTS low to avoid holding reset
        ser.dtr = True
        ser.rts = False
        time.sleep(0.05)
        ser.reset_input_buffer()
        self._ser = ser
        return self

    def close(self) -> None:
        if self._ser is not None:
            self._ser.close()
            self._ser = None

    def __enter__(self) -> ESP32ServoClient:
        return self.open()

    def __exit__(self, exc_type, exc, tb) -> None:
        self.close()

    def send(self, command: str, timeout: float = 5.0) -> list[str]:
        """Send a command line and return output lines; raises ESP32ServoError on ERR/timeout."""
        if self._ser is None or not self._ser.is_open:
            self.open()
        assert self._ser is not None

        self._ser.write((command.strip() + "\n").encode("utf-8"))
        self._ser.flush()

        lines: list[str] = []
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            raw = self._ser.readline()
            if not raw:
                continue
            line = raw.decode("utf-8", errors="replace").strip()
            if not line or line.startswith("READY "):
                continue
            if line == "OK":
                return lines
            if line.startswith("ERR"):
                raise ESP32ServoError(line)
            lines.append(line)

        if not lines:
            raise ESP32ServoError(
                f"No response from ESP32-S3 on {self.port}. "
                "Verify st3215_esp32s3.ino is flashed and USB CDC On Boot is Enabled."
            )
        raise ESP32ServoError("Timed out waiting for OK/ERR from ESP32-S3.")

    def scan(self, start: int = 0, end: int = 20) -> list[str]:
        timeout = max(5.0, (end - start + 1) * 0.03 + 2.0)
        return self.send(f"scan {start} {end}", timeout=timeout)

    def ping(self, servo_id: int) -> list[str]:
        return self.send(f"ping {servo_id}")

    def change_id(self, old_id: int, new_id: int) -> list[str]:
        return self.send(f"id {old_id} {new_id}")

    def move(self, servo_id: int, deg: float, speed: int = 1500, acc: int = 50) -> list[str]:
        return self.send(f"move {servo_id} {deg} {speed} {acc}")

    def pos(self, servo_id: int, step: int, speed: int = 1500, acc: int = 50) -> list[str]:
        return self.send(f"pos {servo_id} {step} {speed} {acc}")

    def sync(
        self,
        targets: Mapping[int, float] | Sequence[tuple[int, float]],
        speed: int = 1500,
        acc: int = 50,
    ) -> list[str]:
        """Move multiple servos to individual centered angles (-180..+180) in a single bus packet."""
        items = list(targets.items()) if isinstance(targets, Mapping) else list(targets)
        if not items:
            raise ValueError("targets must not be empty")
        pairs = " ".join(f"{sid}:{deg}" for sid, deg in items)
        return self.send(f"sync {pairs} {speed} {acc}")

    def read(self, *servo_ids: int) -> list[str]:
        ids = servo_ids or (1,)
        id_csv = ",".join(str(i) for i in ids)
        return self.send(f"read {id_csv}")

    def torque(self, servo_id: int, enabled: bool) -> list[str]:
        return self.send(f"torque {servo_id} {1 if enabled else 0}")

    def zero(self, servo_id: int) -> list[str]:
        return self.send(f"zero {servo_id}")
