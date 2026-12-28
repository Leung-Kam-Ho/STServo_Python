"""Load serial device configuration from .env or environment variables."""

from __future__ import annotations

import os
from pathlib import Path


def _find_dotenv() -> Path | None:
    search_roots = [Path.cwd(), Path(__file__).resolve().parents[2]]
    seen: set[Path] = set()
    for root in search_roots:
        for directory in (root, *root.parents):
            if directory in seen:
                continue
            seen.add(directory)
            candidate = directory / ".env"
            if candidate.is_file():
                return candidate
    return None


def load_dotenv(path: Path | None = None) -> Path | None:
    """Populate os.environ from a .env file without overriding existing env vars."""
    env_path = path if path is not None else _find_dotenv()
    if env_path is None or not env_path.is_file():
        return None

    for raw_line in env_path.read_text(encoding="utf-8").splitlines():
        line = raw_line.strip()
        if not line or line.startswith("#"):
            continue
        if line.startswith("export "):
            line = line[len("export "):].strip()
        if "=" not in line:
            continue
        key, value = line.split("=", 1)
        key = key.strip()
        value = value.strip()
        if len(value) >= 2 and value[0] == value[-1] and value[0] in ("'", '"'):
            value = value[1:-1]
        elif " #" in value:
            value = value.split(" #", 1)[0].rstrip()
        if key:
            os.environ.setdefault(key, value)
    return env_path


def get_port() -> str:
    """Return the configured serial port from STSERVO_PORT (or DEVICENAME)."""
    env_path = load_dotenv()
    port = (os.environ.get("STSERVO_PORT") or os.environ.get("DEVICENAME") or "").strip()
    if not port:
        location = str(env_path) if env_path else ".env"
        raise SystemExit(
            f"STSERVO_PORT is not set.\n"
            f"1. Run `uv run list-ports --usb-only` to find your serial device.\n"
            f"2. Set `STSERVO_PORT=/dev/cu.usbserial-...` in {location} "
            f"(or pass `STSERVO_PORT=... uv run ...`)."
        )
    return port


def get_baudrate(default: int = 1000000) -> int:
    """Return the configured baud rate from STSERVO_BAUDRATE (or BAUDRATE)."""
    load_dotenv()
    raw = (os.environ.get("STSERVO_BAUDRATE") or os.environ.get("BAUDRATE") or "").strip()
    if not raw:
        return default
    try:
        return int(raw)
    except ValueError as exc:
        raise SystemExit(f"Invalid STSERVO_BAUDRATE value {raw!r}: expected an integer.") from exc


def get_half_duplex_echo(default: bool = False) -> bool:
    """Return whether to strip TX->RX echo (needed for resistor/diode USB-TTL bridges)."""
    load_dotenv()
    raw = (os.environ.get("STSERVO_HALF_DUPLEX_ECHO") or "").strip().lower()
    if not raw:
        return default
    return raw in ("1", "true", "yes", "on")
