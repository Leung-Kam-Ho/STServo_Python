import argparse
from serial.tools import list_ports

from .config import get_baudrate, get_half_duplex_echo, get_port, load_dotenv
from .esp32 import ESP32ServoClient, ESP32ServoError, resolve_esp32_port

__all__ = [
    "ESP32ServoClient",
    "ESP32ServoError",
    "get_baudrate",
    "get_half_duplex_echo",
    "get_port",
    "load_dotenv",
    "main",
    "resolve_esp32_port",
]


def _is_usb_port(port) -> bool:
    device_lower = (port.device or "").lower()
    return port.vid is not None or "usb" in device_lower or "acm" in device_lower


def main() -> None:
    parser = argparse.ArgumentParser(description="List available serial devices.")
    parser.add_argument(
        "--usb-only",
        action="store_true",
        help="Show only USB serial devices (hides Bluetooth/debug console ports).",
    )
    args = parser.parse_args()

    ports = sorted(list_ports.comports(), key=lambda p: p.device)
    if args.usb_only:
        ports = [p for p in ports if _is_usb_port(p)]

    if not ports:
        msg = "No USB serial devices detected." if args.usb_only else "No serial devices detected."
        print(msg)
        return

    print(f"Found {len(ports)} serial device(s):\n")
    for port in ports:
        tag = " [USB]" if _is_usb_port(port) else ""
        print(f"Device:       {port.device}{tag}")
        print(f"Description:  {port.description}")
        if port.manufacturer:
            print(f"Manufacturer: {port.manufacturer}")
        if port.product:
            print(f"Product:      {port.product}")
        if port.vid is not None and port.pid is not None:
            print(f"VID:PID:      {port.vid:04X}:{port.pid:04X}")
        if port.serial_number:
            print(f"Serial No.:   {port.serial_number}")
        if port.hwid and port.hwid != "n/a":
            print(f"HWID:         {port.hwid}")
        print()

