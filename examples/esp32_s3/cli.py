#!/usr/bin/env python
"""Send ST3215 commands from your Mac to the ESP32-S3 controller over USB Serial.

Uses ESP32_PORT (or falls back to STSERVO_PORT) from .env, or pass --port.
"""

import argparse
import os
import sys
import time
import serial

from stservo_python.config import load_dotenv


def resolve_esp32_port(cli_port: str | None) -> str:
    if cli_port:
        return cli_port
    load_dotenv()
    port = (os.environ.get("ESP32_PORT") or os.environ.get("STSERVO_PORT") or "").strip()
    if not port:
        sys.exit(
            "No ESP32 serial port configured.\n"
            "1. Run `uv run list-ports --usb-only` to find your ESP32-S3 port (e.g. /dev/cu.usbmodem5101).\n"
            "2. Set `ESP32_PORT=/dev/cu.usbmodem...` in .env or pass `--port /dev/cu.usbmodem...`."
        )
    return port


def send_command(port: str, command: str, timeout: float = 5.0) -> int:
    with serial.Serial(port, 115200, timeout=0.2) as ser:
        # Enable DTR for native USB CDC output, keep RTS low to avoid holding reset
        ser.dtr = True
        ser.rts = False
        time.sleep(0.05)
        ser.reset_input_buffer()

        ser.write((command.strip() + "\n").encode("utf-8"))
        ser.flush()

        deadline = time.monotonic() + timeout
        got_any = False
        while time.monotonic() < deadline:
            raw = ser.readline()
            if not raw:
                continue
            line = raw.decode("utf-8", errors="replace").strip()
            if not line:
                continue
            got_any = True
            if line == "OK":
                return 0
            if line.startswith("ERR"):
                print(line, file=sys.stderr)
                return 1
            print(line)

        if not got_any:
            print(
                f"No response from ESP32-S3 on {port}. "
                "Verify the sketch is flashed and USB CDC On Boot is Enabled.",
                file=sys.stderr,
            )
        else:
            print("Timed out waiting for OK/ERR from ESP32-S3.", file=sys.stderr)
        return 1


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Control ST3215 servos through an ESP32-S3 connected over USB."
    )
    parser.add_argument("--port", help="ESP32-S3 serial port (overrides ESP32_PORT in .env)")
    sub = parser.add_subparsers(dest="cmd", required=True)

    p_scan = sub.add_parser("scan", help="Scan servo IDs on the ESP32-S3 bus")
    p_scan.add_argument("--start", type=int, default=0, help="Start ID (default: 0)")
    p_scan.add_argument("--end", type=int, default=20, help="End ID (default: 20)")

    p_ping = sub.add_parser("ping", help="Ping a servo ID")
    p_ping.add_argument("id", type=int, help="Servo ID (0-252)")

    p_id = sub.add_parser("change-id", help="Change a servo's ID (unlocks & re-locks EPROM)")
    p_id.add_argument("--from", dest="old_id", type=int, required=True, help="Current ID")
    p_id.add_argument("--to", dest="new_id", type=int, required=True, help="New ID")

    p_move = sub.add_parser("move", help="Move one or more servos to a centered angle (-180..+180)")
    p_move.add_argument("--ids", type=int, nargs="+", default=[1], help="Servo ID(s), e.g. --ids 1 2 3")
    p_move.add_argument("--deg", type=float, required=True, help="Centered angle in degrees (-180..+180)")
    p_move.add_argument("--speed", type=int, default=1500, help="Speed in steps/s (default: 1500)")
    p_move.add_argument("--acc", type=int, default=50, help="Acceleration 0-254 (default: 50)")

    p_pos = sub.add_parser("pos", help="Move a servo to a raw step (0..4095)")
    p_pos.add_argument("--id", type=int, default=1, help="Servo ID (default: 1)")
    p_pos.add_argument("--step", type=int, required=True, help="Raw step (0..4095)")
    p_pos.add_argument("--speed", type=int, default=1500, help="Speed in steps/s (default: 1500)")
    p_pos.add_argument("--acc", type=int, default=50, help="Acceleration 0-254 (default: 50)")

    p_read = sub.add_parser("read", help="Read live telemetry from a servo")
    p_read.add_argument("id", type=int, nargs="?", default=1, help="Servo ID (default: 1)")

    p_torque = sub.add_parser("torque", help="Enable or disable servo torque")
    p_torque.add_argument("id", type=int, help="Servo ID")
    p_torque.add_argument("state", choices=["on", "off", "1", "0"], help="on/1 or off/0")

    p_zero = sub.add_parser("zero", help="Calibrate current shaft angle as 0° (step 2048)")
    p_zero.add_argument("id", type=int, help="Servo ID")

    p_raw = sub.add_parser("raw", help="Send a raw command string directly to the ESP32-S3")
    p_raw.add_argument("text", nargs="+", help="Command words, e.g. help")

    args = parser.parse_args()
    port = resolve_esp32_port(args.port)

    timeout = 5.0
    if args.cmd == "scan":
        line = f"scan {args.start} {args.end}"
        timeout = max(5.0, (args.end - args.start + 1) * 0.03 + 2.0)
    elif args.cmd == "ping":
        line = f"ping {args.id}"
    elif args.cmd == "change-id":
        line = f"id {args.old_id} {args.new_id}"
    elif args.cmd == "move":
        if len(args.ids) == 1:
            line = f"move {args.ids[0]} {args.deg} {args.speed} {args.acc}"
        else:
            id_csv = ",".join(str(i) for i in args.ids)
            line = f"sync {id_csv} {args.deg} {args.speed} {args.acc}"
    elif args.cmd == "pos":
        line = f"pos {args.id} {args.step} {args.speed} {args.acc}"
    elif args.cmd == "read":
        line = f"read {args.id}"
    elif args.cmd == "torque":
        val = 1 if args.state in ("on", "1") else 0
        line = f"torque {args.id} {val}"
    elif args.cmd == "zero":
        line = f"zero {args.id}"
    elif args.cmd == "raw":
        line = " ".join(args.text)
    else:
        sys.exit(1)

    sys.exit(send_command(port, line, timeout=timeout))


if __name__ == "__main__":
    main()
