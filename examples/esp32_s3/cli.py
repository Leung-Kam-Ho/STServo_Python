#!/usr/bin/env python
"""Send ST3215 commands from your Mac to the ESP32-S3 controller over USB Serial.

Uses ESP32_PORT (or falls back to STSERVO_PORT) from .env, or pass --port.
For instant (<2 ms) multi-command control without re-opening USB, run `cli.py shell`
or import `ESP32ServoClient` from `stservo_python`.
"""

import argparse
import sys
import time

from stservo_python import ESP32ServoClient, ESP32ServoError


def run_shell(client: ESP32ServoClient) -> int:
    print(f"Connected to ESP32-S3 on {client.port} (persistent low-latency session).")
    print("Type commands like: sync 1:10 2:-20 3:45 0 0 | read 1,2,3 | scan | help | quit")
    while True:
        try:
            line = input("esp32> ").strip()
        except (EOFError, KeyboardInterrupt):
            print()
            return 0
        if not line:
            continue
        if line.lower() in ("quit", "exit", "q"):
            return 0
        t0 = time.perf_counter()
        try:
            timeout = 10.0 if line.lower().startswith("scan") else 5.0
            lines = client.send(line, timeout=timeout)
            dt_ms = (time.perf_counter() - t0) * 1000.0
            for out in lines:
                print(out)
            print(f"OK ({dt_ms:.1f} ms)")
        except ESP32ServoError as exc:
            print(exc, file=sys.stderr)


def run_stress(client: ESP32ServoClient, ids: list[int], count: int, mode: str) -> int:
    print(f"Stress testing IDs {ids} ({count} iterations, mode={mode}) on {client.port}...")
    ping_ok = ping_fail = 0
    read_ok = read_fail = 0
    ping_times: list[float] = []
    read_times: list[float] = []
    per_id_fail: dict[int, int] = {sid: 0 for sid in ids}

    for i in range(1, count + 1):
        if mode in ("ping", "both"):
            for sid in ids:
                t0 = time.perf_counter()
                try:
                    client.ping(sid)
                    ping_ok += 1
                    ping_times.append((time.perf_counter() - t0) * 1000.0)
                except ESP32ServoError as exc:
                    ping_fail += 1
                    per_id_fail[sid] += 1
                    print(f"[iter {i}/{count}] ping ID {sid} FAILED: {exc}", file=sys.stderr)

        if mode in ("read", "both"):
            t0 = time.perf_counter()
            try:
                client.read(*ids)
                read_ok += 1
                read_times.append((time.perf_counter() - t0) * 1000.0)
            except ESP32ServoError as exc:
                read_fail += 1
                print(f"[iter {i}/{count}] read {ids} FAILED: {exc}", file=sys.stderr)

    def fmt_stats(samples: list[float]) -> str:
        if not samples:
            return "n/a"
        return f"min={min(samples):.2f}ms avg={sum(samples)/len(samples):.2f}ms max={max(samples):.2f}ms"

    print("\n--- Stress Test Summary ---")
    if mode in ("ping", "both"):
        print(f"Ping: {ping_ok}/{ping_ok + ping_fail} ok ({ping_fail} failed) | {fmt_stats(ping_times)}")
    if mode in ("read", "both"):
        print(f"Read: {read_ok}/{read_ok + read_fail} ok ({read_fail} failed) | {fmt_stats(read_times)}")
    if any(per_id_fail.values()):
        print(f"Ping failures per ID: {per_id_fail}")

    return 0 if (ping_fail == 0 and read_fail == 0) else 1


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Control ST3215 servos through an ESP32-S3 connected over USB."
    )
    parser.add_argument("--port", help="ESP32-S3 serial port (overrides ESP32_PORT in .env)")
    sub = parser.add_subparsers(dest="cmd", required=True)

    sub.add_parser("shell", help="Open a persistent low-latency interactive session (zero reconnect delay)")

    p_scan = sub.add_parser("scan", help="Scan servo IDs on the ESP32-S3 bus")
    p_scan.add_argument("--start", type=int, default=0, help="Start ID (default: 0)")
    p_scan.add_argument("--end", type=int, default=20, help="End ID (default: 20)")

    p_ping = sub.add_parser("ping", help="Ping a servo ID")
    p_ping.add_argument("id", type=int, help="Servo ID (0-252)")

    p_id = sub.add_parser("change-id", help="Change a servo's ID (unlocks & re-locks EPROM)")
    p_id.add_argument("--from", dest="old_id", type=int, required=True, help="Current ID")
    p_id.add_argument("--to", dest="new_id", type=int, required=True, help="New ID")

    p_move = sub.add_parser("move", help="Move one or more servos to the same centered angle (-180..+180)")
    p_move.add_argument("--ids", type=int, nargs="+", default=[1], help="Servo ID(s), e.g. --ids 1 2 3")
    p_move.add_argument("--deg", type=float, required=True, help="Centered angle in degrees (-180..+180)")
    p_move.add_argument("--speed", type=int, default=1500, help="Speed in steps/s (0=max, default: 1500)")
    p_move.add_argument("--acc", type=int, default=50, help="Acceleration 0-254 (0=instant, default: 50)")

    p_sync = sub.add_parser("sync", help="Move multiple servos to individual angles in one packet (e.g. 1:10 2:-20 3:45)")
    p_sync.add_argument("targets", nargs="+", help="id:deg pairs, e.g. 1:10 2:-20 3:45")
    p_sync.add_argument("--speed", type=int, default=1500, help="Speed in steps/s (0=max, default: 1500)")
    p_sync.add_argument("--acc", type=int, default=50, help="Acceleration 0-254 (0=instant, default: 50)")

    p_pos = sub.add_parser("pos", help="Move a servo to a raw step (0..4095)")
    p_pos.add_argument("--id", type=int, default=1, help="Servo ID (default: 1)")
    p_pos.add_argument("--step", type=int, required=True, help="Raw step (0..4095)")
    p_pos.add_argument("--speed", type=int, default=1500, help="Speed in steps/s (0=max, default: 1500)")
    p_pos.add_argument("--acc", type=int, default=50, help="Acceleration 0-254 (0=instant, default: 50)")

    p_read = sub.add_parser("read", help="Read live telemetry from one or more servos")
    p_read.add_argument("ids", type=int, nargs="*", default=[1], help="Servo ID(s) (default: 1)")

    p_torque = sub.add_parser("torque", help="Enable or disable servo torque")
    p_torque.add_argument("id", type=int, help="Servo ID")
    p_torque.add_argument("state", choices=["on", "off", "1", "0"], help="on/1 or off/0")

    p_zero = sub.add_parser("zero", help="Calibrate current shaft angle as 0° (step 2048)")
    p_zero.add_argument("id", type=int, help="Servo ID")

    p_raw = sub.add_parser("raw", help="Send a raw command string directly to the ESP32-S3")
    p_raw.add_argument("text", nargs="+", help="Command words, e.g. help")

    p_stress = sub.add_parser("stress", help="Run repeated ping/read stress test across chained servos")
    p_stress.add_argument("--ids", type=int, nargs="+", default=[1, 2, 3], help="Servo IDs (default: 1 2 3)")
    p_stress.add_argument("--count", type=int, default=50, help="Number of iterations (default: 50)")
    p_stress.add_argument("--mode", choices=["ping", "read", "both"], default="both", help="What to test (default: both)")

    args = parser.parse_args()

    try:
        with ESP32ServoClient(port=args.port) as client:
            if args.cmd == "shell":
                sys.exit(run_shell(client))
            if args.cmd == "stress":
                sys.exit(run_stress(client, args.ids, args.count, args.mode))

            if args.cmd == "scan":
                lines = client.scan(args.start, args.end)
            elif args.cmd == "ping":
                lines = client.ping(args.id)
            elif args.cmd == "change-id":
                lines = client.change_id(args.old_id, args.new_id)
            elif args.cmd == "move":
                if len(args.ids) == 1:
                    lines = client.move(args.ids[0], args.deg, args.speed, args.acc)
                else:
                    lines = client.sync([(sid, args.deg) for sid in args.ids], args.speed, args.acc)
            elif args.cmd == "sync":
                pairs: list[tuple[int, float]] = []
                for item in args.targets:
                    if ":" not in item:
                        sys.exit(f"Error: expected id:deg pair (got {item!r}), e.g. 1:10 2:-20 3:45")
                    sid_s, deg_s = item.split(":", 1)
                    pairs.append((int(sid_s), float(deg_s)))
                lines = client.sync(pairs, args.speed, args.acc)
            elif args.cmd == "pos":
                lines = client.pos(args.id, args.step, args.speed, args.acc)
            elif args.cmd == "read":
                lines = client.read(*args.ids)
            elif args.cmd == "torque":
                lines = client.torque(args.id, args.state in ("on", "1"))
            elif args.cmd == "zero":
                lines = client.zero(args.id)
            elif args.cmd == "raw":
                lines = client.send(" ".join(args.text))
            else:
                sys.exit(1)

            for out in lines:
                print(out)
    except ESP32ServoError as exc:
        print(exc, file=sys.stderr)
        sys.exit(1)


if __name__ == "__main__":
    main()
