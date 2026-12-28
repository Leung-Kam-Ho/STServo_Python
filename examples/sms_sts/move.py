#!/usr/bin/env python
"""Move one or more ST3215 / STS / SMS servos to a target angle (degrees) or raw step."""

import argparse
import sys
import time

from scservo_sdk import *
from stservo_python import get_baudrate, get_port


def deg_to_steps(deg: float, centered: bool = True) -> tuple[int, float]:
    """Convert degrees to ST3215 steps (0..4095).

    - Default (centered=True): maps -180°..+180° around midpoint step 2048
      (e.g. -10° -> step 1934, 0° -> step 2048, +10° -> step 2162).
    - centered=False (--0-360): wraps any angle modulo 360° into [0°, 360°)
      (e.g. 0° -> step 0, 180° -> step 2048, -10° -> 350° -> step 3982).
    """
    if centered:
        if not (-180.0 <= deg <= 180.0):
            sys.exit(f"Error: --deg must be between -180 and 180 (got {deg}). Use --0-360 for 0..360° mode.")
        steps = max(0, min(4095, round(2048 + (deg / 360.0) * 4096)))
        return steps, deg
    wrapped = deg % 360.0
    if deg >= 360.0 and wrapped == 0.0:
        return 4095, 360.0
    steps = min(4095, round((wrapped / 360.0) * 4096))
    return steps, wrapped


def steps_to_deg(steps: int, centered: bool = True) -> float:
    if centered:
        return ((steps - 2048) / 4096.0) * 360.0
    return (steps / 4096.0) * 360.0


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Move one or more ST3215 servos to a target angle (default: -180°..+180° centered at step 2048)."
    )
    parser.add_argument(
        "--ids",
        type=int,
        nargs="+",
        default=[1],
        help="Servo ID(s) to move (default: 1). Example: --ids 1 2 3",
    )
    target = parser.add_mutually_exclusive_group(required=True)
    target.add_argument(
        "--deg",
        type=float,
        help="Target angle in degrees (default: -180..+180 centered at step 2048)",
    )
    target.add_argument("--pos", type=int, help="Target raw step position (0 to 4095)")
    parser.add_argument(
        "--0-360",
        dest="zero_to_360",
        action="store_true",
        help="Use 0°..360° mode (0° = step 0) instead of default centered (-180°..+180°) mode",
    )
    parser.add_argument(
        "--rel",
        action="store_true",
        help="Move relative to each servo's current position (e.g. --rel --deg -10)",
    )
    parser.add_argument("--speed", type=int, default=1500, help="Moving speed in steps/s (default: 1500)")
    parser.add_argument("--acc", type=int, default=50, help="Acceleration 0-254 (default: 50)")
    parser.add_argument("--wait", action="store_true", help="Wait until all servos stop moving and print final positions")
    args = parser.parse_args()

    centered = not args.zero_to_360

    for sid in args.ids:
        if not (0 <= sid <= 252):
            sys.exit(f"Error: servo ID must be 0..252 (got {sid}).")

    port_name = get_port()
    baudrate = get_baudrate(1000000)

    port_handler = PortHandler(port_name)
    packet_handler = sms_sts(port_handler)

    if not port_handler.openPort():
        sys.exit(f"Failed to open port ({port_name})")
    if not port_handler.setBaudRate(baudrate):
        port_handler.closePort()
        sys.exit(f"Failed to set baudrate ({baudrate})")

    try:
        targets: dict[int, int] = {}
        if args.rel:
            delta_steps = round((args.deg / 360.0) * 4096) if args.deg is not None else args.pos
            for sid in args.ids:
                cur_pos, comm_result, error = packet_handler.ReadPos(sid)
                if comm_result != COMM_SUCCESS:
                    sys.exit(f"[ID:{sid:03d}] Failed to read current position: {packet_handler.getTxRxResult(comm_result)}")
                new_pos = max(0, min(4095, cur_pos + delta_steps))
                targets[sid] = new_pos
                print(
                    f"[ID:{sid:03d}] Relative move {delta_steps:+d} steps "
                    f"({cur_pos} -> {new_pos}, {steps_to_deg(cur_pos, centered):+.1f}° -> {steps_to_deg(new_pos, centered):+.1f}°)"
                )
        else:
            if args.deg is not None:
                goal_pos, effective_deg = deg_to_steps(args.deg, centered=centered)
                if centered:
                    label = f"{effective_deg:+.1f}° (step {goal_pos})"
                elif args.deg != effective_deg:
                    label = f"{args.deg:.1f}° -> {effective_deg:.1f}° (step {goal_pos})"
                else:
                    label = f"{effective_deg:.1f}° (step {goal_pos})"
            else:
                if not (0 <= args.pos <= 4095):
                    sys.exit(f"Error: --pos must be 0..4095 (got {args.pos}).")
                goal_pos = args.pos
                label = f"{steps_to_deg(goal_pos, centered):+.1f}° (step {goal_pos})"

            for sid in args.ids:
                targets[sid] = goal_pos
            print(f"Moving ID(s) {args.ids} -> {label} [speed={args.speed}, acc={args.acc}]")

        if len(args.ids) == 1:
            sid = args.ids[0]
            comm_result, error = packet_handler.WritePosEx(sid, targets[sid], args.speed, args.acc)
            if comm_result != COMM_SUCCESS:
                sys.exit(f"[ID:{sid:03d}] {packet_handler.getTxRxResult(comm_result)}")
            if error != 0:
                print(f"[ID:{sid:03d}] {packet_handler.getRxPacketError(error)}")
        else:
            for sid in args.ids:
                if not packet_handler.SyncWritePosEx(sid, targets[sid], args.speed, args.acc):
                    sys.exit(f"[ID:{sid:03d}] SyncWritePosEx addParam failed")
            comm_result = packet_handler.groupSyncWrite.txPacket()
            packet_handler.groupSyncWrite.clearParam()
            if comm_result != COMM_SUCCESS:
                sys.exit(packet_handler.getTxRxResult(comm_result))

        if args.wait:
            time.sleep(0.05)
            deadline = time.monotonic() + 10.0
            while time.monotonic() < deadline:
                any_moving = False
                readings = []
                for sid in args.ids:
                    pos, spd, comm_result, error = packet_handler.ReadPosSpeed(sid)
                    moving, mov_result, _ = packet_handler.ReadMoving(sid)
                    if comm_result == COMM_SUCCESS:
                        readings.append(
                            f"ID:{sid:03d} pos={pos} ({steps_to_deg(pos, centered):+.1f}°) spd={spd}"
                        )
                    else:
                        readings.append(f"ID:{sid:03d} read err")
                    if mov_result == COMM_SUCCESS and moving == 1:
                        any_moving = True
                print(" | ".join(readings))
                if not any_moving:
                    break
                time.sleep(0.1)
    finally:
        port_handler.closePort()


if __name__ == "__main__":
    main()
