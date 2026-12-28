#!/usr/bin/env python
"""Change an ST/STS/SMS servo's ID safely via CLI flags."""

import argparse
import sys

from scservo_sdk import *
from stservo_python import get_baudrate, get_port

parser = argparse.ArgumentParser(description="Change an ST3215 / STS / SMS servo ID.")
parser.add_argument("--from", dest="old_id", type=int, required=True, help="Current servo ID (0-252)")
parser.add_argument("--to", dest="new_id", type=int, required=True, help="New servo ID (0-252)")
args = parser.parse_args()

if not (0 <= args.old_id <= 252) or not (0 <= args.new_id <= 252):
    sys.exit("Error: Servo IDs must be between 0 and 252.")
if args.old_id == args.new_id:
    sys.exit(f"Servo is already ID {args.old_id}.")

SCS_ID = args.old_id
NEW_ID = args.new_id
BAUDRATE = get_baudrate(1000000)
DEVICENAME = get_port()

portHandler = PortHandler(DEVICENAME)
packetHandler = sms_sts(portHandler)

if not portHandler.openPort():
    sys.exit(f"Failed to open the port ({DEVICENAME})")
if not portHandler.setBaudRate(BAUDRATE):
    portHandler.closePort()
    sys.exit(f"Failed to set the baudrate ({BAUDRATE})")

try:
    # 1. Verify current servo responds
    model, comm_result, error = packetHandler.ping(SCS_ID)
    if comm_result != COMM_SUCCESS:
        sys.exit(f"Could not reach servo ID {SCS_ID}: {packetHandler.getTxRxResult(comm_result)}")
    print(f"Found servo ID {SCS_ID} (model {model}). Changing ID -> {NEW_ID}...")

    # 2. Unlock EPROM on old ID
    comm_result, error = packetHandler.unLockEprom(SCS_ID)
    if comm_result != COMM_SUCCESS:
        sys.exit(f"Failed to unlock EPROM: {packetHandler.getTxRxResult(comm_result)}")
    if error != 0:
        print(packetHandler.getRxPacketError(error))

    # 3. Write new ID to SMS_STS_ID (register 5)
    comm_result, error = packetHandler.write1ByteTxRx(SCS_ID, SMS_STS_ID, NEW_ID)
    if comm_result != COMM_SUCCESS:
        sys.exit(f"Failed to write new ID: {packetHandler.getTxRxResult(comm_result)}")
    if error != 0:
        print(packetHandler.getRxPacketError(error))

    # 4. Lock EPROM using the NEW ID
    comm_result, error = packetHandler.LockEprom(NEW_ID)
    if comm_result != COMM_SUCCESS:
        print(f"Warning: failed to lock EPROM on ID {NEW_ID}: {packetHandler.getTxRxResult(comm_result)}")

    # 5. Verify servo now responds at NEW_ID
    model, comm_result, error = packetHandler.ping(NEW_ID)
    if comm_result != COMM_SUCCESS:
        sys.exit(f"ID write sent, but ping on new ID {NEW_ID} failed: {packetHandler.getTxRxResult(comm_result)}")

    print(f"Succeeded! Servo ID changed {SCS_ID} -> {NEW_ID} (verified model {model}).")
finally:
    portHandler.closePort()