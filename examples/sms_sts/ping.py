#!/usr/bin/env python
#
# *********     Ping Example      *********
#
#
# Available ST Servo model on this example : All models using Protocol STS/SMS
#

import argparse
import sys

from scservo_sdk import *                   # Uses SC Servo SDK library
from stservo_python import get_baudrate, get_port

parser = argparse.ArgumentParser(description="Ping an ST/STS/SMS servo or scan for connected IDs.")
parser.add_argument("--id", type=int, default=1, help="Servo ID to ping (0-252, default: 1)")
parser.add_argument("--scan", action="store_true", help="Scan a range of servo IDs instead of pinging one")
parser.add_argument("--start-id", type=int, default=0, help="Start ID for --scan (default: 0)")
parser.add_argument("--end-id", type=int, default=252, help="End ID for --scan (default: 252)")
args = parser.parse_args()

# Default setting
SCS_ID                  = args.id
BAUDRATE                = get_baudrate(1000000)
DEVICENAME              = get_port()

# Initialize PortHandler and PacketHandler instances
portHandler = PortHandler(DEVICENAME)
packetHandler = sms_sts(portHandler)

# Open port
if portHandler.openPort():
    print(f"Succeeded to open the port ({DEVICENAME})")
else:
    print(f"Failed to open the port ({DEVICENAME})")
    sys.exit(1)

# Set port baudrate
if portHandler.setBaudRate(BAUDRATE):
    print(f"Succeeded to change the baudrate ({BAUDRATE})")
else:
    print(f"Failed to change the baudrate ({BAUDRATE})")
    portHandler.closePort()
    sys.exit(1)

if args.scan:
    print(f"Scanning servo IDs {args.start_id}..{args.end_id}...")
    found = 0
    for scs_id in range(args.start_id, args.end_id + 1):
        scs_model_number, scs_comm_result, scs_error = packetHandler.ping(scs_id)
        if scs_comm_result == COMM_SUCCESS:
            found += 1
            print(f"[ID:{scs_id:03d}] ping Succeeded. SC Servo model number : {scs_model_number}")
            if scs_error != 0:
                print(packetHandler.getRxPacketError(scs_error))
    if found == 0:
        print("No servos responded.")
else:
    scs_model_number, scs_comm_result, scs_error = packetHandler.ping(SCS_ID)
    if scs_comm_result != COMM_SUCCESS:
        print(f"[ID:{SCS_ID:03d}] {packetHandler.getTxRxResult(scs_comm_result)}")
    else:
        print(f"[ID:{SCS_ID:03d}] ping Succeeded. SC Servo model number : {scs_model_number}")
    if scs_error != 0:
        print(packetHandler.getRxPacketError(scs_error))

# Close port
portHandler.closePort()

