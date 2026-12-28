# STServo Python SDK

Python SDK and example scripts for Feetech / Waveshare serial bus servos (**ST3215 / ST3020 / ST3025** via `sms_sts`, and **SC15 / SC09** via `scscl`), packaged with `uv`.

## Project Structure

```text
STServo_Python/
├── .env                   # Local serial device config (gitignored)
├── .env.example           # Template for .env
├── pyproject.toml
├── src/
│   ├── scservo_sdk/       # Primary SDK (used by all examples)
│   ├── STservo_sdk/       # Alternative ST-named SDK variant
│   └── stservo_python/    # CLI utilities & .env config loader
└── examples/
    ├── list_ports.py      # Standalone serial port discovery script
    ├── sms_sts/           # Examples for ST3215 / STS / SMS servos
    └── scscl/             # Examples for SCSCL servos
```

## Setup

1. Install dependencies:
   ```bash
   uv sync
   ```
2. Find your serial port:
   ```bash
   uv run list-ports --usb-only
   ```
3. Set your device once in `.env` (copy from `.env.example` if needed):
   ```dotenv
   STSERVO_PORT=/dev/cu.usbserial-XXXX
   STSERVO_BAUDRATE=1000000
   # Set true when bridging TX/RX on a 4-pin USB-TTL adapter with a resistor or Schottky diode
   STSERVO_HALF_DUPLEX_ECHO=true
   ```
   All example scripts automatically read `STSERVO_PORT` and `STSERVO_BAUDRATE` from `.env`. You can also override them per-command from your shell:
   ```bash
   STSERVO_PORT=/dev/cu.usbserial-1410 uv run python examples/sms_sts/ping.py
   ```

## Commands

### 1. List Serial Devices

Find your servo controller's serial port before running any servo script (on macOS, typically `/dev/cu.usbserial-*` or `/dev/cu.usbmodem*`):

```bash
# List all serial ports (with description, manufacturer, VID:PID, serial number)
uv run list-ports

# Show only USB serial devices (hides Bluetooth / debug console)
uv run list-ports --usb-only

# Equivalent CLI alias / standalone script
uv run stservo-python
uv run stservo-python --usb-only
uv run python examples/list_ports.py
uv run python examples/list_ports.py --usb-only
```

### 2. ST3215 / STS / SMS Examples (`examples/sms_sts/`)

> All scripts read `STSERVO_PORT` and `STSERVO_BAUDRATE` from `.env` automatically (adjust `SCS_ID` inside a script only if your servo uses a different ID).

| Command | Description |
| --- | --- |
| `uv run python examples/sms_sts/ping.py` | Ping a servo (default `--id 1`), or pass `--id N` / `--scan` to scan IDs `0..252` |
| `uv run python examples/sms_sts/move.py --ids 1 --deg 0` | Move one or more servos to an angle (default `-180°..+180°` centered at step `2048`; supports `--0-360`, `--rel`, `--ids 1 2 3`, `--wait`) |
| `uv run python examples/sms_sts/read.py` | Continuously read a servo's present position and speed |
| `uv run python examples/sms_sts/write.py` | Move a single servo back and forth between min and max positions |
| `uv run python examples/sms_sts/read_write.py` | Move a servo to a target position while polling present position, speed, and moving status |
| `uv run python examples/sms_sts/reg_write.py` | Queue position commands across multiple servos and trigger them together with `RegAction` |
| `uv run python examples/sms_sts/sync_read.py` | Synchronously read position and speed from multiple servos |
| `uv run python examples/sms_sts/sync_write.py` | Synchronously write target position, speed, and acceleration to multiple servos |
| `uv run python examples/sms_sts/sync_read_write.py` | Combined sync write + sync read across multiple servos |
| `uv run python examples/sms_sts/wheel.py` | Switch a servo into continuous rotation (wheel) mode |
| `uv run python examples/sms_sts/change_id.py --from 1 --to 2` | Unlock EPROM, change a servo's ID, re-lock EPROM, and verify via ping |

### 3. SCSCL Examples (`examples/scscl/`)

For SC15 / SC09 series servos:

| Command | Description |
| --- | --- |
| `uv run python examples/scscl/ping.py` | Ping an SCSCL servo and print its model number |
| `uv run python examples/scscl/read.py` | Read present position and speed |
| `uv run python examples/scscl/write.py` | Move a single servo between target positions |
| `uv run python examples/scscl/read_write.py` | Write target position and poll feedback until motion completes |
| `uv run python examples/scscl/reg_write.py` | Buffered multi-servo write triggered with `RegAction` |
| `uv run python examples/scscl/sync_write.py` | Synchronous multi-servo position write |
| `uv run python examples/scscl/wheel.py` | Continuous rotation (wheel/PWM) mode |
| `uv run python examples/scscl/change_id.py` | Unlock EPROM and change a servo's ID |

### 4. ESP32-S3 / XIAO ESP32C3 Single-Pin USB Bridge (`examples/esp32_s3/` & `examples/xiao_esp32c3/`)

Flash the sketch for your board:
- **ESP32-S3 N16R8:** [examples/esp32_s3/st3215_esp32s3/st3215_esp32s3.ino](examples/esp32_s3/st3215_esp32s3/st3215_esp32s3.ino) — wire `GPIO 17` → ST3215 `S`, common `GND`, external `12V` PSU → `V`.
- **Seeed Studio XIAO ESP32C3:** [examples/xiao_esp32c3/st3215_xiao_esp32c3/st3215_xiao_esp32c3.ino](examples/xiao_esp32c3/st3215_xiao_esp32c3/st3215_xiao_esp32c3.ino) — wire **`D6` (`TX` / `GPIO 21`)** → ST3215 `S`, common `GND`, external `12V` PSU → `V`.

Both boards speak the exact same USB protocol. Set `ESP32_PORT=/dev/cu.usbmodemXXXX` in `.env` (or pass `--port`), then control servos from your Mac terminal or Arduino Serial Monitor (`115200` baud):

| Command | Description |
| --- | --- |
| `uv run python examples/esp32_s3/cli.py shell` | Persistent low-latency interactive session (keeps USB open for `< 2 ms` commands) |
| `uv run python examples/esp32_s3/cli.py scan` | Scan servo IDs `0..20` (add `--start 0 --end 252` for full scan) |
| `uv run python examples/esp32_s3/cli.py ping 1` | Ping servo ID `1` and print model number |
| `uv run python examples/esp32_s3/cli.py change-id --from 1 --to 2` | Change a servo's ID (unlocks & re-locks EPROM + verifies) |
| `uv run python examples/esp32_s3/cli.py move --ids 1 --deg -10` | Move servo ID `1` to centered angle (`-180°..+180°`, `0° = step 2048`; `--speed 0 --acc 0` = max) |
| `uv run python examples/esp32_s3/cli.py sync 1:10 2:-20 3:45 --speed 0 --acc 0` | Move multiple chained servos to **individual** angles simultaneously in one `0.32 ms` packet |
| `uv run python examples/esp32_s3/cli.py pos --id 1 --step 2048` | Move servo to a raw step (`0..4095`) |
| `uv run python examples/esp32_s3/cli.py read 1 2 3` | Read live position, degrees, speed, load, voltage, temp, and current for one or more IDs |
| `uv run python examples/esp32_s3/cli.py torque 1 off` | Disable (`off`) or enable (`on`) servo torque |
| `uv run python examples/esp32_s3/cli.py zero 1` | Calibrate current shaft position as `0°` (step `2048`) |
| `uv run python examples/esp32_s3/cli.py stress --ids 1 2 3 --count 50` | Run repeated `ping` + `read` reliability & latency stress test across chained servos |

For high-frequency Python control loops without spawning CLI processes:

```python
from stservo_python import ESP32ServoClient

with ESP32ServoClient() as bus:
    bus.sync({1: 10, 2: -20, 3: 45}, speed=0, acc=0)
    print(bus.read(1, 2, 3))
```

## Using the SDK in Your Own Code

```python
from scservo_sdk import PortHandler, sms_sts, COMM_SUCCESS
from stservo_python import get_baudrate, get_port

port = PortHandler(get_port())
servo = sms_sts(port)

if not port.openPort() or not port.setBaudRate(get_baudrate()):
    raise RuntimeError("Failed to open serial port")

model_number, comm_result, error = servo.ping(1)
if comm_result == COMM_SUCCESS:
    print(f"Found servo model: {model_number}")

port.closePort()
```
