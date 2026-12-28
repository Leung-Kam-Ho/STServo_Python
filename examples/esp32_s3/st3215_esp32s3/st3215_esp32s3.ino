/*
 * ST3215 / ST3215-HS Single-Pin Half-Duplex Controller for ESP32-S3 N16R8
 *
 * Controls one or more daisy-chained ST3215 servos over a SINGLE GPIO pin (GPIO 17)
 * using ESP-IDF UART1 + GPIO matrix, and accepts interactive / CLI commands over USB Serial.
 *
 * Wiring:
 *   ESP32-S3 GPIO 17  --->  ST3215 S (Signal / White)
 *   ESP32-S3 GND      --->  PSU GND (-)  --->  ST3215 G (Ground / Black)
 *   PSU V+ (12V)      --->  ST3215 V (Power / Red)  [Keep 12V away from ESP32-S3!]
 *
 * Arduino IDE settings:
 *   Board: "ESP32S3 Dev Module"
 *   USB CDC On Boot: "Enabled" (when using the left/native USB port; optional on right COM port)
 *   Serial Monitor: 115200 baud, Newline / Both NL & CR
 *
 * USB Serial Commands (centered degrees: -180..+180 where 0 deg = step 2048):
 *   help                                 - Show commands
 *   scan [start] [end]                   - Scan servo IDs (default 0..20)
 *   ping <id>                            - Ping servo and print model number
 *   id <old_id> <new_id>                 - Change servo ID (unlocks & re-locks EPROM)
 *   move <id> <deg> [speed] [acc]        - Move servo to angle (-180..+180)
 *   pos <id> <step> [speed] [acc]        - Move servo to raw step (0..4095)
 *   sync <id1,id2,...> <deg> [spd] [acc] - Move multiple servos together to angle
 *   read <id>                            - Read pos, deg, speed, load, V, temp, mA
 *   torque <id> <0|1>                    - Disable (0) or enable (1) torque
 *   zero <id>                            - Set current shaft position as 0 deg (step 2048)
 *   baud <rate>                          - Change servo bus baud rate (default 1000000)
 */

#include <Arduino.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include "driver/uart.h"
#include "driver/gpio.h"
#include "esp_rom_gpio.h"
#include "soc/gpio_sig_map.h"
#include "soc/gpio_struct.h"

static constexpr uart_port_t SERVO_UART = UART_NUM_1;
static constexpr gpio_num_t  SERVO_PIN  = GPIO_NUM_17; // Free GPIO on ESP32-S3 N16R8
static constexpr int         DEFAULT_SERVO_BAUD = 1000000;

static constexpr uint8_t BROADCAST_ID    = 0xFE;
static constexpr uint8_t INST_PING       = 0x01;
static constexpr uint8_t INST_READ       = 0x02;
static constexpr uint8_t INST_WRITE      = 0x03;
static constexpr uint8_t INST_SYNC_WRITE = 0x83;

static constexpr uint8_t REG_MODEL_L       = 3;
static constexpr uint8_t REG_ID            = 5;
static constexpr uint8_t REG_TORQUE_ENABLE = 40;
static constexpr uint8_t REG_ACC           = 41;
static constexpr uint8_t REG_LOCK          = 55;
static constexpr uint8_t REG_PRESENT_POS   = 56; // 56..70 = 15 bytes

static char cmdBuf[160];
static size_t cmdLen = 0;

// -------------------- Low-Level Single-Pin UART1 --------------------

void initSingleWireUart(int baud = DEFAULT_SERVO_BAUD) {
  uart_config_t cfg = {};
  cfg.baud_rate           = baud;
  cfg.data_bits           = UART_DATA_8_BITS;
  cfg.parity              = UART_PARITY_DISABLE;
  cfg.stop_bits           = UART_STOP_BITS_1;
  cfg.flow_ctrl           = UART_HW_FLOWCTRL_DISABLE;
  cfg.rx_flow_ctrl_thresh = 0;
  cfg.source_clk          = UART_SCLK_DEFAULT;

  ESP_ERROR_CHECK(uart_driver_install(SERVO_UART, 512, 0, 0, nullptr, 0));
  ESP_ERROR_CHECK(uart_param_config(SERVO_UART, &cfg));

  gpio_reset_pin(SERVO_PIN);
  gpio_set_pull_mode(SERVO_PIN, GPIO_PULLUP_ONLY);
  gpio_set_direction(SERVO_PIN, GPIO_MODE_INPUT);

  esp_rom_gpio_connect_out_signal(SERVO_PIN, U1TXD_OUT_IDX, false, false);
  esp_rom_gpio_connect_in_signal(SERVO_PIN, U1RXD_IN_IDX, false);

  // CRITICAL on ESP32-S3: set oen_sel=1 so GPIO.enable controls Output Enable
  // instead of UART1 forcing GPIO 17 permanently in push-pull output mode!
  GPIO.func_out_sel_cfg[SERVO_PIN].oen_sel = 1;
  GPIO.enable_w1tc = (1UL << SERVO_PIN); // Start tri-stated (RX listening)
}

uint8_t calcChecksum(const uint8_t* pkt, size_t len) {
  uint32_t sum = 0;
  for (size_t i = 2; i < len - 1; ++i) sum += pkt[i];
  return static_cast<uint8_t>(~sum & 0xFF);
}

void txPacket(const uint8_t* pkt, size_t len) {
  uart_flush_input(SERVO_UART);

  // Enable push-pull TX driver for the duration of the packet, then immediately tri-state
  GPIO.enable_w1ts = (1UL << SERVO_PIN);
  uart_write_bytes(SERVO_UART, reinterpret_cast<const char*>(pkt), len);
  uart_wait_tx_done(SERVO_UART, pdMS_TO_TICKS(10));
  GPIO.enable_w1tc = (1UL << SERVO_PIN);

  // Discard exact self-echoed TX bytes (input buffer stays enabled so no 0x00 BREAK glitch)
  size_t echoed = 0;
  uint32_t start = micros();
  while (echoed < len && (micros() - start) < 4000) {
    uint8_t b = 0;
    if (uart_read_bytes(SERVO_UART, &b, 1, 0) == 1) {
      ++echoed;
    }
  }
}

size_t rxPacket(uint8_t* buf, size_t maxLen, uint32_t timeoutMs = 20) {
  uint32_t start = millis();
  size_t idx = 0, expectedLen = 0;

  while (millis() - start < timeoutMs) {
    uint8_t b = 0;
    if (uart_read_bytes(SERVO_UART, &b, 1, pdMS_TO_TICKS(1)) <= 0) continue;

    if (idx == 0) { if (b == 0xFF) buf[idx++] = b; continue; }
    if (idx == 1) { if (b == 0xFF) buf[idx++] = b; else idx = 0; continue; }
    if (idx >= maxLen) break;

    buf[idx++] = b;
    if (idx == 4) {
      expectedLen = static_cast<size_t>(buf[3]) + 4;
      if (expectedLen < 6 || expectedLen > maxLen) {
        idx = 0; expectedLen = 0;
        continue;
      }
    }
    if (expectedLen > 0 && idx == expectedLen) {
      return (buf[expectedLen - 1] == calcChecksum(buf, expectedLen)) ? expectedLen : 0;
    }
  }
  return 0;
}

// -------------------- ST3215 Protocol Helpers --------------------

bool pingServo(uint8_t id, uint8_t* outErr = nullptr) {
  uint8_t tx[6] = {0xFF, 0xFF, id, 0x02, INST_PING, 0x00};
  tx[5] = calcChecksum(tx, sizeof(tx));
  txPacket(tx, sizeof(tx));

  uint8_t rx[16];
  size_t n = rxPacket(rx, sizeof(rx), 15);
  if (n >= 6 && rx[2] == id) {
    if (outErr) *outErr = rx[4];
    return true;
  }
  return false;
}

bool readRegisters(uint8_t id, uint8_t addr, uint8_t count, uint8_t* outData, uint8_t* outErr = nullptr) {
  uint8_t tx[8] = {0xFF, 0xFF, id, 0x04, INST_READ, addr, count, 0x00};
  tx[7] = calcChecksum(tx, sizeof(tx));
  txPacket(tx, sizeof(tx));

  uint8_t rx[64];
  size_t n = rxPacket(rx, sizeof(rx), 25);
  if (n == static_cast<size_t>(count + 6) && rx[2] == id) {
    if (outErr) *outErr = rx[4];
    memcpy(outData, &rx[5], count);
    return true;
  }
  return false;
}

bool writeReg1(uint8_t id, uint8_t addr, uint8_t val, uint8_t* outErr = nullptr) {
  uint8_t tx[8] = {0xFF, 0xFF, id, 0x04, INST_WRITE, addr, val, 0x00};
  tx[7] = calcChecksum(tx, sizeof(tx));
  txPacket(tx, sizeof(tx));

  uint8_t rx[16];
  size_t n = rxPacket(rx, sizeof(rx), 20);
  if (n >= 6 && rx[2] == id) {
    if (outErr) *outErr = rx[4];
    return true;
  }
  return false;
}

bool writePosEx(uint8_t id, uint16_t position, uint16_t speed = 1500, uint8_t acc = 50, uint8_t* outErr = nullptr) {
  uint8_t tx[14] = {
    0xFF, 0xFF, id, 0x0A, INST_WRITE, REG_ACC,
    acc,
    static_cast<uint8_t>(position & 0xFF),
    static_cast<uint8_t>((position >> 8) & 0xFF),
    0x00, 0x00,
    static_cast<uint8_t>(speed & 0xFF),
    static_cast<uint8_t>((speed >> 8) & 0xFF),
    0x00
  };
  tx[13] = calcChecksum(tx, sizeof(tx));
  txPacket(tx, sizeof(tx));

  uint8_t rx[16];
  size_t n = rxPacket(rx, sizeof(rx), 20);
  if (n >= 6 && rx[2] == id) {
    if (outErr) *outErr = rx[4];
    return true;
  }
  return false;
}

bool syncWritePosEx(const uint8_t* ids, size_t count, uint16_t position, uint16_t speed = 1500, uint8_t acc = 50) {
  if (count == 0 || count > 20) return false;
  uint8_t tx[8 + 20 * 8];
  size_t totalLen = 8 + count * 8;
  tx[0] = 0xFF;
  tx[1] = 0xFF;
  tx[2] = BROADCAST_ID;
  tx[3] = static_cast<uint8_t>(4 + count * 8);
  tx[4] = INST_SYNC_WRITE;
  tx[5] = REG_ACC;
  tx[6] = 7; // data bytes per servo

  size_t p = 7;
  for (size_t i = 0; i < count; ++i) {
    tx[p++] = ids[i];
    tx[p++] = acc;
    tx[p++] = static_cast<uint8_t>(position & 0xFF);
    tx[p++] = static_cast<uint8_t>((position >> 8) & 0xFF);
    tx[p++] = 0x00;
    tx[p++] = 0x00;
    tx[p++] = static_cast<uint8_t>(speed & 0xFF);
    tx[p++] = static_cast<uint8_t>((speed >> 8) & 0xFF);
  }
  tx[totalLen - 1] = calcChecksum(tx, totalLen);
  txPacket(tx, totalLen);
  return true;
}

bool readModel(uint8_t id, uint16_t* outModel) {
  uint8_t buf[2] = {0, 0};
  if (!readRegisters(id, REG_MODEL_L, 2, buf)) return false;
  *outModel = static_cast<uint16_t>(buf[0] | (buf[1] << 8));
  return true;
}

int16_t decodeSignMagnitude(uint16_t raw, uint8_t signBit) {
  uint16_t mask = static_cast<uint16_t>(1U << signBit);
  return (raw & mask) ? -static_cast<int16_t>(raw & ~mask) : static_cast<int16_t>(raw);
}

int degToStepsCentered(float deg) {
  int steps = static_cast<int>(lroundf(2048.0f + (deg / 360.0f) * 4096.0f));
  if (steps < 0) steps = 0;
  if (steps > 4095) steps = 4095;
  return steps;
}

float stepsToDegCentered(int steps) {
  return ((steps - 2048) / 4096.0f) * 360.0f;
}

// -------------------- USB Serial Command Parser --------------------

void printHelp() {
  Serial.println("Commands (centered degrees: -180..+180, 0 deg = step 2048):");
  Serial.println("  scan [start] [end]                   - Scan servo IDs (default 0..20)");
  Serial.println("  ping <id>                            - Ping servo & print model number");
  Serial.println("  id <old_id> <new_id>                 - Change servo ID (0..252)");
  Serial.println("  move <id> <deg> [speed] [acc]        - Move servo to angle (-180..+180)");
  Serial.println("  pos <id> <step> [speed] [acc]        - Move servo to raw step (0..4095)");
  Serial.println("  sync <id1,id2,...> <deg> [spd] [acc] - Move chained servos together");
  Serial.println("  read <id>                            - Read live telemetry");
  Serial.println("  torque <id> <0|1>                    - Torque off (0) or on (1)");
  Serial.println("  zero <id>                            - Calibrate current position as 0 deg (2048)");
  Serial.println("  baud <rate>                          - Set servo bus baud rate");
  Serial.println("OK");
}

void handleCommand(char* line) {
  // Tokenize whitespace-separated args
  char* argv[8];
  int argc = 0;
  char* tok = strtok(line, " \t\r\n");
  while (tok && argc < 8) {
    argv[argc++] = tok;
    tok = strtok(nullptr, " \t\r\n");
  }
  if (argc == 0) return;

  const char* cmd = argv[0];

  if (strcasecmp(cmd, "help") == 0 || strcmp(cmd, "?") == 0) {
    printHelp();
    return;
  }

  if (strcasecmp(cmd, "scan") == 0) {
    int startId = (argc >= 2) ? atoi(argv[1]) : 0;
    int endId   = (argc >= 3) ? atoi(argv[2]) : 20;
    if (startId < 0 || endId > 252 || startId > endId) {
      Serial.println("ERR invalid ID range (0..252)");
      return;
    }
    Serial.printf("Scanning IDs %d..%d on GPIO%d...\n", startId, endId, static_cast<int>(SERVO_PIN));
    int found = 0;
    for (int id = startId; id <= endId; ++id) {
      uint8_t err = 0;
      if (pingServo(static_cast<uint8_t>(id), &err)) {
        uint16_t model = 0;
        readModel(static_cast<uint8_t>(id), &model);
        Serial.printf("FOUND ID=%d MODEL=%u ERR=0x%02X\n", id, model, err);
        ++found;
      }
    }
    Serial.printf("Scan complete: %d servo(s) found.\n", found);
    Serial.println("OK");
    return;
  }

  if (strcasecmp(cmd, "ping") == 0) {
    if (argc < 2) { Serial.println("ERR usage: ping <id>"); return; }
    int id = atoi(argv[1]);
    if (id < 0 || id > 252) { Serial.println("ERR ID must be 0..252"); return; }
    uint8_t err = 0;
    if (!pingServo(static_cast<uint8_t>(id), &err)) {
      Serial.printf("ERR no response from ID %d\n", id);
      return;
    }
    uint16_t model = 0;
    readModel(static_cast<uint8_t>(id), &model);
    Serial.printf("ID=%d MODEL=%u ERR=0x%02X\n", id, model, err);
    Serial.println("OK");
    return;
  }

  if (strcasecmp(cmd, "id") == 0) {
    if (argc < 3) { Serial.println("ERR usage: id <old_id> <new_id>"); return; }
    int oldId = atoi(argv[1]);
    int newId = atoi(argv[2]);
    if (oldId < 0 || oldId > 252 || newId < 0 || newId > 252) {
      Serial.println("ERR IDs must be 0..252");
      return;
    }
    if (oldId == newId) {
      Serial.println("ERR old_id and new_id are identical");
      return;
    }
    if (!pingServo(static_cast<uint8_t>(oldId))) {
      Serial.printf("ERR servo ID %d did not respond\n", oldId);
      return;
    }
    if (!writeReg1(static_cast<uint8_t>(oldId), REG_LOCK, 0)) {
      Serial.println("ERR failed to unlock EPROM");
      return;
    }
    delay(10);
    if (!writeReg1(static_cast<uint8_t>(oldId), REG_ID, static_cast<uint8_t>(newId))) {
      Serial.println("ERR failed to write new ID");
      return;
    }
    delay(10);
    writeReg1(static_cast<uint8_t>(newId), REG_LOCK, 1);
    delay(10);
    uint16_t model = 0;
    if (!pingServo(static_cast<uint8_t>(newId)) || !readModel(static_cast<uint8_t>(newId), &model)) {
      Serial.printf("ERR wrote ID %d but verification ping failed\n", newId);
      return;
    }
    Serial.printf("Changed ID %d -> %d (verified MODEL=%u)\n", oldId, newId, model);
    Serial.println("OK");
    return;
  }

  if (strcasecmp(cmd, "move") == 0) {
    if (argc < 3) { Serial.println("ERR usage: move <id> <deg> [speed] [acc]"); return; }
    int id = atoi(argv[1]);
    float deg = atof(argv[2]);
    int speed = (argc >= 4) ? atoi(argv[3]) : 1500;
    int acc   = (argc >= 5) ? atoi(argv[4]) : 50;
    if (id < 0 || id > 252) { Serial.println("ERR ID must be 0..252"); return; }
    if (deg < -180.0f || deg > 180.0f) { Serial.println("ERR deg must be -180..+180"); return; }
    int step = degToStepsCentered(deg);
    uint8_t err = 0;
    if (!writePosEx(static_cast<uint8_t>(id), static_cast<uint16_t>(step),
                    static_cast<uint16_t>(speed), static_cast<uint8_t>(acc), &err)) {
      Serial.printf("ERR no response from ID %d\n", id);
      return;
    }
    Serial.printf("Moved ID=%d -> %+.1f deg (step %d) [speed=%d acc=%d err=0x%02X]\n",
                  id, deg, step, speed, acc, err);
    Serial.println("OK");
    return;
  }

  if (strcasecmp(cmd, "pos") == 0) {
    if (argc < 3) { Serial.println("ERR usage: pos <id> <step> [speed] [acc]"); return; }
    int id = atoi(argv[1]);
    int step = atoi(argv[2]);
    int speed = (argc >= 4) ? atoi(argv[3]) : 1500;
    int acc   = (argc >= 5) ? atoi(argv[4]) : 50;
    if (id < 0 || id > 252) { Serial.println("ERR ID must be 0..252"); return; }
    if (step < 0 || step > 4095) { Serial.println("ERR step must be 0..4095"); return; }
    uint8_t err = 0;
    if (!writePosEx(static_cast<uint8_t>(id), static_cast<uint16_t>(step),
                    static_cast<uint16_t>(speed), static_cast<uint8_t>(acc), &err)) {
      Serial.printf("ERR no response from ID %d\n", id);
      return;
    }
    Serial.printf("Moved ID=%d -> step %d (%+.1f deg) [speed=%d acc=%d err=0x%02X]\n",
                  id, step, stepsToDegCentered(step), speed, acc, err);
    Serial.println("OK");
    return;
  }

  if (strcasecmp(cmd, "sync") == 0) {
    if (argc < 3) { Serial.println("ERR usage: sync <id1,id2,...> <deg> [speed] [acc]"); return; }
    uint8_t ids[20];
    size_t count = 0;
    char* p = argv[1];
    while (p && *p && count < 20) {
      int v = atoi(p);
      if (v < 0 || v > 252) { Serial.println("ERR ID must be 0..252"); return; }
      ids[count++] = static_cast<uint8_t>(v);
      char* comma = strchr(p, ',');
      p = comma ? (comma + 1) : nullptr;
    }
    if (count == 0) { Serial.println("ERR no valid IDs"); return; }
    float deg = atof(argv[2]);
    int speed = (argc >= 4) ? atoi(argv[3]) : 1500;
    int acc   = (argc >= 5) ? atoi(argv[4]) : 50;
    if (deg < -180.0f || deg > 180.0f) { Serial.println("ERR deg must be -180..+180"); return; }
    int step = degToStepsCentered(deg);
    syncWritePosEx(ids, count, static_cast<uint16_t>(step),
                   static_cast<uint16_t>(speed), static_cast<uint8_t>(acc));
    Serial.printf("Sync moved %u servo(s) -> %+.1f deg (step %d) [speed=%d acc=%d]\n",
                  static_cast<unsigned>(count), deg, step, speed, acc);
    Serial.println("OK");
    return;
  }

  if (strcasecmp(cmd, "read") == 0) {
    if (argc < 2) { Serial.println("ERR usage: read <id>"); return; }
    int id = atoi(argv[1]);
    if (id < 0 || id > 252) { Serial.println("ERR ID must be 0..252"); return; }
    uint8_t data[15];
    uint8_t err = 0;
    if (!readRegisters(static_cast<uint8_t>(id), REG_PRESENT_POS, sizeof(data), data, &err)) {
      Serial.printf("ERR read failed for ID %d\n", id);
      return;
    }
    int16_t pos  = decodeSignMagnitude(static_cast<uint16_t>(data[0] | (data[1] << 8)), 15);
    int16_t spd  = decodeSignMagnitude(static_cast<uint16_t>(data[2] | (data[3] << 8)), 15);
    int16_t load = decodeSignMagnitude(static_cast<uint16_t>(data[4] | (data[5] << 8)), 10);
    float   v    = data[6] * 0.1f;
    uint8_t t    = data[7];
    uint8_t mov  = data[10];
    float   mA   = static_cast<uint16_t>(data[13] | (data[14] << 8)) * 6.5f;

    Serial.printf("ID=%d | Pos=%d (%+.1f deg) | Spd=%d | Load=%d | V=%.1fV | T=%uC | I=%.0fmA | Mov=%u | Err=0x%02X\n",
                  id, pos, stepsToDegCentered(pos), spd, load, v, t, mA, mov, err);
    Serial.println("OK");
    return;
  }

  if (strcasecmp(cmd, "torque") == 0) {
    if (argc < 3) { Serial.println("ERR usage: torque <id> <0|1>"); return; }
    int id = atoi(argv[1]);
    int en = atoi(argv[2]) ? 1 : 0;
    if (id < 0 || id > 252) { Serial.println("ERR ID must be 0..252"); return; }
    if (!writeReg1(static_cast<uint8_t>(id), REG_TORQUE_ENABLE, static_cast<uint8_t>(en))) {
      Serial.printf("ERR no response from ID %d\n", id);
      return;
    }
    Serial.printf("ID=%d torque=%s\n", id, en ? "ON" : "OFF");
    Serial.println("OK");
    return;
  }

  if (strcasecmp(cmd, "zero") == 0) {
    if (argc < 2) { Serial.println("ERR usage: zero <id>"); return; }
    int id = atoi(argv[1]);
    if (id < 0 || id > 252) { Serial.println("ERR ID must be 0..252"); return; }
    if (!writeReg1(static_cast<uint8_t>(id), REG_TORQUE_ENABLE, 128)) {
      Serial.printf("ERR no response from ID %d\n", id);
      return;
    }
    Serial.printf("ID=%d calibrated current angle as 0.0 deg (step 2048)\n", id);
    Serial.println("OK");
    return;
  }

  if (strcasecmp(cmd, "baud") == 0) {
    if (argc < 2) { Serial.println("ERR usage: baud <rate>"); return; }
    int rate = atoi(argv[1]);
    if (rate < 9600 || rate > 2000000) { Serial.println("ERR invalid baud rate"); return; }
    uart_set_baudrate(SERVO_UART, rate);
    Serial.printf("Servo bus baud set to %d\n", rate);
    Serial.println("OK");
    return;
  }

  Serial.printf("ERR unknown command '%s' (type 'help')\n", cmd);
}

void setup() {
  Serial.begin(115200);
  delay(800);
  initSingleWireUart(DEFAULT_SERVO_BAUD);
  Serial.println("READY ESP32-S3 ST3215 Controller (GPIO17 @ 1000000 baud). Type 'help' for commands.");
}

void loop() {
  while (Serial.available()) {
    char c = static_cast<char>(Serial.read());
    if (c == '\r' || c == '\n') {
      if (cmdLen > 0) {
        cmdBuf[cmdLen] = '\0';
        handleCommand(cmdBuf);
        cmdLen = 0;
      }
    } else if (cmdLen < sizeof(cmdBuf) - 1) {
      cmdBuf[cmdLen++] = c;
    }
  }
}
