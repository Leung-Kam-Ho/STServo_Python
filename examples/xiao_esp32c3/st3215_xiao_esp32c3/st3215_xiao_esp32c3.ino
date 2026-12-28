/*
 * ST3215 / ST3215-HS Single-Pin Half-Duplex Controller for Seeed Studio XIAO ESP32C3
 *
 * Controls one or more daisy-chained ST3215 servos over a SINGLE GPIO pin (D6 / GPIO 21)
 * using ESP-IDF UART1 + GPIO matrix, and accepts interactive / CLI commands over USB Serial.
 * Fully compatible with `examples/esp32_s3/cli.py` and `stservo_python.ESP32ServoClient`.
 *
 * Wiring:
 *   XIAO ESP32C3 D6 (TX / GPIO 21) --->  ST3215 S (Signal / White)
 *   XIAO ESP32C3 GND               --->  PSU GND (-)  --->  ST3215 G (Ground / Black)
 *   PSU V+ (12V)                   --->  ST3215 V (Power / Red)  [Keep 12V away from XIAO!]
 *
 * Arduino IDE settings:
 *   Board: "XIAO_ESP32C3"
 *   USB CDC On Boot: "Enabled" (default on XIAO_ESP32C3)
 *   Serial Monitor: 115200 baud, Newline / Both NL & CR
 *
 * USB Serial Commands (centered degrees: -180..+180 where 0 deg = step 2048; speed=0/acc=0 = max):
 *   help                                        - Show commands
 *   scan [start] [end]                          - Scan servo IDs (default 0..20)
 *   ping <id>                                   - Ping servo and print model number
 *   id <old_id> <new_id>                        - Change servo ID (unlocks & re-locks EPROM)
 *   move <id> <deg> [speed] [acc]               - Move servo to angle (-180..+180)
 *   pos <id> <step> [speed] [acc]               - Move servo to raw step (0..4095)
 *   sync <id:deg> [id:deg ...] [speed] [acc]    - Move servos to per-ID angles in one packet
 *   sync <id1,id2,...> <deg> [speed] [acc]      - Move servos to same angle in one packet
 *   read <id[,id2,...]>                         - Read live telemetry for one or more IDs
 *   torque <id> <0|1>                           - Disable (0) or enable (1) torque
 *   zero <id>                                   - Set current shaft position as 0 deg (step 2048)
 *   baud <rate>                                 - Change servo bus baud rate (default 1000000)
 */

#include <Arduino.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include "driver/uart.h"
#include "driver/gpio.h"
#include "esp_rom_gpio.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "hal/uart_ll.h"
#include "soc/soc.h"
#include "soc/gpio_reg.h"
#include "soc/gpio_sig_map.h"
#include "soc/gpio_struct.h"
#include "soc/uart_struct.h"

static constexpr uart_port_t SERVO_UART         = UART_NUM_1;
static constexpr gpio_num_t  SERVO_PIN          = GPIO_NUM_21; // XIAO ESP32C3 D6 (TX), non-strapping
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

static char cmdBuf[256];
static size_t cmdLen = 0;

static portMUX_TYPE servoMux = portMUX_INITIALIZER_UNLOCKED;
static int currentServoBaud = DEFAULT_SERVO_BAUD;
static bool rxHasPeek = false;
static uint8_t rxPeekByte = 0;

static constexpr uint8_t  DEFAULT_RETRIES   = 3;
static constexpr uint8_t  SCAN_RETRIES      = 2;
static constexpr uint32_t RETRY_PAUSE_US    = 1500;

// -------------------- Low-Level Single-Pin UART1 --------------------

void clearRxState() {
  rxHasPeek = false;
  uart_flush_input(SERVO_UART);
}

bool readServoByte(uint8_t* outByte, TickType_t ticksToWait) {
  if (rxHasPeek) {
    *outByte = rxPeekByte;
    rxHasPeek = false;
    return true;
  }
  return uart_read_bytes(SERVO_UART, outByte, 1, ticksToWait) == 1;
}

void initSingleWireUart(int baud = DEFAULT_SERVO_BAUD) {
  currentServoBaud = baud;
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
  // Deliver short status packets & TX echo promptly (~20 us timeout at 1 Mbps)
  uart_set_rx_full_threshold(SERVO_UART, 6);
  uart_set_rx_timeout(SERVO_UART, 2);

  gpio_reset_pin(SERVO_PIN);
  gpio_set_pull_mode(SERVO_PIN, GPIO_PULLUP_ONLY);
  gpio_set_direction(SERVO_PIN, GPIO_MODE_INPUT);

  esp_rom_gpio_connect_out_signal(SERVO_PIN, U1TXD_OUT_IDX, false, false);
  esp_rom_gpio_connect_in_signal(SERVO_PIN, U1RXD_IN_IDX, false);

  // CRITICAL on ESP32-C3: set oen_sel=1 so GPIO_ENABLE controls Output Enable
  // instead of UART1 forcing D6 (GPIO 21) permanently in push-pull output mode!
  GPIO.func_out_sel_cfg[SERVO_PIN].oen_sel = 1;
  REG_WRITE(GPIO_ENABLE_W1TC_REG, 1UL << SERVO_PIN); // Start tri-stated (RX listening)
}

uint8_t calcChecksum(const uint8_t* pkt, size_t len) {
  uint32_t sum = 0;
  for (size_t i = 2; i < len - 1; ++i) sum += pkt[i];
  return static_cast<uint8_t>(~sum & 0xFF);
}

void txPacket(const uint8_t* pkt, size_t len, bool expectReply = true) {
  uart_dev_t* hw = UART_LL_GET_HW(SERVO_UART);
  clearRxState();

  if (len <= 120 && currentServoBaud >= 500000) {
    // Deterministic sub-microsecond TX->RX turnaround inside a brief critical section
    // (6..32 bytes at 1 Mbps = 60..320 us; prevents FreeRTOS/USB ISR jitter before tri-stating)
    portENTER_CRITICAL(&servoMux);
    REG_WRITE(GPIO_ENABLE_W1TS_REG, 1UL << SERVO_PIN);
    uart_ll_write_txfifo(hw, pkt, len);
    int64_t t0 = esp_timer_get_time();
    while (!uart_ll_is_tx_idle(hw) && (esp_timer_get_time() - t0) < 3000) {
      // Busy-wait until TX FIFO empty and TX FSM returns to IDLE (last stop bit sent)
    }
    REG_WRITE(GPIO_ENABLE_W1TC_REG, 1UL << SERVO_PIN);
    portEXIT_CRITICAL(&servoMux);
  } else {
    // Larger packets or slower baud rates: tight-poll HW TX idle without long IRQ masking
    REG_WRITE(GPIO_ENABLE_W1TS_REG, 1UL << SERVO_PIN);
    uart_write_bytes(SERVO_UART, reinterpret_cast<const char*>(pkt), len);
    int64_t t0 = esp_timer_get_time();
    while (!uart_ll_is_tx_idle(hw) && (esp_timer_get_time() - t0) < 25000) {
      // Poll until last stop bit physically leaves D6 (GPIO 21)
    }
    REG_WRITE(GPIO_ENABLE_W1TC_REG, 1UL << SERVO_PIN);
  }

  if (!expectReply) {
    // Broadcast packets (e.g. SYNC_WRITE) have no servo reply; let RX ISR drain HW FIFO then flush
    esp_rom_delay_us(20);
    clearRxState();
    return;
  }

  // Match and discard ONLY the transmitted TX echo bytes; never swallow a servo 0xFF header
  size_t matched = 0;
  int64_t echoWindowUs = (static_cast<int64_t>(len) * 10000000LL) / currentServoBaud + 2000LL;
  int64_t echoDeadline = esp_timer_get_time() + echoWindowUs;
  while (matched < len && esp_timer_get_time() < echoDeadline) {
    uint8_t b = 0;
    if (uart_read_bytes(SERVO_UART, &b, 1, 0) != 1) {
      continue;
    }
    if (b == pkt[matched]) {
      ++matched;
    } else if (matched == 0) {
      // Leading pre-echo noise byte (not 0xFF); discard and keep waiting for pkt[0]
      continue;
    } else if (matched == 1) {
      // Stray 0xFF followed by non-0xFF noise; reset so we still match pkt[0..1]
      matched = 0;
    } else if (matched == 2 && b == 0xFF) {
      // Extra leading 0xFF before pkt's 0xFF 0xFF <id>; stay aligned at matched == 2
      continue;
    } else {
      // Echo diverged after header: push byte back so rxPacket() never misses a servo reply
      rxPeekByte = b;
      rxHasPeek = true;
      break;
    }
  }
}

size_t rxPacket(uint8_t* buf, size_t maxLen, uint32_t timeoutMs = 20) {
  uint32_t start = millis();
  size_t idx = 0, expectedLen = 0;

  while (millis() - start < timeoutMs) {
    uint8_t b = 0;
    if (!readServoByte(&b, pdMS_TO_TICKS(1))) continue;

    if (idx == 0) {
      if (b == 0xFF) buf[idx++] = b;
      continue;
    }
    if (idx == 1) {
      if (b == 0xFF) buf[idx++] = b;
      else idx = 0;
      continue;
    }
    if (idx == 2) {
      if (b == 0xFF) {
        // Noise 0xFF preceded real 0xFF 0xFF <id>; keep header synced at idx == 2
        continue;
      }
      if (b > 0xFD) {
        // 0xFE (broadcast) is never a valid status packet sender ID
        idx = 0;
        continue;
      }
    }
    if (idx >= maxLen) {
      idx = 0;
      expectedLen = 0;
      continue;
    }

    buf[idx++] = b;
    if (idx == 4) {
      expectedLen = static_cast<size_t>(buf[3]) + 4;
      if (expectedLen < 6 || expectedLen > maxLen) {
        idx = 0;
        expectedLen = 0;
        continue;
      }
    }
    if (expectedLen > 0 && idx == expectedLen) {
      if (buf[expectedLen - 1] == calcChecksum(buf, expectedLen)) {
        return expectedLen;
      }
      // Checksum mismatch (e.g. synced on noise): resync and keep reading until timeout
      idx = 0;
      expectedLen = 0;
    }
  }
  return 0;
}

// -------------------- ST3215 Protocol Helpers --------------------

bool pingServo(uint8_t id, uint8_t* outErr = nullptr, uint8_t maxAttempts = DEFAULT_RETRIES,
               uint32_t timeoutMs = 15) {
  uint8_t tx[6] = {0xFF, 0xFF, id, 0x02, INST_PING, 0x00};
  tx[5] = calcChecksum(tx, sizeof(tx));

  for (uint8_t attempt = 0; attempt < maxAttempts; ++attempt) {
    if (attempt > 0) {
      delayMicroseconds(RETRY_PAUSE_US);
      clearRxState();
    }
    txPacket(tx, sizeof(tx), true);

    uint8_t rx[16];
    size_t n = rxPacket(rx, sizeof(rx), timeoutMs);
    if (n >= 6 && rx[2] == id) {
      if (outErr) *outErr = rx[4];
      return true;
    }
  }
  return false;
}

bool readRegisters(uint8_t id, uint8_t addr, uint8_t count, uint8_t* outData,
                   uint8_t* outErr = nullptr, uint8_t maxAttempts = DEFAULT_RETRIES) {
  uint8_t tx[8] = {0xFF, 0xFF, id, 0x04, INST_READ, addr, count, 0x00};
  tx[7] = calcChecksum(tx, sizeof(tx));

  for (uint8_t attempt = 0; attempt < maxAttempts; ++attempt) {
    if (attempt > 0) {
      delayMicroseconds(RETRY_PAUSE_US);
      clearRxState();
    }
    txPacket(tx, sizeof(tx), true);

    uint8_t rx[64];
    size_t n = rxPacket(rx, sizeof(rx), 20);
    if (n == static_cast<size_t>(count + 6) && rx[2] == id) {
      if (outErr) *outErr = rx[4];
      memcpy(outData, &rx[5], count);
      return true;
    }
  }
  return false;
}

bool writeReg1(uint8_t id, uint8_t addr, uint8_t val, uint8_t* outErr = nullptr,
               uint8_t maxAttempts = DEFAULT_RETRIES) {
  uint8_t tx[8] = {0xFF, 0xFF, id, 0x04, INST_WRITE, addr, val, 0x00};
  tx[7] = calcChecksum(tx, sizeof(tx));

  for (uint8_t attempt = 0; attempt < maxAttempts; ++attempt) {
    if (attempt > 0) {
      delayMicroseconds(RETRY_PAUSE_US);
      clearRxState();
    }
    txPacket(tx, sizeof(tx), true);

    uint8_t rx[16];
    size_t n = rxPacket(rx, sizeof(rx), 20);
    if (n >= 6 && rx[2] == id) {
      if (outErr) *outErr = rx[4];
      return true;
    }
  }
  return false;
}

bool writePosEx(uint8_t id, uint16_t position, uint16_t speed = 1500, uint8_t acc = 50,
                uint8_t* outErr = nullptr, uint8_t maxAttempts = DEFAULT_RETRIES) {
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

  for (uint8_t attempt = 0; attempt < maxAttempts; ++attempt) {
    if (attempt > 0) {
      delayMicroseconds(RETRY_PAUSE_US);
      clearRxState();
    }
    txPacket(tx, sizeof(tx), true);

    uint8_t rx[16];
    size_t n = rxPacket(rx, sizeof(rx), 20);
    if (n >= 6 && rx[2] == id) {
      if (outErr) *outErr = rx[4];
      return true;
    }
  }
  return false;
}

bool syncWritePositions(const uint8_t* ids, const uint16_t* positions, size_t count,
                        uint16_t speed = 1500, uint8_t acc = 50) {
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
    tx[p++] = static_cast<uint8_t>(positions[i] & 0xFF);
    tx[p++] = static_cast<uint8_t>((positions[i] >> 8) & 0xFF);
    tx[p++] = 0x00;
    tx[p++] = 0x00;
    tx[p++] = static_cast<uint8_t>(speed & 0xFF);
    tx[p++] = static_cast<uint8_t>((speed >> 8) & 0xFF);
  }
  tx[totalLen - 1] = calcChecksum(tx, totalLen);
  txPacket(tx, totalLen, false);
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
  Serial.println("Commands (centered degrees: -180..+180, 0 deg = step 2048; speed=0/acc=0 = max):");
  Serial.println("  scan [start] [end]                        - Scan servo IDs (default 0..20)");
  Serial.println("  ping <id>                                 - Ping servo & print model number");
  Serial.println("  id <old_id> <new_id>                      - Change servo ID (0..252)");
  Serial.println("  move <id> <deg> [speed] [acc]             - Move servo to angle (-180..+180)");
  Serial.println("  pos <id> <step> [speed] [acc]             - Move servo to raw step (0..4095)");
  Serial.println("  sync <id:deg> [id:deg ...] [speed] [acc]  - Move servos to per-ID angles in 1 packet");
  Serial.println("  sync <id1,id2,...> <deg> [speed] [acc]    - Move servos to same angle in 1 packet");
  Serial.println("  read <id[,id2,...]>                       - Read live telemetry");
  Serial.println("  torque <id> <0|1>                         - Torque off (0) or on (1)");
  Serial.println("  zero <id>                                 - Calibrate current position as 0 deg (2048)");
  Serial.println("  baud <rate>                               - Set servo bus baud rate");
  Serial.println("OK");
}

bool parseIdDegPair(const char* token, uint8_t* outId, uint16_t* outStep) {
  const char* colon = strchr(token, ':');
  if (!colon) return false;
  int id = atoi(token);
  float deg = atof(colon + 1);
  if (id < 0 || id > 252) return false;
  if (deg < -180.0f || deg > 180.0f) return false;
  *outId = static_cast<uint8_t>(id);
  *outStep = static_cast<uint16_t>(degToStepsCentered(deg));
  return true;
}

void handleCommand(char* line) {
  char* argv[28];
  int argc = 0;
  char* tok = strtok(line, " \t\r\n");
  while (tok && argc < 28) {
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
    Serial.printf("Scanning IDs %d..%d on D6 (GPIO%d)...\n", startId, endId, static_cast<int>(SERVO_PIN));
    int found = 0;
    for (int id = startId; id <= endId; ++id) {
      uint8_t err = 0;
      if (pingServo(static_cast<uint8_t>(id), &err, SCAN_RETRIES, 8)) {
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
    if (argc < 2) {
      Serial.println("ERR usage: sync <id:deg> [id:deg ...] [speed] [acc]  OR  sync <id1,id2> <deg> [speed] [acc]");
      return;
    }
    uint8_t  ids[20];
    uint16_t steps[20];
    size_t   count = 0;
    int speed = 1500;
    int acc   = 50;

    if (strchr(argv[1], ':') != nullptr) {
      int idx = 1;
      while (idx < argc && strchr(argv[idx], ':') != nullptr) {
        char* p = argv[idx];
        while (p && *p && count < 20) {
          char* comma = strchr(p, ',');
          if (comma) *comma = '\0';
          if (!parseIdDegPair(p, &ids[count], &steps[count])) {
            Serial.printf("ERR invalid id:deg pair '%s' (id 0..252, deg -180..+180)\n", p);
            return;
          }
          ++count;
          p = comma ? (comma + 1) : nullptr;
        }
        ++idx;
      }
      if (idx < argc) speed = atoi(argv[idx++]);
      if (idx < argc) acc   = atoi(argv[idx++]);
    } else {
      if (argc < 3) { Serial.println("ERR usage: sync <id1,id2,...> <deg> [speed] [acc]"); return; }
      float deg = atof(argv[2]);
      if (deg < -180.0f || deg > 180.0f) { Serial.println("ERR deg must be -180..+180"); return; }
      uint16_t step = static_cast<uint16_t>(degToStepsCentered(deg));
      if (argc >= 4) speed = atoi(argv[3]);
      if (argc >= 5) acc   = atoi(argv[4]);

      char* p = argv[1];
      while (p && *p && count < 20) {
        int v = atoi(p);
        if (v < 0 || v > 252) { Serial.println("ERR ID must be 0..252"); return; }
        ids[count] = static_cast<uint8_t>(v);
        steps[count] = step;
        ++count;
        char* comma = strchr(p, ',');
        p = comma ? (comma + 1) : nullptr;
      }
    }

    if (count == 0) { Serial.println("ERR no valid servos specified"); return; }
    syncWritePositions(ids, steps, count, static_cast<uint16_t>(speed), static_cast<uint8_t>(acc));
    Serial.printf("Sync %u servo(s) [speed=%d acc=%d]:", static_cast<unsigned>(count), speed, acc);
    for (size_t i = 0; i < count; ++i) {
      Serial.printf(" %u:%+.1f(%u)", ids[i], stepsToDegCentered(steps[i]), steps[i]);
    }
    Serial.println();
    Serial.println("OK");
    return;
  }

  if (strcasecmp(cmd, "read") == 0) {
    if (argc < 2) { Serial.println("ERR usage: read <id[,id2,...]>"); return; }
    bool anyFail = false;
    for (int argi = 1; argi < argc; ++argi) {
      char* p = argv[argi];
      while (p && *p) {
        int id = atoi(p);
        char* comma = strchr(p, ',');
        p = comma ? (comma + 1) : nullptr;
        if (id < 0 || id > 252) { Serial.println("ERR ID must be 0..252"); return; }

        uint8_t data[15];
        uint8_t err = 0;
        if (!readRegisters(static_cast<uint8_t>(id), REG_PRESENT_POS, sizeof(data), data, &err)) {
          Serial.printf("ID=%d | READ_ERR\n", id);
          anyFail = true;
          continue;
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
      }
    }
    Serial.println(anyFail ? "ERR one or more reads failed" : "OK");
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
    currentServoBaud = rate;
    uart_set_baudrate(SERVO_UART, rate);
    Serial.printf("Servo bus baud set to %d\n", rate);
    Serial.println("OK");
    return;
  }

  Serial.printf("ERR unknown command '%s' (type 'help')\n", cmd);
}

void setup() {
  Serial.begin(115200);
  delay(200);
  initSingleWireUart(DEFAULT_SERVO_BAUD);
  Serial.println("READY XIAO ESP32C3 ST3215 Controller (D6/GPIO21 @ 1000000 baud). Type 'help' for commands.");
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
