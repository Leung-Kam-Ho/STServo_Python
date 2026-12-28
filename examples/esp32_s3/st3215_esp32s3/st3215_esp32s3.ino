/*
 * ST3215 / ST3215-HS Single-Pin Half-Duplex Reader for ESP32-S3 N16R8 (v2)
 *
 * Wiring:
 *   ESP32-S3 GPIO 17  --->  ST3215 S (Signal)
 *   ESP32-S3 GND      --->  PSU GND (-)  --->  ST3215 G (Ground)
 *   PSU V+ (12V)      --->  ST3215 V (Power)   [keep 12V isolated from ESP32-S3]
 */

#include <Arduino.h>
#include "driver/uart.h"
#include "driver/gpio.h"
#include "esp_rom_gpio.h"
#include "soc/gpio_sig_map.h"

static constexpr uart_port_t SERVO_UART = UART_NUM_1;
static constexpr gpio_num_t  SERVO_PIN  = GPIO_NUM_17;
static constexpr int         SERVO_BAUD = 1000000;

static constexpr uint8_t INST_PING  = 0x01;
static constexpr uint8_t INST_READ  = 0x02;
static constexpr uint8_t INST_WRITE = 0x03;

static constexpr uint8_t REG_MODEL_L     = 3;
static constexpr uint8_t REG_ACC         = 41;
static constexpr uint8_t REG_PRESENT_POS = 56; // 56..70 = 15 bytes

int activeServoId = -1;

void initSingleWireUart(int baud = SERVO_BAUD) {
  uart_config_t cfg = {};
  cfg.baud_rate           = baud;
  cfg.data_bits           = UART_DATA_8_BITS;
  cfg.parity              = UART_PARITY_DISABLE;
  cfg.stop_bits           = UART_STOP_BITS_1;
  cfg.flow_ctrl           = UART_HW_FLOWCTRL_DISABLE;
  cfg.rx_flow_ctrl_thresh = 0;
  cfg.source_clk          = UART_SCLK_DEFAULT;

  ESP_ERROR_CHECK(uart_driver_install(SERVO_UART, 256, 0, 0, nullptr, 0));
  ESP_ERROR_CHECK(uart_param_config(SERVO_UART, &cfg));

  gpio_reset_pin(SERVO_PIN);
  gpio_set_pull_mode(SERVO_PIN, GPIO_PULLUP_ONLY);
  gpio_set_direction(SERVO_PIN, GPIO_MODE_INPUT);

  esp_rom_gpio_connect_out_signal(SERVO_PIN, U1TXD_OUT_IDX, false, false);
  esp_rom_gpio_connect_in_signal(SERVO_PIN, U1RXD_IN_IDX, false);
}

uint8_t calcChecksum(const uint8_t* pkt, size_t len) {
  uint32_t sum = 0;
  for (size_t i = 2; i < len - 1; ++i) sum += pkt[i];
  return static_cast<uint8_t>(~sum & 0xFF);
}

// Keep INPUT enabled during TX (prevents false 0x00 BREAK glitch), then strip exact TX echo
void txPacket(const uint8_t* pkt, size_t len, bool logEcho = false) {
  uart_flush_input(SERVO_UART);

  gpio_set_direction(SERVO_PIN, GPIO_MODE_INPUT_OUTPUT);
  uart_write_bytes(SERVO_UART, reinterpret_cast<const char*>(pkt), len);
  uart_wait_tx_done(SERVO_UART, pdMS_TO_TICKS(10));
  gpio_set_direction(SERVO_PIN, GPIO_MODE_INPUT);

  uint8_t echoBuf[32];
  size_t echoed = 0;
  uint32_t start = micros();
  while (echoed < len && (micros() - start) < 3000) {
    uint8_t b = 0;
    if (uart_read_bytes(SERVO_UART, &b, 1, 0) == 1) {
      if (echoed < sizeof(echoBuf)) echoBuf[echoed] = b;
      ++echoed;
    }
  }

  if (logEcho) {
    Serial.printf("  [TX echo %u/%uB]:", static_cast<unsigned>(echoed), static_cast<unsigned>(len));
    for (size_t i = 0; i < echoed; ++i) Serial.printf(" %02X", echoBuf[i]);
    Serial.println();
  }
}

size_t rxPacket(uint8_t* buf, size_t maxLen, uint32_t timeoutMs = 15, bool debugRaw = false) {
  uint32_t start = millis();
  size_t idx = 0, expectedLen = 0;
  uint8_t rawLog[32];
  size_t rawCount = 0;

  while (millis() - start < timeoutMs) {
    uint8_t b = 0;
    int got = uart_read_bytes(SERVO_UART, &b, 1, pdMS_TO_TICKS(1));
    if (got <= 0) continue;

    if (rawCount < sizeof(rawLog)) rawLog[rawCount++] = b;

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
      if (buf[expectedLen - 1] == calcChecksum(buf, expectedLen)) {
        return expectedLen;
      }
      break;
    }
  }

  if (debugRaw && rawCount > 0) {
    Serial.printf("  [raw RX %uB]:", static_cast<unsigned>(rawCount));
    for (size_t i = 0; i < rawCount; ++i) Serial.printf(" %02X", rawLog[i]);
    Serial.println();
  }
  return 0;
}

bool pingServo(uint8_t id, uint8_t* outErr = nullptr, bool debugRaw = false, bool logEcho = false) {
  uint8_t tx[6] = {0xFF, 0xFF, id, 0x02, INST_PING, 0x00};
  tx[5] = calcChecksum(tx, sizeof(tx));
  txPacket(tx, sizeof(tx), logEcho);

  uint8_t rx[16];
  size_t n = rxPacket(rx, sizeof(rx), 12, debugRaw);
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
  size_t n = rxPacket(rx, sizeof(rx), 25, true);
  if (n == static_cast<size_t>(count + 6) && rx[2] == id) {
    if (outErr) *outErr = rx[4];
    memcpy(outData, &rx[5], count);
    return true;
  }
  return false;
}

bool writePosEx(uint8_t id, uint16_t position, uint16_t speed = 1500, uint8_t acc = 50) {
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
  return (n >= 6 && rx[2] == id);
}

int16_t decodeSignMagnitude(uint16_t raw, uint8_t signBit) {
  uint16_t mask = static_cast<uint16_t>(1U << signBit);
  return (raw & mask) ? -static_cast<int16_t>(raw & ~mask) : static_cast<int16_t>(raw);
}

int scanForServo() {
  // 1) Check ID 1 across common ST3215 baud rates (and verify TX echo once at 1M)
  static const int bauds[] = {1000000, 500000, 250000, 115200, 57600, 38400};
  for (int b : bauds) {
    uart_set_baudrate(SERVO_UART, b);
    delay(2);
    uint8_t err = 0;
    if (pingServo(1, &err, true, b == 1000000)) {
      uint8_t modelBytes[2] = {0, 0};
      uint16_t model = 0;
      if (readRegisters(1, REG_MODEL_L, 2, modelBytes)) {
        model = static_cast<uint16_t>(modelBytes[0] | (modelBytes[1] << 8));
      }
      Serial.printf("FOUND servo! ID=1 @ %d baud | Model=%u | Err=0x%02X\n", b, model, err);
      return 1;
    }
  }

  // 2) Scan IDs 0..252 at 1,000,000 baud
  uart_set_baudrate(SERVO_UART, SERVO_BAUD);
  Serial.println("Scanning IDs 0..252 @ 1000000 baud...");
  for (int id = 0; id <= 252; ++id) {
    uint8_t err = 0;
    if (pingServo(static_cast<uint8_t>(id), &err, true, false)) {
      uint8_t modelBytes[2] = {0, 0};
      uint16_t model = 0;
      if (readRegisters(static_cast<uint8_t>(id), REG_MODEL_L, 2, modelBytes)) {
        model = static_cast<uint16_t>(modelBytes[0] | (modelBytes[1] << 8));
      }
      Serial.printf("FOUND servo! ID=%d @ 1000000 baud | Model=%u | Err=0x%02X\n", id, model, err);
      return id;
    }
  }

  Serial.println("No servo responded.");
  return -1;
}

void setup() {
  Serial.begin(115200);
  delay(1500);
  Serial.println("=== ESP32-S3 N16R8 -> ST3215 Single-Pin Half-Duplex (v2) ===");

  initSingleWireUart(SERVO_BAUD);
  delay(50);

  activeServoId = scanForServo();
}

void loop() {
  if (activeServoId < 0) {
    delay(2000);
    activeServoId = scanForServo();
    return;
  }

  uint8_t data[15];
  uint8_t err = 0;
  if (readRegisters(static_cast<uint8_t>(activeServoId), REG_PRESENT_POS, sizeof(data), data, &err)) {
    uint16_t posRaw  = static_cast<uint16_t>(data[0] | (data[1] << 8));
    uint16_t spdRaw  = static_cast<uint16_t>(data[2] | (data[3] << 8));
    uint16_t loadRaw = static_cast<uint16_t>(data[4] | (data[5] << 8));
    float    volts   = data[6] * 0.1f;
    uint8_t  tempC   = data[7];
    uint8_t  moving  = data[10];
    uint16_t curRaw  = static_cast<uint16_t>(data[13] | (data[14] << 8));

    Serial.printf("ID=%d | Pos=%d | Spd=%d | Load=%d | V=%.1fV | T=%uC | I=%.0fmA | Mov=%u",
                  activeServoId,
                  decodeSignMagnitude(posRaw, 15),
                  decodeSignMagnitude(spdRaw, 15),
                  decodeSignMagnitude(loadRaw, 10),
                  volts, tempC, curRaw * 6.5f, moving);
    if (err != 0) Serial.printf(" | Err=0x%02X", err);
    Serial.println();
  } else {
    Serial.println("Read timeout/error (retrying...)");
  }

  delay(200);
}
