/*
 * ST3215 / ST3215-HS Single-Wire Half-Duplex Reader for Arduino UNO Q (STM32U585)
 *
 * Wiring:
 *   UNO Q D1 (TX / PB6)  --->  ST3215 S (White wire)
 *   UNO Q GND            --->  PSU GND (-)  --->  ST3215 G (Black wire)
 *   PSU V+ (12V)         --->  ST3215 V (Red wire)   [DO NOT connect 12V to UNO Q]
 *   UNO Q D0 (RX)        --->  Unconnected
 */

#include <Arduino.h>
#include <Arduino_RouterBridge.h>

#if __has_include(<stm32u5xx.h>)
#include <stm32u5xx.h>
#elif __has_include(<soc.h>)
#include <soc.h>
#endif

#ifndef USART_ISR_TXE_TXFNF
#ifdef USART_ISR_TXE
#define USART_ISR_TXE_TXFNF USART_ISR_TXE
#else
#define USART_ISR_TXE_TXFNF (1U << 7)
#endif
#endif

static constexpr uint32_t SERVO_BAUD  = 1000000;
static constexpr uint8_t  SCAN_MIN_ID = 0;
static constexpr uint8_t  SCAN_MAX_ID = 20;

static constexpr uint8_t INST_PING  = 0x01;
static constexpr uint8_t INST_READ  = 0x02;
static constexpr uint8_t INST_WRITE = 0x03;

static constexpr uint8_t REG_MODEL_L     = 3;
static constexpr uint8_t REG_ACC         = 41;
static constexpr uint8_t REG_PRESENT_POS = 56; // 56..70 = 15 bytes

int activeServoId = -1;

void enableSerial1HalfDuplex() {
  // PB6 (D1): Open-Drain when idle/RX, internal Pull-Up, Very High Speed
  GPIOB->OTYPER  |= (1U << 6);
  GPIOB->PUPDR    = (GPIOB->PUPDR & ~(3U << (6 * 2))) | (1U << (6 * 2));
  GPIOB->OSPEEDR |= (3U << (6 * 2));

  // Enable USART1 Single-Wire Half-Duplex (HDSEL)
  USART1->CR1 &= ~USART_CR1_UE;
  USART1->CR3 |=  USART_CR3_HDSEL;
  USART1->CR1 |=  USART_CR1_UE;
}

void dumpUartDebug() {
  Monitor.print("USART1 CR1=0x");   Monitor.print(USART1->CR1, HEX);
  Monitor.print(" CR3=0x");         Monitor.print(USART1->CR3, HEX);
  Monitor.print(" BRR=");           Monitor.print(USART1->BRR);
  Monitor.print(" GPIOB_MODER=0x"); Monitor.print(GPIOB->MODER, HEX);
  Monitor.print(" AFR0=0x");        Monitor.println(GPIOB->AFR[0], HEX);
}

uint8_t calcChecksum(const uint8_t* pkt, size_t len) {
  uint32_t sum = 0;
  for (size_t i = 2; i < len - 1; ++i) sum += pkt[i];
  return static_cast<uint8_t>(~sum & 0xFF);
}

// Push-Pull during TX for sharp 1 Mbps edges, Open-Drain + RX during reply
void txPacket(const uint8_t* pkt, size_t len) {
  while (Serial1.available()) Serial1.read();

  USART1->CR1  &= ~USART_CR1_RE;  // Mute RX during TX (no echo)
  GPIOB->OTYPER &= ~(1U << 6);    // PB6 Push-Pull for crisp 1 Mbps rising/falling edges

  for (size_t i = 0; i < len; ++i) {
    while (!(USART1->ISR & USART_ISR_TXE_TXFNF)) {}
    USART1->TDR = pkt[i];
  }
  while (!(USART1->ISR & USART_ISR_TC)) {} // Wait until last stop bit leaves PB6

  GPIOB->OTYPER |= (1U << 6);     // Release PB6 to Open-Drain so servo can drive S
  USART1->ICR = USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF;
  USART1->CR1 |= USART_CR1_RE;    // Re-enable RX immediately for servo reply
}

size_t rxPacket(uint8_t* buf, size_t maxLen, uint32_t timeoutMs = 20, bool debugRaw = false) {
  uint32_t start = millis();
  size_t idx = 0, expectedLen = 0;
  uint8_t rawLog[32];
  size_t rawCount = 0;

  while (millis() - start < timeoutMs) {
    while (Serial1.available()) {
      uint8_t b = static_cast<uint8_t>(Serial1.read());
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
  }

  if (debugRaw && rawCount > 0) {
    Monitor.print("  [raw RX "); Monitor.print(rawCount); Monitor.print("B]:");
    for (size_t i = 0; i < rawCount; ++i) {
      Monitor.print(" ");
      if (rawLog[i] < 16) Monitor.print("0");
      Monitor.print(rawLog[i], HEX);
    }
    Monitor.println();
  }
  return 0;
}

bool pingServo(uint8_t id, uint8_t* outErr = nullptr, bool debugRaw = false) {
  uint8_t tx[6] = {0xFF, 0xFF, id, 0x02, INST_PING, 0x00};
  tx[5] = calcChecksum(tx, sizeof(tx));
  txPacket(tx, sizeof(tx));

  uint8_t rx[16];
  size_t n = rxPacket(rx, sizeof(rx), 15, debugRaw);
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
  Monitor.print("Scanning ST3215 IDs ");
  Monitor.print(SCAN_MIN_ID);
  Monitor.print("..");
  Monitor.print(SCAN_MAX_ID);
  Monitor.println(" on D1 (PB6) @ 1000000 baud...");

  for (uint8_t id = SCAN_MIN_ID; id <= SCAN_MAX_ID; ++id) {
    uint8_t err = 0;
    if (pingServo(id, &err, true)) {
      uint8_t modelBytes[2] = {0, 0};
      uint16_t model = 0;
      if (readRegisters(id, REG_MODEL_L, 2, modelBytes)) {
        model = static_cast<uint16_t>(modelBytes[0] | (modelBytes[1] << 8));
      }
      Monitor.print("FOUND servo! ID="); Monitor.print(id);
      Monitor.print(" | Model=");        Monitor.print(model);
      Monitor.print(" | Err=0x");        Monitor.println(err, HEX);
      return id;
    }
  }
  Monitor.println("No servo responded.");
  return -1;
}

void setup() {
  Monitor.begin();
  delay(1500);
  Monitor.println("=== Arduino UNO Q -> ST3215 Single-Wire Half-Duplex (v2) ===");

  Serial1.begin(SERVO_BAUD);
  enableSerial1HalfDuplex();
  delay(50);
  dumpUartDebug();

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

    Monitor.print("ID=");      Monitor.print(activeServoId);
    Monitor.print(" | Pos=");  Monitor.print(decodeSignMagnitude(posRaw, 15));
    Monitor.print(" | Spd=");  Monitor.print(decodeSignMagnitude(spdRaw, 15));
    Monitor.print(" | Load="); Monitor.print(decodeSignMagnitude(loadRaw, 10));
    Monitor.print(" | V=");    Monitor.print(volts, 1); Monitor.print("V");
    Monitor.print(" | T=");    Monitor.print(tempC);    Monitor.print("C");
    Monitor.print(" | I=");    Monitor.print(curRaw * 6.5f, 0); Monitor.print("mA");
    Monitor.print(" | Mov=");  Monitor.print(moving);
    if (err != 0) { Monitor.print(" | Err=0x"); Monitor.print(err, HEX); }
    Monitor.println();
  } else {
    Monitor.println("Read timeout/error (retrying...)");
  }

  delay(200);
}
