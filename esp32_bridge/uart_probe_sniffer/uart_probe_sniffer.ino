// Passive dual-channel UART diagnostic & hex sniffer for ESP32-S3-PRO (COM6)
// Safe: keeps both GPIO 18 and GPIO 17 in Hi-Z INPUT mode unless user triggers 'Q' probe.
#include <Arduino.h>
#include "soc/gpio_reg.h"
#include "soc/soc.h"

static const int PIN_A = 18; // Expected: Drone TX -> ESP32 GPIO 18
static const int PIN_B = 17; // Expected: Drone RX -> ESP32 GPIO 17 (checked passively too)

static const uint32_t kBauds[] = { 115200, 9600, 19200, 38400, 57600, 230400, 460800, 921600 };
static const int kBaudCount = sizeof(kBauds) / sizeof(kBauds[0]);

static uint32_t gActiveBaud = 115200;
static bool gInvert = false;

struct EdgeStats {
  uint32_t edges;
  uint32_t minUs;
  uint32_t modeUs;
  uint32_t modeCount;
};

static inline int fastRead(int pin) {
  if (pin < 32) return (int)((REG_READ(GPIO_IN_REG) >> pin) & 1);
  return (int)((REG_READ(GPIO_IN1_REG) >> (pin - 32)) & 1);
}

static const char* classifyPin(int pin) {
  pinMode(pin, INPUT_PULLUP);
  delayMicroseconds(300);
  int up = fastRead(pin);
  pinMode(pin, INPUT_PULLDOWN);
  delayMicroseconds(300);
  int dn = fastRead(pin);
  pinMode(pin, INPUT);
  if (up == 1 && dn == 1) return "DRIVEN HIGH (live idle UART or pull-up)";
  if (up == 0 && dn == 0) return "DRIVEN LOW (GND / powered-off / low output)";
  return "FLOATING (high-Z input or disconnected)";
}

static EdgeStats measurePin(int pin, uint32_t ms) {
  EdgeStats s = {0, 0xFFFFFFFF, 0, 0};
  uint16_t hist[160];
  memset(hist, 0, sizeof(hist));

  pinMode(pin, INPUT);
  delayMicroseconds(50);

  int prev = fastRead(pin);
  uint32_t prevUs = micros();
  uint32_t t0 = millis();

  while (millis() - t0 < ms) {
    int v = fastRead(pin);
    if (v != prev) {
      uint32_t now = micros();
      uint32_t d = now - prevUs;
      if (d >= 1) {
        s.edges++;
        if (d < s.minUs) s.minUs = d;
        if (d < 160 && hist[d] < 65535) hist[d]++;
      }
      prev = v;
      prevUs = now;
    }
  }

  for (int i = 1; i < 160; i++) {
    if (hist[i] > s.modeCount) {
      s.modeCount = hist[i];
      s.modeUs = (uint32_t)i;
    }
  }
  return s;
}

static uint32_t snapBaud(uint32_t us) {
  if (us == 0 || us == 0xFFFFFFFF) return 0;
  uint32_t raw = 1000000UL / us;
  uint32_t best = 0;
  uint32_t bestErr = 0xFFFFFFFF;
  for (int i = 0; i < kBaudCount; i++) {
    uint32_t diff = (raw > kBauds[i]) ? (raw - kBauds[i]) : (kBauds[i] - raw);
    if (diff < bestErr) { bestErr = diff; best = kBauds[i]; }
  }
  return (best && bestErr * 100UL <= best * 12UL) ? best : raw;
}

static void runElectricalProbe() {
  Serial1.end();
  Serial2.end();
  delay(20);

  Serial.println("--- ELECTRICAL PROBE (Hi-Z, non-driving) ---");
  Serial.printf("GPIO%d (Drone TX expected): %s\r\n", PIN_A, classifyPin(PIN_A));
  Serial.printf("GPIO%d (Drone RX expected): %s\r\n", PIN_B, classifyPin(PIN_B));

  EdgeStats eA = measurePin(PIN_A, 1500);
  EdgeStats eB = measurePin(PIN_B, 1500);

  Serial.printf("GPIO%d edges(1.5s)=%lu", PIN_A, (unsigned long)eA.edges);
  if (eA.edges > 0) {
    Serial.printf("  min=%luus (~%lu)  mode=%luus x%lu (~%lu)",
                  (unsigned long)eA.minUs, (unsigned long)snapBaud(eA.minUs),
                  (unsigned long)eA.modeUs, (unsigned long)eA.modeCount,
                  (unsigned long)snapBaud(eA.modeUs));
  }
  Serial.println();

  Serial.printf("GPIO%d edges(1.5s)=%lu", PIN_B, (unsigned long)eB.edges);
  if (eB.edges > 0) {
    Serial.printf("  min=%luus (~%lu)  mode=%luus x%lu (~%lu)",
                  (unsigned long)eB.minUs, (unsigned long)snapBaud(eB.minUs),
                  (unsigned long)eB.modeUs, (unsigned long)eB.modeCount,
                  (unsigned long)snapBaud(eB.modeUs));
  }
  Serial.println();

  if (eA.edges >= 6 && eA.modeUs > 0) {
    uint32_t b = snapBaud(eA.modeUs);
    if (b >= 2400 && b <= 1000000) gActiveBaud = b;
  } else if (eB.edges >= 6 && eB.modeUs > 0) {
    uint32_t b = snapBaud(eB.modeUs);
    if (b >= 2400 && b <= 1000000) gActiveBaud = b;
  }

  Serial1.begin(gActiveBaud, SERIAL_8N1, PIN_A, -1, gInvert);
  Serial2.begin(gActiveBaud, SERIAL_8N1, PIN_B, -1, gInvert);
  Serial.printf("Listening RX-only on GPIO%d (CH_A) and GPIO%d (CH_B) @ %lu baud (%s)\r\n",
                PIN_A, PIN_B, (unsigned long)gActiveBaud, gInvert ? "INV" : "NORM");
}

static void dumpPort(const char* tag, HardwareSerial& port, uint32_t& lastRxMs,
                     uint8_t* buf, uint8_t& len) {
  while (port.available()) {
    int v = port.read();
    if (v < 0) break;
    uint32_t now = millis();
    if (len > 0 && (now - lastRxMs > 15 || len >= 64)) {
      Serial.printf("[%s %lu] (%u B): ", tag, (unsigned long)lastRxMs, len);
      for (uint8_t i = 0; i < len; i++) Serial.printf("%02X ", buf[i]);
      Serial.print(" | ");
      for (uint8_t i = 0; i < len; i++) {
        char c = (buf[i] >= 0x20 && buf[i] < 0x7F) ? (char)buf[i] : '.';
        Serial.print(c);
      }
      Serial.println();
      len = 0;
    }
    buf[len++] = (uint8_t)v;
    lastRxMs = now;
  }
  if (len > 0 && millis() - lastRxMs > 15) {
    Serial.printf("[%s %lu] (%u B): ", tag, (unsigned long)lastRxMs, len);
    for (uint8_t i = 0; i < len; i++) Serial.printf("%02X ", buf[i]);
    Serial.print(" | ");
    for (uint8_t i = 0; i < len; i++) {
      char c = (buf[i] >= 0x20 && buf[i] < 0x7F) ? (char)buf[i] : '.';
      Serial.print(c);
    }
    Serial.println();
    len = 0;
  }
}

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println();
  Serial.println("=== ESP32-S3 PASSIVE DUAL-PIN UART SNIFFER ===");
  Serial.println("Commands: P=probe pins, I=toggle invert, 1..6=set baud (115200,57600,38400,19200,9600,230400)");
  runElectricalProbe();
}

void loop() {
  static uint8_t bufA[64], bufB[64];
  static uint8_t lenA = 0, lenB = 0;
  static uint32_t lastA = 0, lastB = 0;
  static uint32_t lastBeat = 0;

  dumpPort("G18", Serial1, lastA, bufA, lenA);
  dumpPort("G17", Serial2, lastB, bufB, lenB);

  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == 'P' || c == 'p') runElectricalProbe();
    else if (c == 'I' || c == 'i') {
      gInvert = !gInvert;
      Serial1.end(); Serial2.end();
      Serial1.begin(gActiveBaud, SERIAL_8N1, PIN_A, -1, gInvert);
      Serial2.begin(gActiveBaud, SERIAL_8N1, PIN_B, -1, gInvert);
      Serial.printf("Invert=%d @ %lu\r\n", gInvert, (unsigned long)gActiveBaud);
    } else if (c >= '1' && c <= '6') {
      const uint32_t opts[6] = {115200, 57600, 38400, 19200, 9600, 230400};
      gActiveBaud = opts[c - '1'];
      Serial1.end(); Serial2.end();
      Serial1.begin(gActiveBaud, SERIAL_8N1, PIN_A, -1, gInvert);
      Serial2.begin(gActiveBaud, SERIAL_8N1, PIN_B, -1, gInvert);
      Serial.printf("Switched baud to %lu\r\n", (unsigned long)gActiveBaud);
    }
  }

  if (millis() - lastBeat > 5000) {
    lastBeat = millis();
    Serial.printf("[hb %lu] G18=%s G17=%s @ %lu\r\n",
                  (unsigned long)lastBeat,
                  digitalRead(PIN_A) ? "H" : "L",
                  digitalRead(PIN_B) ? "H" : "L",
                  (unsigned long)gActiveBaud);
  }
}
