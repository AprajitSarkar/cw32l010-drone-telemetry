// Safe Drone I2C + NRST + M1 Diagnostic Probe for ESP32-S3
// Wiring (all 3.3V direct, NO series resistor on SDA/SCL/NRST):
//   GPIO 4 <- M1 PWM (already wired)
//   GPIO 5 <- MCU B1 (NRST)   [Input Hi-Z by default; pulled LOW only to pause MCU]
//   GPIO 6 <- MCU B2 (SDA)    [Passive sniff first; Wire I2C when bus idle]
//   GPIO 7 <- MCU B3 (SCL)

#include <Arduino.h>
#include <Wire.h>
#include "soc/gpio_reg.h"
#include "esp_cpu.h"

static const int PIN_M1   = 4;
static const int PIN_NRST = 5;
static const int PIN_SDA  = 6;
static const int PIN_SCL  = 7;

static bool holdReset = false;
static bool streamLive = false;
static uint8_t imuAddr = 0;

struct I2CEdge {
  uint8_t sda;
  uint8_t scl;
};

static inline uint32_t readGpioIn() {
  return REG_READ(GPIO_IN_REG);
}

static void releaseBusHiZ() {
  Wire.end();
  pinMode(PIN_SDA, INPUT);
  pinMode(PIN_SCL, INPUT);
}

static void setResetHold(bool hold) {
  holdReset = hold;
  if (hold) {
    digitalWrite(PIN_NRST, LOW);
    pinMode(PIN_NRST, OUTPUT);
  } else {
    pinMode(PIN_NRST, INPUT);
  }
  delay(25);
}

// Distinguish EXT_PULLUP, FLOATING, or HELD_LOW in 200 us without driving output
static const char* classifyPin(int pin) {
  pinMode(pin, INPUT_PULLUP);
  delayMicroseconds(150);
  int up = digitalRead(pin);
  pinMode(pin, INPUT_PULLDOWN);
  delayMicroseconds(150);
  int dn = digitalRead(pin);
  pinMode(pin, INPUT);
  if (up == 1 && dn == 1) return "EXT_HIGH";
  if (up == 0 && dn == 0) return "LOW";
  return "FLOAT";
}

// Measure M1 PWM frequency / high time over 20 ms
static void measureM1(int &pulsesOut, float &hiUsOut, float &periodUsOut) {
  pinMode(PIN_M1, INPUT);
  const uint32_t mhz = ESP.getCpuFreqMHz();
  uint32_t t0 = esp_cpu_get_cycle_count();
  uint32_t maxCyc = 20000UL * mhz; // 20 ms window
  int prev = (readGpioIn() >> PIN_M1) & 1;
  uint32_t edgeCyc = t0;
  uint32_t riseCyc = 0;
  bool haveRise = false;
  uint32_t hiSum = 0, perSum = 0;
  int hiCnt = 0, perCnt = 0;
  int edges = 0;

  while ((esp_cpu_get_cycle_count() - t0) < maxCyc) {
    int cur = (readGpioIn() >> PIN_M1) & 1;
    if (cur != prev) {
      uint32_t now = esp_cpu_get_cycle_count();
      edges++;
      if (cur == 1) {
        if (haveRise) {
          perSum += (now - riseCyc);
          perCnt++;
        }
        riseCyc = now;
        haveRise = true;
      } else {
        if (haveRise) {
          hiSum += (now - riseCyc);
          hiCnt++;
        }
      }
      prev = cur;
      edgeCyc = now;
    }
  }
  (void)edgeCyc;
  pulsesOut = edges / 2;
  hiUsOut = hiCnt ? ((float)hiSum / hiCnt / mhz) : 0.0f;
  periodUsOut = perCnt ? ((float)perSum / perCnt / mhz) : 0.0f;
}

// Count SCL & SDA transitions passively for msWin ms
static void countBusEdges(int msWin, int &sclEdges, int &sdaEdges) {
  sclEdges = 0;
  sdaEdges = 0;
  uint32_t mhz = ESP.getCpuFreqMHz();
  uint32_t t0 = esp_cpu_get_cycle_count();
  uint32_t maxCyc = (uint32_t)msWin * 1000UL * mhz;
  uint32_t prev = readGpioIn();
  int prevSda = (prev >> PIN_SDA) & 1;
  int prevScl = (prev >> PIN_SCL) & 1;
  while ((esp_cpu_get_cycle_count() - t0) < maxCyc) {
    uint32_t v = readGpioIn();
    int sda = (v >> PIN_SDA) & 1;
    int scl = (v >> PIN_SCL) & 1;
    if (scl != prevScl) { sclEdges++; prevScl = scl; }
    if (sda != prevSda) { sdaEdges++; prevSda = sda; }
  }
}

// Passive high-speed I2C sniffer (non-intrusive, reads GPIO_IN_REG directly)
static void passiveSniffI2C() {
  static I2CEdge buf[4096];
  int n = 0;
  uint32_t mhz = ESP.getCpuFreqMHz();
  uint32_t maxCyc = 15000UL * mhz; // 15 ms capture with interrupts off

  noInterrupts();
  uint32_t v = readGpioIn();
  uint8_t prevSda = (v >> PIN_SDA) & 1;
  uint8_t prevScl = (v >> PIN_SCL) & 1;
  uint32_t t0 = esp_cpu_get_cycle_count();
  while ((esp_cpu_get_cycle_count() - t0) < maxCyc && n < 4096) {
    v = readGpioIn();
    uint8_t sda = (v >> PIN_SDA) & 1;
    uint8_t scl = (v >> PIN_SCL) & 1;
    if (sda != prevSda || scl != prevScl) {
      buf[n++] = {sda, scl};
      prevSda = sda;
      prevScl = scl;
    }
  }
  interrupts();

  Serial.printf("SNIFF: captured %d transitions in 15ms\r\n", n);
  if (n < 4) return;

  bool inFrame = false;
  int bitIdx = 0;
  uint8_t curByte = 0;
  int byteNum = 0;
  int printedFrames = 0;
  uint8_t addrSeen[16] = {0};
  int addrSeenCnt = 0;

  uint8_t pSda = buf[0].sda;
  uint8_t pScl = buf[0].scl;
  for (int i = 1; i < n && printedFrames < 20; i++) {
    uint8_t sda = buf[i].sda;
    uint8_t scl = buf[i].scl;

    if (pScl == 1 && scl == 1 && pSda == 1 && sda == 0) {
      // START / Repeated START
      if (inFrame) Serial.print(" ");
      Serial.print("[S:");
      inFrame = true;
      bitIdx = 0;
      curByte = 0;
      byteNum = 0;
    } else if (pScl == 1 && scl == 1 && pSda == 0 && sda == 1) {
      // STOP
      if (inFrame) {
        Serial.println("]");
        printedFrames++;
        inFrame = false;
      }
    } else if (inFrame && pScl == 0 && scl == 1) {
      // SCL rising edge -> sample SDA
      if (bitIdx < 8) {
        curByte = (curByte << 1) | sda;
        bitIdx++;
      } else {
        // 9th clock = ACK(0)/NACK(1)
        char ack = (sda == 0) ? 'A' : 'N';
        if (byteNum == 0) {
          uint8_t a7 = curByte >> 1;
          char rw = (curByte & 1) ? 'R' : 'W';
          Serial.printf("0x%02X%c%c", a7, rw, ack);
          bool dup = false;
          for (int k = 0; k < addrSeenCnt; k++) if (addrSeen[k] == a7) dup = true;
          if (!dup && addrSeenCnt < 16) addrSeen[addrSeenCnt++] = a7;
        } else {
          Serial.printf(" %02X%c", curByte, ack);
        }
        byteNum++;
        bitIdx = 0;
        curByte = 0;
      }
    }
    pSda = sda;
    pScl = scl;
  }
  if (inFrame) Serial.println("...");
  if (addrSeenCnt > 0) {
    Serial.print("SNIFF_ADDRS:");
    for (int k = 0; k < addrSeenCnt; k++) Serial.printf(" 0x%02X", addrSeen[k]);
    Serial.println();
  }
}

static bool i2cReadReg(uint8_t addr, uint8_t reg, uint8_t *buf, size_t len) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(addr, (uint8_t)len) != len) return false;
  for (size_t i = 0; i < len; i++) buf[i] = Wire.read();
  return true;
}

static bool i2cWriteReg(uint8_t addr, uint8_t reg, uint8_t val) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(val);
  return (Wire.endTransmission() == 0);
}

static void probeICM42607(uint8_t addr) {
  uint8_t who = 0;
  if (!i2cReadReg(addr, 0x75, &who, 1)) return;
  Serial.printf("  -> IMU 0x%02X WHO_AM_I(0x75) = 0x%02X %s\r\n",
                addr, who, (who == 0x60) ? "(ICM-42607-P!)" : "");
  if (who != 0x60 && who != 0x67 && who != 0x47) return;
  imuAddr = addr;

  uint8_t pwr = 0, gcfg = 0, acfg = 0;
  i2cReadReg(addr, 0x1F, &pwr, 1);
  if ((pwr & 0x0F) != 0x0F) {
    i2cWriteReg(addr, 0x1F, 0x0F); // Gyro LN + Accel LN
    delay(35);
    i2cReadReg(addr, 0x1F, &pwr, 1);
  }
  i2cReadReg(addr, 0x20, &gcfg, 1);
  i2cReadReg(addr, 0x21, &acfg, 1);

  uint8_t d[14] = {0};
  if (i2cReadReg(addr, 0x09, d, 14)) {
    int16_t rawT  = (int16_t)((d[0] << 8) | d[1]);
    int16_t rawAx = (int16_t)((d[2] << 8) | d[3]);
    int16_t rawAy = (int16_t)((d[4] << 8) | d[5]);
    int16_t rawAz = (int16_t)((d[6] << 8) | d[7]);
    int16_t rawGx = (int16_t)((d[8] << 8) | d[9]);
    int16_t rawGy = (int16_t)((d[10] << 8) | d[11]);
    int16_t rawGz = (int16_t)((d[12] << 8) | d[13]);

    static const float aScaleTbl[4] = {2048.0f, 4096.0f, 8192.0f, 16384.0f};
    static const float gScaleTbl[4] = {16.4f, 32.8f, 65.5f, 131.0f};
    float aScale = aScaleTbl[(acfg >> 5) & 3];
    float gScale = gScaleTbl[(gcfg >> 5) & 3];
    float tempC = (rawT / 128.0f) + 25.0f;

    Serial.printf("  -> IMU PWR=0x%02X GCFG=0x%02X ACFG=0x%02X | T=%.1fC | "
                  "A=(%.3f, %.3f, %.3f)g | G=(%.1f, %.1f, %.1f)dps\r\n",
                  pwr, gcfg, acfg, tempC,
                  rawAx / aScale, rawAy / aScale, rawAz / aScale,
                  rawGx / gScale, rawGy / gScale, rawGz / gScale);
  }
}

static void probeBaroCandidate(uint8_t addr) {
  const uint8_t regs[] = {0x00, 0x0D, 0x0F, 0xD0, 0xF1};
  Serial.printf("  -> DEV 0x%02X IDs:", addr);
  for (uint8_t r : regs) {
    uint8_t v = 0;
    if (i2cReadReg(addr, r, &v, 1)) {
      Serial.printf(" [0x%02X]=0x%02X", r, v);
    }
  }
  Serial.println();
}

static void runActiveScan() {
  Wire.begin(PIN_SDA, PIN_SCL, 100000);
  Wire.setTimeOut(50);

  Serial.print("I2C_SCAN:");
  uint8_t found[16];
  int cnt = 0;
  for (uint8_t addr = 0x03; addr <= 0x77; addr++) {
    Wire.beginTransmission(addr);
    uint8_t err = Wire.endTransmission();
    if (err == 0) {
      Serial.printf(" 0x%02X", addr);
      if (cnt < 16) found[cnt++] = addr;
    }
  }
  if (cnt == 0) Serial.print(" NONE");
  Serial.println();

  for (int i = 0; i < cnt; i++) {
    uint8_t a = found[i];
    if (a == 0x68 || a == 0x69) {
      probeICM42607(a);
    } else {
      probeBaroCandidate(a);
    }
  }
  if (!streamLive) releaseBusHiZ();
}

static void reportStatus() {
  const char* stRst = holdReset ? "HELD_LOW" : classifyPin(PIN_NRST);
  const char* stSda = classifyPin(PIN_SDA);
  const char* stScl = classifyPin(PIN_SCL);

  int m1Pulses = 0;
  float m1Hi = 0, m1Per = 0;
  measureM1(m1Pulses, m1Hi, m1Per);

  int sclEdges = 0, sdaEdges = 0;
  countBusEdges(35, sclEdges, sdaEdges);

  Serial.printf("[STATUS] NRST(G5)=%s | SDA(G6)=%s | SCL(G7)=%s | "
                "M1(G4)=%dp (hi=%.1fus per=%.1fus) | SCL_edges=%d SDA_edges=%d\r\n",
                stRst, stSda, stScl, m1Pulses, m1Hi, m1Per, sclEdges, sdaEdges);

  if (sclEdges > 10) {
    passiveSniffI2C();
  } else if (strcmp(stSda, "EXT_HIGH") == 0 && strcmp(stScl, "EXT_HIGH") == 0 && sclEdges == 0) {
    runActiveScan();
  }
}

void setup() {
  Serial.begin(115200);
  delay(200);
  pinMode(PIN_M1, INPUT);
  pinMode(PIN_NRST, INPUT);
  pinMode(PIN_SDA, INPUT);
  pinMode(PIN_SCL, INPUT);
  Serial.println("\r\n=== ESP32-S3 DRONE I2C + NRST PROBE READY ===");
  Serial.println("Pins: G4=M1 | G5=NRST(B1) | G6=SDA(B2) | G7=SCL(B3)");
  Serial.println("Cmds: r=hold NRST LOW | R=release NRST | s=sniff | l=live IMU stream");
}

void loop() {
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == 'r') {
      streamLive = false;
      setResetHold(true);
      Serial.println(">> NRST HELD LOW (CW32L010 reset asserted)");
      reportStatus();
    } else if (c == 'R') {
      streamLive = false;
      releaseBusHiZ();
      setResetHold(false);
      Serial.println(">> NRST RELEASED (CW32L010 running)");
      reportStatus();
    } else if (c == 's') {
      streamLive = false;
      releaseBusHiZ();
      passiveSniffI2C();
    } else if (c == 'l') {
      streamLive = !streamLive;
      if (streamLive) {
        setResetHold(true);
        Serial.println(">> LIVE STREAM ON (NRST HELD LOW)");
        runActiveScan();
      } else {
        releaseBusHiZ();
        setResetHold(false);
        Serial.println(">> LIVE STREAM OFF (NRST RELEASED)");
      }
    }
  }

  static uint32_t lastTick = 0;
  uint32_t now = millis();
  if (streamLive) {
    if (now - lastTick >= 100) {
      lastTick = now;
      if (imuAddr) probeICM42607(imuAddr);
      else runActiveScan();
    }
  } else {
    if (now - lastTick >= 1000) {
      lastTick = now;
      reportStatus();
    }
  }
}
