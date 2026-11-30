// Bidirectional UART bridge (Drone FC <-> ESP32-S3 <-> Wi-Fi module)
// Pair 1 (Drone FC): GPIO 17 & GPIO 18
// Pair 2 (WiFi Mod): GPIO 15 & GPIO 16
#include <Arduino.h>
#include "soc/gpio_reg.h"
#include "soc/soc.h"

struct LogBuf {
  uint8_t data[64];
  uint8_t len;
  uint32_t lastMs;
};

struct PinActivity {
  int level;      // 1=HIGH, 0=LOW, -1=FLOAT
  uint32_t edges;
  uint32_t minUs;
  uint32_t modeUs;
};

static uint32_t gBaud = 115200;
static int gFcRx = 18, gFcTx = 17;
static int gWfRx = 15, gWfTx = 16;
static bool gBridgeActive = false;
static bool gForceSwapWf = false;
static LogBuf logFc = {{0}, 0, 0};
static LogBuf logWf = {{0}, 0, 0};

static inline int fastRead(int pin) {
  return (int)((REG_READ(GPIO_IN_REG) >> pin) & 1);
}

static int probePinLevel(int pin) {
  pinMode(pin, INPUT_PULLUP);
  delayMicroseconds(300);
  int up = fastRead(pin);
  pinMode(pin, INPUT_PULLDOWN);
  delayMicroseconds(300);
  int dn = fastRead(pin);
  pinMode(pin, INPUT);
  if (up == 1 && dn == 1) return 1;
  if (up == 0 && dn == 0) return 0;
  return -1;
}

static PinActivity inspectPin(int pin, uint32_t ms) {
  PinActivity a;
  a.level = probePinLevel(pin);
  a.edges = 0;
  a.minUs = 0xFFFFFFFF;
  a.modeUs = 0;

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
        a.edges++;
        if (d < a.minUs) a.minUs = d;
        if (d < 160 && hist[d] < 65535) hist[d]++;
      }
      prev = v;
      prevUs = now;
    }
  }
  uint16_t bestCnt = 0;
  for (int i = 2; i < 160; i++) {
    if (hist[i] > bestCnt) { bestCnt = hist[i]; a.modeUs = (uint32_t)i; }
  }
  return a;
}

static uint32_t snapBaud(uint32_t us) {
  static const uint32_t kRates[] = { 115200, 57600, 38400, 19200, 9600, 230400, 460800 };
  if (us == 0 || us == 0xFFFFFFFF) return 0;
  uint32_t raw = 1000000UL / us;
  uint32_t best = 0, bestErr = 0xFFFFFFFF;
  for (int i = 0; i < 7; i++) {
    uint32_t diff = (raw > kRates[i]) ? (raw - kRates[i]) : (kRates[i] - raw);
    if (diff < bestErr) { bestErr = diff; best = kRates[i]; }
  }
  return (best && bestErr * 100UL <= best * 15UL) ? best : 0;
}

static const char* lvlStr(int l) {
  return l == 1 ? "HIGH" : (l == 0 ? "LOW" : "FLOAT");
}

static void startBridge() {
  Serial1.end();
  Serial2.end();
  pinMode(15, INPUT); pinMode(16, INPUT);
  pinMode(17, INPUT); pinMode(18, INPUT);
  delay(20);

  PinActivity a18 = inspectPin(18, 600);
  PinActivity a17 = inspectPin(17, 600);
  PinActivity a15 = inspectPin(15, 800);
  PinActivity a16 = inspectPin(16, 800);

  Serial.printf("FC  : G18=%s(e=%lu) G17=%s(e=%lu)\r\n",
                lvlStr(a18.level), (unsigned long)a18.edges,
                lvlStr(a17.level), (unsigned long)a17.edges);
  Serial.printf("WIFI: G15=%s(e=%lu,mode=%luus) G16=%s(e=%lu,mode=%luus)\r\n",
                lvlStr(a15.level), (unsigned long)a15.edges, (unsigned long)a15.modeUs,
                lvlStr(a16.level), (unsigned long)a16.edges, (unsigned long)a16.modeUs);

  // Pick FC RX/TX
  if (a18.level == 1 && a17.level != 1) { gFcRx = 18; gFcTx = 17; }
  else if (a17.level == 1 && a18.level != 1) { gFcRx = 17; gFcTx = 18; }
  else if (a18.edges > a17.edges) { gFcRx = 18; gFcTx = 17; }
  else if (a17.edges > a18.edges) { gFcRx = 17; gFcTx = 18; }
  else { gFcRx = 18; gFcTx = 17; }

  // Pick WIFI RX/TX by active traffic first, then level
  if (a15.edges > a16.edges + 2) { gWfRx = 15; gWfTx = 16; }
  else if (a16.edges > a15.edges + 2) { gWfRx = 16; gWfTx = 15; }
  else if (a15.level == 1 && a16.level != 1) { gWfRx = 15; gWfTx = 16; }
  else if (a16.level == 1 && a15.level != 1) { gWfRx = 16; gWfTx = 15; }
  else { gWfRx = 15; gWfTx = 16; }

  if (gForceSwapWf) {
    int tmp = gWfRx; gWfRx = gWfTx; gWfTx = tmp;
  }

  // Auto-snap baud if WIFI TX edges gave clean bit width
  uint32_t wfMode = (gWfRx == 15) ? a15.modeUs : a16.modeUs;
  uint32_t wfEdges = (gWfRx == 15) ? a15.edges : a16.edges;
  if (wfEdges >= 10 && wfMode > 0) {
    uint32_t detected = snapBaud(wfMode);
    if (detected) {
      gBaud = detected;
      Serial.printf("Auto-baud from WIFI activity: %lu\r\n", (unsigned long)gBaud);
    }
  }

  Serial1.begin(gBaud, SERIAL_8N1, gFcRx, gFcTx);
  Serial2.begin(gBaud, SERIAL_8N1, gWfRx, gWfTx);
  gBridgeActive = true;
  Serial.printf("BRIDGE ACTIVE @ %lu baud: FC(RX=%d,TX=%d) <-> WIFI(RX=%d,TX=%d)\r\n",
                (unsigned long)gBaud, gFcRx, gFcTx, gWfRx, gWfTx);
}

static void flushLog(const char* tag, LogBuf& b) {
  if (b.len == 0) return;
  Serial.printf("[%s] (%u B): ", tag, b.len);
  for (uint8_t i = 0; i < b.len; i++) Serial.printf("%02X ", b.data[i]);
  Serial.println();
  b.len = 0;
}

void setup() {
  Serial.begin(115200);
  delay(400);
  Serial.println("\r\n=== ESP32-S3 AUTO-BRIDGE ===");
  Serial.println("Cmds: R=re-detect, S=swap 15/16, 1..5=baud(115200,57600,38400,19200,9600)");
  startBridge();
}

void loop() {
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == 'R' || c == 'r') { gForceSwapWf = false; startBridge(); }
    else if (c == 'S' || c == 's') { gForceSwapWf = !gForceSwapWf; startBridge(); }
    else if (c >= '1' && c <= '5') {
      const uint32_t b[5] = {115200, 57600, 38400, 19200, 9600};
      gBaud = b[c - '1'];
      startBridge();
    }
  }

  if (!gBridgeActive) return;

  uint32_t now = millis();
  while (Serial1.available()) {
    uint8_t v = (uint8_t)Serial1.read();
    Serial2.write(v);
    if (logFc.len >= 64) flushLog("FC->WF", logFc);
    logFc.data[logFc.len++] = v;
    logFc.lastMs = now;
  }
  while (Serial2.available()) {
    uint8_t v = (uint8_t)Serial2.read();
    Serial1.write(v);
    if (logWf.len >= 64) flushLog("WF->FC", logWf);
    logWf.data[logWf.len++] = v;
    logWf.lastMs = now;
  }

  if (logFc.len > 0 && now - logFc.lastMs > 12) flushLog("FC->WF", logFc);
  if (logWf.len > 0 && now - logWf.lastMs > 12) flushLog("WF->FC", logWf);
}
