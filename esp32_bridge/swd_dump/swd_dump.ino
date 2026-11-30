// 100% Safe ARM SWD + High-Speed UART1 Bridge + 50Hz Wi-Fi SSE Dashboard (v18 - S3 & C3 SuperMini)
// Connects to Wi-Fi (wifi_config.h) and serves live dashboard at http://<IP>/ & http://drone.local/
// SSE real-time push stream on port 81 with TCP_NODELAY + auto-reconnect + LED PWM + Soft Power.
// Wiring (ESP32-S3): G18 <-> PA08, G17 <-> PA07, GND <-> GND (NO NRST!)
// Wiring (ESP32-C3 SuperMini): G20(RX) <-> PA08, G21(TX) <-> PA07, GND <-> GND (NO NRST!)
#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <ESPmDNS.h>

#if defined(CONFIG_IDF_TARGET_ESP32C3)
#define DRONE_PIN_A 20
#define DRONE_PIN_B 21
#else
#define DRONE_PIN_A 18
#define DRONE_PIN_B 17
#define DroneUartTx Serial2
#endif

#if __has_include("wifi_config.h")
#include "wifi_config.h"
#else
static const char *WIFI_SSID = "YOUR_WIFI_SSID";
static const char *WIFI_PASS = "YOUR_WIFI_PASSWORD";
#endif

static WebServer server(80);
static WiFiServer sseServer(81);
static WiFiClient sseClients[4];

static int PIN_SWCLK = DRONE_PIN_A;
static int PIN_SWDIO = DRONE_PIN_B;
static int ACTIVE_CLK = -1;
static int ACTIVE_DIO = -1;
static bool ACTIVE_DRM = true;

static bool UART_MODE = false;
static bool USB_STREAM_UTLM = false;
static int UART_RX_PIN = DRONE_PIN_A;
static int UART_TX_PIN = DRONE_PIN_B;
static uint32_t UART_BAUD = 460800UL;
static int UART_SCAN_IDX = 0;
static uint32_t UART_LAST_PKT_MS = 0;
static uint32_t UART_LAST_BYTE_MS = 0;
static uint32_t UART_LAST_SWAP_MS = 0;

struct LiveTelemetry {
  bool valid;
  uint32_t lastRxMs;
  uint32_t pktCount;
  uint32_t seq;
  uint32_t uptimeUs;
  float gx, gy, gz;
  float ax, ay, az;
  float roll, pitch, yaw;
  float baroPa, altM, vbatV;
  uint16_t adcRaw;
  uint16_t m1, m2, m3, m4;
  uint8_t rcThr, rcYaw, rcPit, rcRol;
  uint16_t btnNow, btnLatch;
  uint8_t flags, flags2, powerSt, imuType, auxMode, flowSt;
  float baroTempC;
  int32_t baroTraw;
  uint8_t baroChip, ledMode, ledPct, cmdAck;
  uint8_t oasSt, oasDirs, oasRaw[4];
};

static LiveTelemetry gTel = {};
static uint16_t gSseBtnLatch = 0;
static uint32_t gLastSseSeq = 0;
static uint32_t gLastSseHbMs = 0;
static uint32_t gFpsCount = 0;
static uint32_t gFpsT0 = 0;
static float gFps = 0.0f;
static bool gUartTxOpen = false;
static int gUartTxPin = DRONE_PIN_B;
static uint32_t gUartTxBaud = 460800UL;

static void closeUartTx() {
  if (gUartTxOpen) {
#if defined(CONFIG_IDF_TARGET_ESP32C3)
    bool keepRx = UART_MODE;
    Serial1.end();
    pinMode(gUartTxPin, INPUT);
    gUartTxOpen = false;
    if (keepRx) {
      Serial1.setRxBufferSize(1024);
      Serial1.begin(UART_BAUD, SERIAL_8N1, UART_RX_PIN, -1);
    }
#else
    DroneUartTx.end();
    pinMode(gUartTxPin, INPUT);
    gUartTxOpen = false;
#endif
  }
}

static void stopUartBridge() {
  bool wasUart = UART_MODE;
  UART_MODE = false;
  USB_STREAM_UTLM = false;
  closeUartTx();
  if (wasUart) {
    Serial1.end();
  }
}

static inline void swdDelay() {
  delayMicroseconds(2);
}

static void allHiZ() {
  closeUartTx();
#if defined(CONFIG_IDF_TARGET_ESP32C3)
  const int p[] = {DRONE_PIN_A, DRONE_PIN_B};
#else
  const int p[] = {4, 7, 15, 16, 17, 18};
#endif
  for (int x : p) pinMode(x, INPUT);
}

static void swdDrive() {
  digitalWrite(PIN_SWCLK, HIGH);
  pinMode(PIN_SWCLK, OUTPUT);
  digitalWrite(PIN_SWDIO, HIGH);
  pinMode(PIN_SWDIO, OUTPUT);
}

static inline void swdWriteBit(int bit) {
  digitalWrite(PIN_SWDIO, bit ? HIGH : LOW);
  digitalWrite(PIN_SWCLK, LOW);  swdDelay();
  digitalWrite(PIN_SWCLK, HIGH); swdDelay();
}

static inline int swdReadBit() {
  digitalWrite(PIN_SWCLK, LOW);  swdDelay();
  int v = digitalRead(PIN_SWDIO);
  digitalWrite(PIN_SWCLK, HIGH); swdDelay();
  return v;
}

static inline void swdClockCycle() {
  digitalWrite(PIN_SWCLK, LOW);  swdDelay();
  digitalWrite(PIN_SWCLK, HIGH); swdDelay();
}

static void swdLineReset() {
  pinMode(PIN_SWDIO, OUTPUT);
  for (int i = 0; i < 56; i++) swdWriteBit(1);
}

static void swdJtagToSwd() {
  swdLineReset();
  uint16_t seq = 0xE79E;
  for (int i = 0; i < 16; i++) swdWriteBit((seq >> i) & 1);
  swdLineReset();
  for (int i = 0; i < 8; i++) swdWriteBit(0);
}

static void swdDormantToSwd() {
  swdLineReset();
  const uint8_t alert[16] = {
    0x92, 0xF3, 0x09, 0x62, 0x95, 0x2D, 0x85, 0x86,
    0xE9, 0xAF, 0xDD, 0xE3, 0xA2, 0x0E, 0xBC, 0x19
  };
  for (int b = 0; b < 16; b++)
    for (int k = 0; k < 8; k++) swdWriteBit((alert[b] >> k) & 1);
  for (int i = 0; i < 4; i++) swdWriteBit(0);
  uint8_t act = 0x1A;
  for (int k = 0; k < 8; k++) swdWriteBit((act >> k) & 1);
  swdJtagToSwd();
}

static uint8_t swdBuildHdr(bool ap, bool rnw, uint8_t regIdx) {
  uint8_t a2 = regIdx & 1;
  uint8_t a3 = (regIdx >> 1) & 1;
  uint8_t p  = (ap ? 1 : 0) ^ (rnw ? 1 : 0) ^ a2 ^ a3;
  return (uint8_t)(1 | ((ap ? 1 : 0) << 1) | ((rnw ? 1 : 0) << 2) | (a2 << 3) | (a3 << 4) | (p << 5) | (1 << 7));
}

static int swdTransferOnce(bool ap, bool rnw, uint8_t regIdx, uint32_t &data) {
  uint8_t hdr = swdBuildHdr(ap, rnw, regIdx);
  pinMode(PIN_SWDIO, OUTPUT);
  for (int i = 0; i < 8; i++) swdWriteBit((hdr >> i) & 1);

  pinMode(PIN_SWDIO, INPUT_PULLUP);
  swdClockCycle();

  int ack = 0;
  for (int i = 0; i < 3; i++) ack |= (swdReadBit() << i);

  if (ack != 1) {
    swdClockCycle();
    pinMode(PIN_SWDIO, OUTPUT);
    for (int i = 0; i < 8; i++) swdWriteBit(0);
    return ack;
  }

  if (rnw) {
    uint32_t val = 0;
    int ones = 0;
    for (int i = 0; i < 32; i++) {
      int b = swdReadBit();
      if (b) { val |= (1UL << i); ones++; }
    }
    int par = swdReadBit();
    swdClockCycle();
    pinMode(PIN_SWDIO, OUTPUT);
    for (int i = 0; i < 8; i++) swdWriteBit(0);
    if ((ones & 1) != par) return 9;
    data = val;
    return 1;
  } else {
    swdClockCycle();
    pinMode(PIN_SWDIO, OUTPUT);
    uint32_t val = data;
    int ones = 0;
    for (int i = 0; i < 32; i++) {
      int b = (val >> i) & 1;
      ones += b;
      swdWriteBit(b);
    }
    swdWriteBit(ones & 1);
    for (int i = 0; i < 8; i++) swdWriteBit(0);
    return 1;
  }
}

static int swdTransfer(bool ap, bool rnw, uint8_t regIdx, uint32_t &data) {
  for (int retry = 0; retry < 32; retry++) {
    int ack = swdTransferOnce(ap, rnw, regIdx, data);
    if (ack != 2) return ack;
    delayMicroseconds(20);
  }
  return 2;
}

static bool swdReadDP(uint8_t r, uint32_t &v) { return swdTransfer(false, true, r, v) == 1; }
static bool swdWriteDP(uint8_t r, uint32_t v) { return swdTransfer(false, false, r, v) == 1; }
static bool swdReadAP(uint8_t r, uint32_t &v) {
  uint32_t d = 0;
  if (swdTransfer(true, true, r, d) != 1) return false;
  return swdReadDP(3, v);
}
static bool swdWriteAP(uint8_t r, uint32_t v) { return swdTransfer(true, false, r, v) == 1; }

static bool swdMemRead32(uint32_t addr, uint32_t &val, int &ackOut) {
  uint32_t tar = addr;
  ackOut = swdTransfer(true, false, 1, tar);
  if (ackOut != 1) return false;
  uint32_t d = 0;
  ackOut = swdTransfer(true, true, 3, d);
  if (ackOut != 1) return false;
  ackOut = swdTransfer(false, true, 3, val);
  return (ackOut == 1);
}

static bool swdMemWrite32(uint32_t addr, uint32_t val, int &ackOut) {
  uint32_t tar = addr;
  ackOut = swdTransfer(true, false, 1, tar);
  if (ackOut != 1) return false;
  uint32_t v = val;
  ackOut = swdTransfer(true, false, 3, v);
  if (ackOut != 1) return false;
  uint32_t d = 0;
  ackOut = swdTransfer(false, true, 3, d);
  return (ackOut == 1);
}

static bool tryPairInit(int clk, int dio, bool useDormant, uint32_t &dpidr, uint32_t &ctrl, uint32_t &apidr) {
  PIN_SWCLK = clk;
  PIN_SWDIO = dio;
  swdDrive();
  if (useDormant) swdDormantToSwd();
  else swdJtagToSwd();

  dpidr = 0;
  int ackDp = swdTransfer(false, true, 0, dpidr);
  if (ackDp != 1 || dpidr == 0 || dpidr == 0xFFFFFFFFUL) {
    allHiZ();
    return false;
  }

  swdWriteDP(0, 0x0000001EUL);
  swdWriteDP(2, 0x00000000UL);
  swdWriteDP(1, 0x50000000UL);
  ctrl = 0;
  for (int i = 0; i < 20; i++) {
    if (swdReadDP(1, ctrl) && (ctrl & 0xA0000000UL) == 0xA0000000UL) break;
    delay(1);
  }
  swdWriteDP(2, 0x000000F0UL);
  apidr = 0;
  swdReadAP(3, apidr);
  swdWriteDP(2, 0x00000000UL);
  uint32_t csw = 0;
  if (swdReadAP(0, csw)) swdWriteAP(0, (csw & ~0x3FUL) | 0x02UL);
  else swdWriteAP(0, 0x23000002UL);

  ACTIVE_CLK = clk;
  ACTIVE_DIO = dio;
  ACTIVE_DRM = useDormant;
  return true;
}

static bool swdConnect(uint32_t &dpidr, uint32_t &ctrl, uint32_t &apidr) {
  if (ACTIVE_CLK > 0) {
    if (tryPairInit(ACTIVE_CLK, ACTIVE_DIO, ACTIVE_DRM, dpidr, ctrl, apidr)) return true;
  }
  const int clks[4] = {DRONE_PIN_A, DRONE_PIN_B, DRONE_PIN_A, DRONE_PIN_B};
  const int dios[4] = {DRONE_PIN_B, DRONE_PIN_A, DRONE_PIN_B, DRONE_PIN_A};
  const bool drms[4] = {true, false, false, true};
  for (int i = 0; i < 4; i++) {
    if (tryPairInit(clks[i], dios[i], drms[i], dpidr, ctrl, apidr)) return true;
  }
  return false;
}

static bool swdHalt(bool halt) {
  int ack = 0;
  return swdMemWrite32(0xE000EDF0UL, halt ? 0xA05F0003UL : 0xA05F0001UL, ack);
}

static bool swdWriteCoreReg(uint8_t reg, uint32_t val) {
  int ack = 0;
  if (!swdMemWrite32(0xE000EDF8UL, val, ack)) return false;
  if (!swdMemWrite32(0xE000EDF4UL, 0x00010000UL | reg, ack)) return false;
  for (int i = 0; i < 50; i++) {
    uint32_t dh = 0;
    if (swdMemRead32(0xE000EDF0UL, dh, ack) && (dh & 0x00010000UL)) return true;
    delayMicroseconds(20);
  }
  return false;
}

static void cmdProbe(bool doDump) {
  uint32_t dpidr = 0, ctrl = 0, apidr = 0;
  if (!swdConnect(dpidr, ctrl, apidr)) {
    Serial.println("ERR NOCONN");
    allHiZ();
    return;
  }
  int ack = 0;
  uint32_t cpuid = 0, dhcsr = 0, sram0 = 0, mbMagic = 0, mbCnt = 0;
  uint32_t f0 = 0, f1 = 0;
  swdMemRead32(0xE000ED00UL, cpuid, ack);
  swdMemRead32(0xE000EDF0UL, dhcsr, ack);
  int ackF = 0;
  bool okF0 = swdMemRead32(0x00000000UL, f0, ackF);
  swdMemRead32(0x00000004UL, f1, ack);
  swdMemRead32(0x20000000UL, sram0, ack);
  swdMemRead32(0x20000F00UL, mbMagic, ack);
  swdMemRead32(0x20000F04UL, mbCnt, ack);

  Serial.printf("OK PROBE CLK=G%d DIO=G%d DPIDR=0x%08lX AP=0x%08lX CPUID=0x%08lX DHCSR=0x%08lX FLASH=%08lX:%08lX SRAM0=0x%08lX MB=%08lX:%lu\r\n",
                ACTIVE_CLK, ACTIVE_DIO, (unsigned long)dpidr, (unsigned long)apidr,
                (unsigned long)cpuid, (unsigned long)dhcsr,
                (unsigned long)f0, (unsigned long)f1, (unsigned long)sram0,
                (unsigned long)mbMagic, (unsigned long)mbCnt);

  if (doDump && okF0) {
    swdHalt(true);
    Serial.println("=== DUMP_START 65536 ===");
    for (uint32_t addr = 0; addr < 0x10000UL; addr += 16) {
      uint32_t w[4];
      bool lineOk = true;
      for (int k = 0; k < 4; k++) {
        int a = 0;
        if (!swdMemRead32(addr + k * 4, w[k], a)) {
          swdWriteDP(0, 0x1EUL);
          w[k] = 0xFFFFFFFFUL;
          lineOk = false;
        }
      }
      Serial.printf("%04lX:%08lX%08lX%08lX%08lX%s\r\n",
                    (unsigned long)addr,
                    (unsigned long)w[0], (unsigned long)w[1],
                    (unsigned long)w[2], (unsigned long)w[3],
                    lineOk ? "" : "!");
      if ((addr & 0x3FF) == 0) yield();
    }
    Serial.println("=== DUMP_END ===");
  }
  allHiZ();
}

static bool flashWaitIdle(uint32_t &isrOut) {
  int ack = 0;
  for (int i = 0; i < 2000; i++) {
    if (swdMemRead32(0x40022024UL, isrOut, ack) && !(isrOut & 0x20UL)) return true;
    delayMicroseconds(50);
  }
  return false;
}

static bool flashEnsureReady(uint32_t &cr1Save) {
  int ack = 0;
  uint32_t ahben = 0;
  if (!swdMemRead32(0x40004030UL, ahben, ack)) return false;
  if (!swdMemWrite32(0x40004030UL, 0x5A5A0000UL | (ahben & 0xFFFFUL) | 0x02UL, ack)) return false;
  uint32_t cr1 = 0;
  if (!swdMemRead32(0x40022000UL, cr1, ack)) return false;
  cr1Save = cr1 & 0xFFFFUL;
  if (!swdMemWrite32(0x40022008UL, 0x5A5AFFFFUL, ack)) return false;
  if (!swdMemWrite32(0x40022028UL, 0x00000000UL, ack)) return false;
  uint32_t isr = 0;
  return flashWaitIdle(isr);
}

static void startUartBridge(bool usbStream) {
  allHiZ();
  stopUartBridge();
  UART_SCAN_IDX = 0;
  UART_RX_PIN = DRONE_PIN_A;
  UART_TX_PIN = DRONE_PIN_B;
  UART_BAUD = 460800UL;
  Serial1.setRxBufferSize(1024);
  Serial1.begin(UART_BAUD, SERIAL_8N1, UART_RX_PIN, -1);
  UART_MODE = true;
  USB_STREAM_UTLM = usbStream;
  UART_LAST_PKT_MS = millis();
  UART_LAST_BYTE_MS = millis();
  UART_LAST_SWAP_MS = millis();
}

static void sendUartBytes(const uint8_t *buf, size_t len) {
  if (!UART_MODE) startUartBridge(false);
  uint32_t baud = (gTel.valid && (millis() - gTel.lastRxMs < 1500)) ? UART_BAUD : 460800UL;
  int txPin = (gTel.valid && (millis() - gTel.lastRxMs < 1500)) ? UART_TX_PIN : DRONE_PIN_B;

#if defined(CONFIG_IDF_TARGET_ESP32C3)
  if (!gUartTxOpen || gUartTxPin != txPin || gUartTxBaud != baud) {
    gUartTxPin = txPin;
    gUartTxBaud = baud;
    if (UART_BAUD != baud) {
      UART_BAUD = baud;
      Serial1.updateBaudRate(baud);
    }
    Serial1.setPins(UART_RX_PIN, txPin);
    gUartTxOpen = true;
    delay(4);
    Serial1.write(0xFFU);
    Serial1.flush();
    delay(6);
  }
  for (size_t i = 0; i < len; i++) {
    Serial1.write(buf[i]);
    Serial1.flush();
    delay(6); // >2 full sensor loop passes so CW32L010 single-byte RDR never overruns
  }
#else
  if (!gUartTxOpen || gUartTxPin != txPin || gUartTxBaud != baud) {
    closeUartTx();
    gUartTxPin = txPin;
    gUartTxBaud = baud;
    DroneUartTx.begin(baud, SERIAL_8N1, -1, txPin);
    gUartTxOpen = true;
    delay(4);
    DroneUartTx.write(0xFFU);
    DroneUartTx.flush();
    delay(6);
  }
  for (size_t i = 0; i < len; i++) {
    DroneUartTx.write(buf[i]);
    DroneUartTx.flush();
    delay(6); // >2 full sensor loop passes so CW32L010 single-byte RDR never overruns
  }
#endif
}

static void sendDroneUartCmd(uint8_t cmd, uint8_t val) {
  const uint8_t pkt[4] = {0xAAU, 0x55U, cmd, val};
  sendUartBytes(pkt, sizeof(pkt));
}

static bool trySwdWakeDrone() {
  stopUartBridge();
  uint32_t dpidr = 0, ctrl = 0, apidr = 0;
  bool ok = swdConnect(dpidr, ctrl, apidr);
  if (ok) {
    int ack = 0;
    uint32_t w = 0, dir = 0;
    if (swdMemRead32(0x48000100UL, dir, ack)) {
      swdMemWrite32(0x48000100UL, dir & ~4UL, ack);
      swdMemWrite32(0x4800015CUL, 4UL, ack);
    }
    if (swdMemRead32(0x20000BD8UL, w, ack)) {
      ok = swdMemWrite32(0x20000BD8UL, (w & 0x00FFFFFFUL) | 0x01000000UL, ack);
    } else {
      ok = false;
    }
  }
  allHiZ();
  startUartBridge(false);
  return ok;
}

static void handleLine(char *line) {
  while (*line == ' ' || *line == '\t' || *line == '\r' || *line == '\n') line++;
  int len = strlen(line);
  while (len > 0 && (line[len - 1] == '\r' || line[len - 1] == '\n' || line[len - 1] == ' ')) line[--len] = 0;
  if (len == 0) return;

  char cmd = line[0];
  if (cmd == 'U') {
    startUartBridge(true);
    Serial.printf("OK U RX=G%d TX=G%d(HiZ) BAUD=%lu\r\n", UART_RX_PIN, UART_TX_PIN, (unsigned long)UART_BAUD);
    return;
  }
  if (cmd == 'u' && len == 1) {
    stopUartBridge();
    allHiZ();
    Serial.println("OK u");
    return;
  }
  if (cmd == 'I' && len == 1) {
    Serial.printf("WIFI=%s IP=%s\r\n",
                  WiFi.status() == WL_CONNECTED ? "OK" : "CONNECTING",
                  WiFi.localIP().toString().c_str());
    return;
  }
  if (cmd == 'B' && UART_MODE) {
    uint8_t tmp[32];
    size_t n = 0;
    char *tok = strtok(line + 1, " ");
    while (tok && n < sizeof(tmp)) {
      tmp[n++] = (uint8_t)strtoul(tok, NULL, 16);
      tok = strtok(NULL, " ");
    }
    if (n > 0) sendUartBytes(tmp, n);
    Serial.println("OK B");
    return;
  }

  stopUartBridge();
  if (cmd == 'i' && len == 1) {
    allHiZ();
    for (int p : {DRONE_PIN_B, DRONE_PIN_A}) {
      pinMode(p, INPUT);          delayMicroseconds(50); int f = digitalRead(p);
      pinMode(p, INPUT_PULLUP);   delayMicroseconds(50); int u = digitalRead(p);
      pinMode(p, INPUT_PULLDOWN); delayMicroseconds(50); int d = digitalRead(p);
      pinMode(p, INPUT);
      Serial.printf("PIN G%d=%d/%d/%d ", p, f, u, d);
    }
    Serial.println();
    for (int rx : {DRONE_PIN_A, DRONE_PIN_B}) {
      Serial1.begin(115200, SERIAL_8N1, rx, -1);
      uint32_t t0 = millis();
      int n = 0;
      Serial.printf("RAW_G%d:", rx);
      while (millis() - t0 < 250 && n < 48) {
        if (Serial1.available()) { Serial.printf(" %02X", (uint8_t)Serial1.read()); n++; }
      }
      Serial1.end();
      Serial.printf(" (%dB)\r\n", n);
    }
    allHiZ();
    return;
  }
  if (cmd == 'p' && len == 1) { cmdProbe(false); return; }
  if (cmd == 'd' && len == 1) { cmdProbe(true);  return; }

  uint32_t dpidr = 0, ctrl = 0, apidr = 0;
  if (!swdConnect(dpidr, ctrl, apidr)) {
    Serial.println("ERR NOCONN");
    allHiZ();
    return;
  }

  int ack = 0;
  if (cmd == 'T') {
    uint32_t w[9] = {0};
    swdWriteAP(0, 0x23000012UL);
    uint32_t tar = 0x20000F00UL;
    bool ok = (swdTransfer(true, false, 1, tar) == 1);
    uint32_t dummy = 0;
    if (ok) ok = (swdTransfer(true, true, 3, dummy) == 1);
    for (int i = 0; i < 8 && ok; i++) ok = (swdTransfer(true, true, 3, w[i]) == 1);
    if (ok) ok = (swdTransfer(false, true, 3, w[8]) == 1);
    swdWriteAP(0, 0x23000002UL);
    if (!ok) {
      swdWriteDP(0, 0x1EUL);
      Serial.println("ERR T SWD");
    } else if (w[0] != 0x54454C4DUL) {
      Serial.printf("ERR NOTELM %08lX\r\n", (unsigned long)w[0]);
    } else {
      Serial.printf("TLM %08lX,%08lX,%08lX,%08lX,%08lX,%08lX,%08lX,%08lX\r\n",
                    (unsigned long)w[1], (unsigned long)w[2], (unsigned long)w[3], (unsigned long)w[4],
                    (unsigned long)w[5], (unsigned long)w[6], (unsigned long)w[7], (unsigned long)w[8]);
    }
  }
  else if (cmd == 'H') {
    bool ok = swdHalt(true);
    uint32_t dh = 0;
    swdMemRead32(0xE000EDF0UL, dh, ack);
    Serial.printf("%s H DHCSR=0x%08lX\r\n", ok ? "OK" : "ERR", (unsigned long)dh);
  }
  else if (cmd == 'G') {
    bool ok = swdHalt(false);
    uint32_t dh = 0;
    swdMemRead32(0xE000EDF0UL, dh, ack);
    Serial.printf("%s G DHCSR=0x%08lX\r\n", ok ? "OK" : "ERR", (unsigned long)dh);
  }
  else if (cmd == 'S') {
    swdMemWrite32(0xE000EDFCUL, 0x00000000UL, ack);
    swdMemWrite32(0xE000ED0CUL, 0x05FA0004UL, ack);
    allHiZ();
    delay(30);
    Serial.println("OK S");
    return;
  }
  else if (cmd == 'Q') {
    swdHalt(true);
    swdMemWrite32(0xE000EDFCUL, 0x00000001UL, ack);
    swdMemWrite32(0xE000ED0CUL, 0x05FA0004UL, ack);
    allHiZ();
    delay(25);
    bool ok = swdConnect(dpidr, ctrl, apidr);
    uint32_t dh = 0, pc = 0;
    if (ok) {
      swdMemWrite32(0xE000EDFCUL, 0x00000000UL, ack);
      swdMemRead32(0xE000EDF0UL, dh, ack);
      swdMemWrite32(0xE000EDF4UL, 15, ack);
      swdMemRead32(0xE000EDF8UL, pc, ack);
    }
    Serial.printf("%s Q DHCSR=0x%08lX PC=0x%08lX\r\n", ok ? "OK" : "ERR", (unsigned long)dh, (unsigned long)pc);
  }
  else if (cmd == 'X') {
    char *tok = strtok(line + 1, " ");
    uint32_t sp = tok ? strtoul(tok, NULL, 16) : 0x20000F00UL;
    tok = strtok(NULL, " ");
    uint32_t pc = tok ? strtoul(tok, NULL, 16) : 0x20000000UL;
    bool ok = swdHalt(true);
    swdMemWrite32(0xE000E180UL, 0xFFFFFFFFUL, ack);
    swdMemWrite32(0xE000E280UL, 0xFFFFFFFFUL, ack);
    swdMemWrite32(0xE000E010UL, 0x00000000UL, ack);
    swdMemWrite32(0xE000ED08UL, 0x20000000UL, ack);
    ok = ok && swdWriteCoreReg(13, sp);
    ok = ok && swdWriteCoreReg(17, sp);
    ok = ok && swdWriteCoreReg(14, 0xFFFFFFFFUL);
    ok = ok && swdWriteCoreReg(15, pc & ~1UL);
    ok = ok && swdWriteCoreReg(16, 0x01000000UL);
    ok = ok && swdHalt(false);
    Serial.printf("%s X SP=%08lX PC=%08lX\r\n", ok ? "OK" : "ERR", (unsigned long)sp, (unsigned long)pc);
  }
  else if (cmd == 'R') {
    char *tok = strtok(line + 1, " ");
    uint32_t addr = tok ? strtoul(tok, NULL, 16) : 0;
    tok = strtok(NULL, " ");
    int cnt = tok ? atoi(tok) : 1;
    if (cnt < 1) cnt = 1;
    if (cnt > 64) cnt = 64;
    Serial.printf("MEM %08lX:", (unsigned long)addr);
    for (int i = 0; i < cnt; i++) {
      uint32_t v = 0;
      if (!swdMemRead32(addr + i * 4, v, ack)) {
        swdWriteDP(0, 0x1EUL);
        Serial.println(" ERR");
        allHiZ();
        return;
      }
      Serial.printf("%08lX", (unsigned long)v);
    }
    Serial.println();
  }
  else if (cmd == 'W') {
    char *tok = strtok(line + 1, " ");
    uint32_t addr = tok ? strtoul(tok, NULL, 16) : 0;
    tok = strtok(NULL, " ");
    int cnt = tok ? atoi(tok) : 0;
    if (cnt < 1 || cnt > 32) { Serial.println("ERR W ARG"); allHiZ(); return; }
    uint32_t xorSum = 0;
    bool ok = true;
    for (int i = 0; i < cnt; i++) {
      tok = strtok(NULL, " ");
      if (!tok) { ok = false; break; }
      uint32_t w = strtoul(tok, NULL, 16);
      if (!swdMemWrite32(addr + i * 4, w, ack)) { ok = false; break; }
      uint32_t rb = 0;
      if (!swdMemRead32(addr + i * 4, rb, ack) || rb != w) { ok = false; break; }
      xorSum ^= w;
    }
    Serial.printf("%s W %08lX %d %08lX\r\n", ok ? "OK" : "ERR", (unsigned long)addr, cnt, (unsigned long)xorSum);
  }
  else if (cmd == 'E') {
    char *tok = strtok(line + 1, " ");
    uint32_t addr = (tok ? strtoul(tok, NULL, 16) : 0) & ~0x1FFUL;
    uint32_t cr1Save = 0, isr = 0;
    bool ok = swdHalt(true) && flashEnsureReady(cr1Save);
    if (ok) {
      ok = swdMemWrite32(0x40022000UL, 0x5A5A0000UL | ((cr1Save & ~3UL) | 2UL), ack);
      ok = ok && swdMemWrite32(addr, 0x00000000UL, ack);
      ok = ok && flashWaitIdle(isr);
      swdMemWrite32(0x40022000UL, 0x5A5A0000UL | (cr1Save & ~3UL), ack);
      swdMemWrite32(0x40022008UL, 0x5A5A0000UL, ack);
    }
    Serial.printf("%s E %08lX ISR=%08lX\r\n", ok ? "OK" : "ERR", (unsigned long)addr, (unsigned long)isr);
  }
  else if (cmd == 'P') {
    char *tok = strtok(line + 1, " ");
    uint32_t addr = tok ? strtoul(tok, NULL, 16) : 0;
    tok = strtok(NULL, " ");
    int cnt = tok ? atoi(tok) : 0;
    if (cnt < 1 || cnt > 32 || (addr & 3)) { Serial.println("ERR P ARG"); allHiZ(); return; }
    uint32_t buf[32];
    for (int i = 0; i < cnt; i++) {
      tok = strtok(NULL, " ");
      if (!tok) { Serial.println("ERR P TOK"); allHiZ(); return; }
      buf[i] = strtoul(tok, NULL, 16);
    }
    uint32_t cr1Save = 0, isr = 0, xorSum = 0;
    bool ok = swdHalt(true) && flashEnsureReady(cr1Save);
    if (ok) {
      ok = swdMemWrite32(0x40022000UL, 0x5A5A0000UL | ((cr1Save & ~3UL) | 1UL), ack);
      for (int i = 0; i < cnt && ok; i++) {
        ok = swdMemWrite32(addr + i * 4, buf[i], ack) && flashWaitIdle(isr);
      }
      swdMemWrite32(0x40022000UL, 0x5A5A0000UL | (cr1Save & ~3UL), ack);
      swdMemWrite32(0x40022008UL, 0x5A5A0000UL, ack);
      for (int i = 0; i < cnt && ok; i++) {
        uint32_t rb = 0;
        if (!swdMemRead32(addr + i * 4, rb, ack) || rb != buf[i]) ok = false;
        xorSum ^= buf[i];
      }
    }
    Serial.printf("%s P %08lX %d %08lX ISR=%08lX\r\n",
                  ok ? "OK" : "ERR", (unsigned long)addr, cnt,
                  (unsigned long)xorSum, (unsigned long)isr);
  }
  else {
    Serial.printf("ERR CMD %s\r\n", line);
  }
  allHiZ();
}

static uint16_t calcModbusCrc(const uint8_t *buf, int len) {
  uint16_t crc = 0xFFFFU;
  for (int i = 0; i < len; i++) {
    crc ^= buf[i];
    for (int b = 0; b < 8; b++) crc = (crc & 1U) ? ((crc >> 1) ^ 0xA001U) : (crc >> 1);
  }
  return crc;
}

static int lipoPct(float v) {
  if (v <= 3.30f) return 0;
  if (v >= 4.20f) return 100;
  return (int)((v - 3.30f) * (100.0f / 0.90f));
}

static bool sseReady[4] = {false, false, false, false};
static uint32_t sseConnMs[4] = {0, 0, 0, 0};

static void decodeUtlmPacket(const uint8_t *p, uint8_t pktLen) {
  if (pktLen == 96U || pktLen == 90U || pktLen == 80U) {
    memcpy(&gTel.seq,      p + 0,  4);
    memcpy(&gTel.uptimeUs, p + 4,  4);
    memcpy(&gTel.gx,       p + 8,  4);
    memcpy(&gTel.gy,       p + 12, 4);
    memcpy(&gTel.gz,       p + 16, 4);
    memcpy(&gTel.ax,       p + 20, 4);
    memcpy(&gTel.ay,       p + 24, 4);
    memcpy(&gTel.az,       p + 28, 4);
    memcpy(&gTel.roll,     p + 32, 4);
    memcpy(&gTel.pitch,    p + 36, 4);
    memcpy(&gTel.yaw,      p + 40, 4);
    memcpy(&gTel.baroPa,   p + 44, 4);
    memcpy(&gTel.altM,     p + 48, 4);
    memcpy(&gTel.vbatV,    p + 52, 4);
    memcpy(&gTel.adcRaw,   p + 56, 2);
    memcpy(&gTel.m1,       p + 58, 2);
    memcpy(&gTel.m2,       p + 60, 2);
    memcpy(&gTel.m3,       p + 62, 2);
    memcpy(&gTel.m4,       p + 64, 2);
    gTel.rcThr   = p[66];
    gTel.rcYaw   = p[67];
    gTel.rcPit   = p[68];
    gTel.rcRol   = p[69];
    memcpy(&gTel.btnNow,   p + 70, 2);
    memcpy(&gTel.btnLatch, p + 72, 2);
    gTel.flags   = p[74];
    gTel.flags2  = p[75];
    gTel.powerSt = p[76];
    gTel.imuType = p[77];
    gTel.auxMode = p[78];
    gTel.flowSt  = p[79];
    if (pktLen >= 90U) {
      int16_t bt100 = 0;
      memcpy(&bt100, p + 80, 2);
      gTel.baroTempC = bt100 / 100.0f;
      memcpy(&gTel.baroTraw, p + 82, 4);
      gTel.baroChip = p[86];
      gTel.ledMode  = p[87];
      gTel.ledPct   = p[88];
      gTel.cmdAck   = p[89];
    } else {
      gTel.baroTempC = 0.0f;
      gTel.baroTraw  = 0;
      gTel.baroChip  = 0;
      gTel.ledMode   = 0;
      gTel.ledPct    = 100;
      gTel.cmdAck    = 0;
    }
    if (pktLen == 96U) {
      gTel.oasSt     = p[90];
      gTel.oasDirs   = p[91];
      gTel.oasRaw[0] = p[92];
      gTel.oasRaw[1] = p[93];
      gTel.oasRaw[2] = p[94];
      gTel.oasRaw[3] = p[95];
    } else {
      gTel.oasSt = 0; gTel.oasDirs = 0;
      memset(gTel.oasRaw, 0, sizeof(gTel.oasRaw));
    }
  } else {
    int16_t gxi, gyi, gzi, axi, ayi, azi;
    uint16_t rt, ry, rp, rr;
    memcpy(&gTel.seq,      p + 0,  4);
    memcpy(&gTel.uptimeUs, p + 4,  4);
    memcpy(&gxi, p + 8,  2); memcpy(&gyi, p + 10, 2); memcpy(&gzi, p + 12, 2);
    memcpy(&axi, p + 14, 2); memcpy(&ayi, p + 16, 2); memcpy(&azi, p + 18, 2);
    gTel.gx = gxi * (2000.0f / 32768.0f);
    gTel.gy = gyi * (2000.0f / 32768.0f);
    gTel.gz = gzi * (2000.0f / 32768.0f);
    gTel.ax = (axi / 2048.0f) * 9.80665f;
    gTel.ay = (ayi / 2048.0f) * 9.80665f;
    gTel.az = (azi / 2048.0f) * 9.80665f;
    memcpy(&gTel.roll,     p + 20, 4);
    memcpy(&gTel.pitch,    p + 24, 4);
    memcpy(&gTel.yaw,      p + 28, 4);
    memcpy(&gTel.baroPa,   p + 32, 4);
    memcpy(&gTel.altM,     p + 36, 4);
    memcpy(&gTel.vbatV,    p + 40, 4);
    memcpy(&gTel.adcRaw,   p + 44, 2);
    memcpy(&gTel.m1,       p + 46, 2);
    memcpy(&gTel.m2,       p + 48, 2);
    memcpy(&gTel.m3,       p + 50, 2);
    memcpy(&gTel.m4,       p + 52, 2);
    memcpy(&rt, p + 54, 2); memcpy(&ry, p + 56, 2);
    memcpy(&rp, p + 58, 2); memcpy(&rr, p + 60, 2);
    gTel.rcThr = (uint8_t)rt; gTel.rcYaw = (uint8_t)ry;
    gTel.rcPit = (uint8_t)rp; gTel.rcRol = (uint8_t)rr;
    gTel.btnNow   = 0;
    gTel.btnLatch = 0;
    gTel.flags    = p[62];
    gTel.flags2   = 0;
    gTel.powerSt  = p[63];
    gTel.imuType  = 0;
    gTel.auxMode  = 0;
    gTel.flowSt   = 0;
    gTel.baroTempC = 0.0f;
    gTel.baroTraw  = 0;
    gTel.baroChip  = 0;
    gTel.ledMode   = 0;
    gTel.ledPct    = 100;
    gTel.cmdAck    = 0;
    gTel.oasSt = 0; gTel.oasDirs = 0;
    memset(gTel.oasRaw, 0, sizeof(gTel.oasRaw));
  }

  gSseBtnLatch |= gTel.btnNow | gTel.btnLatch;
  gTel.valid    = true;
  gTel.lastRxMs = millis();
  gTel.pktCount++;

  gFpsCount++;
  uint32_t now = millis();
  if (now - gFpsT0 >= 500) {
    gFps = (gFpsCount * 1000.0f) / (float)(now - gFpsT0);
    gFpsCount = 0;
    gFpsT0 = now;
  }
}

static void pollUartBridge() {
  static uint8_t rxBuf[128];
  static int rxPos = 0;
  static uint8_t expectLen = 90;
  uint32_t now = millis();
  if (rxPos > 0 && (now - UART_LAST_BYTE_MS > 40)) {
    rxPos = 0;
  }
  while (Serial1.available()) {
    uint8_t ch = (uint8_t)Serial1.read();
    UART_LAST_BYTE_MS = millis();
    if (rxPos == 0) {
      if (ch == 0xAAU) rxBuf[rxPos++] = ch;
    } else if (rxPos == 1) {
      if (ch == 0x55U) rxBuf[rxPos++] = ch;
      else rxPos = (ch == 0xAAU) ? 1 : 0;
    } else if (rxPos == 2) {
      if (ch == 0x54U) rxBuf[rxPos++] = ch;
      else rxPos = (ch == 0xAAU) ? 1 : 0;
    } else if (rxPos == 3) {
      if (ch == 96U || ch == 90U || ch == 80U || ch == 64U) {
        expectLen = ch;
        rxBuf[rxPos++] = ch;
      } else {
        rxPos = (ch == 0xAAU) ? 1 : 0;
      }
    } else {
      rxBuf[rxPos++] = ch;
      int totalLen = (int)expectLen + 6;
      if (rxPos == totalLen) {
        int crcOff = 4 + (int)expectLen;
        uint16_t gotCrc = (uint16_t)rxBuf[crcOff] | ((uint16_t)rxBuf[crcOff + 1] << 8);
        uint16_t expCrc = calcModbusCrc(&rxBuf[2], 2 + (int)expectLen);
        if (gotCrc == expCrc) {
          UART_LAST_PKT_MS = millis();
          decodeUtlmPacket(&rxBuf[4], expectLen);
          if (USB_STREAM_UTLM) {
            Serial.print("UTLM ");
            for (int i = 4; i < crcOff; i++) Serial.printf("%02X", rxBuf[i]);
            Serial.println();
          }
        }
        rxPos = 0;
      }
    }
  }
  now = millis();
  if (now - UART_LAST_PKT_MS > 320 && now - UART_LAST_BYTE_MS > 80 && now - UART_LAST_SWAP_MS > 260) {
    UART_LAST_SWAP_MS = now;
    rxPos = 0;
    UART_SCAN_IDX = (UART_SCAN_IDX + 1) & 3;
    static const int scanPins[4] = {DRONE_PIN_A, DRONE_PIN_B, DRONE_PIN_A, DRONE_PIN_B};
    static const uint32_t scanBauds[4] = {460800UL, 460800UL, 115200UL, 115200UL};
    UART_RX_PIN = scanPins[UART_SCAN_IDX];
    UART_TX_PIN = (UART_RX_PIN == DRONE_PIN_A) ? DRONE_PIN_B : DRONE_PIN_A;
    UART_BAUD = scanBauds[UART_SCAN_IDX];
    Serial1.end();
    Serial1.setRxBufferSize(1024);
    Serial1.begin(UART_BAUD, SERIAL_8N1, UART_RX_PIN, -1);
  }
}

static int formatTelemetryJson(char *json, size_t cap, uint16_t latchMask) {
  bool alive = gTel.valid && (millis() - gTel.lastRxMs < 1000);
  float gx = isfinite(gTel.gx) ? gTel.gx : 0.0f;
  float gy = isfinite(gTel.gy) ? gTel.gy : 0.0f;
  float gz = isfinite(gTel.gz) ? gTel.gz : 0.0f;
  float ax = isfinite(gTel.ax) ? (gTel.ax / 9.80665f) : 0.0f;
  float ay = isfinite(gTel.ay) ? (gTel.ay / 9.80665f) : 0.0f;
  float az = isfinite(gTel.az) ? (gTel.az / 9.80665f) : 0.0f;
  float vb = (gTel.vbatV > 1.0f && gTel.vbatV < 6.0f) ? gTel.vbatV : 0.0f;
  float btemp = isfinite(gTel.baroTempC) ? gTel.baroTempC : 0.0f;
  return snprintf(json, cap,
    "{\"connected\":%s,\"fps\":%.1f,\"baud\":%lu,\"rx_pin\":%d,\"seq\":%lu,\"up_ms\":%lu,"
    "\"gx\":%.2f,\"gy\":%.2f,\"gz\":%.2f,\"ax\":%.3f,\"ay\":%.3f,\"az\":%.3f,"
    "\"roll\":%.1f,\"pitch\":%.1f,\"yaw\":%.1f,\"baro_pa\":%.1f,\"alt_m\":%.2f,"
    "\"btemp\":%.2f,\"btraw\":%ld,\"bchip\":%u,\"lmode\":%u,\"lpct\":%u,\"ack\":%u,"
    "\"vbat_v\":%.3f,\"bat_pct\":%d,\"adc\":%u,"
    "\"m1\":%u,\"m2\":%u,\"m3\":%u,\"m4\":%u,"
    "\"thr\":%u,\"yaw_rc\":%u,\"pit\":%u,\"rol\":%u,"
    "\"bn\":%u,\"bl\":%u,\"flags\":%u,\"flags2\":%u,\"pwr\":%u,\"imu\":%u,\"aux\":%u,\"fl\":%u,"
    "\"oas_st\":%u,\"oas_dirs\":%u,\"oas_r\":[%u,%u,%u,%u]}",
    alive ? "true" : "false", alive ? gFps : 0.0f, (unsigned long)UART_BAUD, UART_RX_PIN,
    (unsigned long)gTel.seq, (unsigned long)(gTel.uptimeUs / 1000UL),
    gx, gy, gz, ax, ay, az,
    isfinite(gTel.roll) ? gTel.roll : 0.0f,
    isfinite(gTel.pitch) ? gTel.pitch : 0.0f,
    isfinite(gTel.yaw) ? gTel.yaw : 0.0f,
    isfinite(gTel.baroPa) ? gTel.baroPa : 0.0f,
    isfinite(gTel.altM) ? gTel.altM : 0.0f,
    btemp, (long)gTel.baroTraw, (unsigned)gTel.baroChip,
    (unsigned)gTel.ledMode, (unsigned)gTel.ledPct, (unsigned)gTel.cmdAck,
    vb, lipoPct(vb), (unsigned)gTel.adcRaw,
    gTel.m1, gTel.m2, gTel.m3, gTel.m4,
    (unsigned)gTel.rcThr, (unsigned)gTel.rcYaw, (unsigned)gTel.rcPit, (unsigned)gTel.rcRol,
    (unsigned)gTel.btnNow, (unsigned)(gTel.btnNow | gTel.btnLatch | latchMask),
    (unsigned)gTel.flags, (unsigned)gTel.flags2, (unsigned)gTel.powerSt,
    (unsigned)gTel.imuType, (unsigned)gTel.auxMode, (unsigned)gTel.flowSt,
    (unsigned)gTel.oasSt, (unsigned)gTel.oasDirs,
    (unsigned)gTel.oasRaw[0], (unsigned)gTel.oasRaw[1],
    (unsigned)gTel.oasRaw[2], (unsigned)gTel.oasRaw[3]);
}

static void pollSseClients() {
  if (sseServer.hasClient()) {
    WiFiClient nc = sseServer.accept();
    if (nc) {
      nc.setNoDelay(true);
      nc.setTimeout(50);
      int slot = -1;
      for (int i = 0; i < 4; i++) {
        if (!sseClients[i] || !sseClients[i].connected()) {
          if (sseClients[i]) sseClients[i].stop();
          slot = i;
          break;
        }
      }
      if (slot < 0) {
        int oldest = 0;
        for (int i = 1; i < 4; i++) {
          if ((int32_t)(sseConnMs[i] - sseConnMs[oldest]) < 0) oldest = i;
        }
        sseClients[oldest].stop();
        slot = oldest;
      }
      sseClients[slot] = nc;
      sseReady[slot] = false;
      sseConnMs[slot] = millis();
    }
  }

  uint32_t now = millis();
  for (int i = 0; i < 4; i++) {
    if (!sseClients[i]) { sseReady[i] = false; continue; }
    if (!sseClients[i].connected()) { sseClients[i].stop(); sseReady[i] = false; continue; }
    if (!sseReady[i]) {
      while (sseClients[i].available()) sseClients[i].read();
      if (now - sseConnMs[i] >= 10) {
        size_t w = sseClients[i].print(
          "HTTP/1.1 200 OK\r\n"
          "Content-Type: text/event-stream\r\n"
          "Access-Control-Allow-Origin: *\r\n"
          "Cache-Control: no-cache\r\n"
          "Connection: keep-alive\r\n\r\n");
        if (w == 0) {
          sseClients[i].stop();
          sseReady[i] = false;
        } else {
          sseReady[i] = true;
          gLastSseHbMs = 0; // force immediate frame send
        }
      }
    }
  }

  bool anyReady = false;
  for (int i = 0; i < 4; i++) { if (sseReady[i]) { anyReady = true; break; } }
  if (!anyReady) return;

  bool newPkt = (gTel.seq != gLastSseSeq);
  bool hb = (now - gLastSseHbMs >= 350);
  if (!newPkt && !hb) return;

  gLastSseSeq = gTel.seq;
  gLastSseHbMs = now;
  uint16_t extra = gSseBtnLatch;
  gSseBtnLatch = 0;

  char json[1024];
  int n = formatTelemetryJson(json, sizeof(json), extra);
  if (n <= 0) return;

  for (int i = 0; i < 4; i++) {
    if (!sseReady[i]) continue;
    if (!sseClients[i].connected()) { sseClients[i].stop(); sseReady[i] = false; continue; }
    size_t w1 = sseClients[i].print("data: ");
    size_t w2 = sseClients[i].write((const uint8_t *)json, (size_t)n);
    size_t w3 = sseClients[i].print("\n\n");
    if (w1 == 0 || w2 == 0 || w3 == 0) {
      sseClients[i].stop();
      sseReady[i] = false;
    }
  }
}

static const char INDEX_HTML[] PROGMEM = R"rawliteral(<!doctype html><html><head><meta charset=utf-8>
<meta name=viewport content="width=device-width,initial-scale=1">
<title>CW32L010 Drone Live</title>
<style>
:root{--bg:#090d16;--c:#111827;--b:#1f2b3d;--t:#e6edf3;--m:#8b9bb4;--ok:#22c55e;--a:#38bdf8;--w:#f59e0b;--bad:#ef4444}
*{box-sizing:border-box;font-family:system-ui,-apple-system,sans-serif}
body{margin:0;background:var(--bg);color:var(--t);padding:12px;font-size:13px}
.top{display:flex;flex-wrap:wrap;gap:6px;align-items:center;justify-content:space-between;margin-bottom:8px}
.pills{display:flex;flex-wrap:wrap;gap:5px;align-items:center}
.pill{font-size:11px;font-weight:700;padding:3px 9px;border-radius:99px;background:#172033;border:1px solid var(--b);color:var(--m)}
.pill.live{color:#86efac;border-color:#166534;background:#052e16}
.pill.on{color:#7dd3fc;border-color:#0369a1;background:#082f49}
.pill.warn{color:#fde68a;border-color:#b45309;background:#451a03}
.pill.bad{color:#fecaca;border-color:#b91c1c;background:#450a0a}
.hero{display:grid;grid-template-columns:repeat(auto-fit,minmax(260px,1fr));gap:10px;margin-bottom:10px}
.grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(300px,1fr));gap:10px}
.card{background:var(--c);border:1px solid var(--b);border-radius:12px;padding:12px}
.wide{grid-column:1 / -1}
h2{margin:0 0 8px;font-size:11px;text-transform:uppercase;letter-spacing:.08em;color:var(--m);display:flex;justify-content:space-between;align-items:center}
.g2{display:grid;grid-template-columns:1fr 1fr;gap:8px}
.g3{display:grid;grid-template-columns:repeat(3,1fr);gap:6px;margin-bottom:8px}
.g4{display:grid;grid-template-columns:repeat(4,1fr);gap:6px}
.v{background:#0b111d;border:1px solid var(--b);border-radius:8px;padding:6px 8px}
.v span{display:block;font-size:10px;color:var(--m)}.v b{font-size:14px;font-variant-numeric:tabular-nums}
.big{font-size:28px;font-weight:800;line-height:1.1}
.batwrap{display:flex;align-items:baseline;gap:12px}
.batbar{height:9px;background:#070b12;border:1px solid var(--b);border-radius:99px;overflow:hidden;margin-top:8px}
.batfill{height:100%;width:0%;background:linear-gradient(90deg,#ef4444,#f59e0b 40%,#22c55e);transition:width .2s}
.ctrls{display:flex;flex-wrap:wrap;gap:6px;align-items:center}
button{background:#1e293b;color:var(--t);border:1px solid var(--b);border-radius:7px;padding:5px 11px;font-size:11px;font-weight:700;cursor:pointer}
button:hover{border-color:var(--a)}
button.ok{background:#052e16;border-color:#16a34a;color:#bbf7d0}
button.bad{background:#450a0a;border-color:#dc2626;color:#fecaca}
button.act{background:#082f49;border-color:#38bdf8;color:#bae6fd}
input[type=range]{width:100%;accent-color:#38bdf8;cursor:pointer;margin-top:6px}
canvas{width:100%;height:125px;background:#070b12;border-radius:8px;border:1px solid var(--b);display:block}
canvas.sq{height:165px}
.mb{height:58px;background:#070b12;border:1px solid var(--b);border-radius:6px;display:flex;align-items:flex-end;margin-top:4px;overflow:hidden}
.mf{width:100%;background:linear-gradient(180deg,#38bdf8,#0284c7)}
.bgrid{display:grid;grid-template-columns:repeat(auto-fill,minmax(98px,1fr));gap:5px}
.btni{background:#0b111d;border:1px solid var(--b);border-radius:7px;padding:5px 7px;font-size:11px;color:var(--m);display:flex;justify-content:space-between;align-items:center}
.btni.hit{background:#052e16;border-color:#22c55e;color:#bbf7d0;box-shadow:0 0 8px rgba(34,197,94,.35)}
.logbox{height:170px;overflow-y:auto;background:#070b12;border:1px solid var(--b);border-radius:8px;padding:8px;font-family:ui-monospace,Consolas,monospace;font-size:11px;line-height:1.45}
.l-btn{color:#4ade80}.l-st{color:#38bdf8}.l-stk{color:#fbbf24}.l-err{color:#f87171}
label{font-size:11px;color:var(--m);cursor:pointer;display:inline-flex;align-items:center;gap:4px}
.oasgrid{display:grid;grid-template-columns:280px 1fr;gap:12px;align-items:stretch}
@media(max-width:720px){.oasgrid{grid-template-columns:1fr}}
.oascross{display:grid;grid-template-columns:repeat(3,1fr);gap:6px}
.oasbox{background:#0b111d;border:1px solid var(--b);border-radius:8px;padding:8px 6px;text-align:center}
.oasbox span{display:block;font-size:10px;color:var(--m)}.oasbox b{font-size:13px}
.oasbox.hit{background:#450a0a;border-color:#ef4444;color:#fecaca;box-shadow:0 0 10px rgba(239,68,68,.45)}
.oasbox.clr{border-color:#14532d}
</style></head><body>
<div class=top>
  <div><b>ESP32 Drone Telemetry &amp; Control</b> <span id=st class=pill>Connecting SSE...</span></div>
  <div class=pills>
    <span id=b_pwr class=pill>POWER --</span>
    <span id=b_rf class=pill>RF</span><span id=b_arm class=pill>DISARMED</span>
    <span id=b_fly class=pill>IDLE</span><span id=b_gear class=pill>GEAR 0</span>
    <span id=b_hl class=pill>HEADLESS</span><span id=b_flp class=pill>FLIP</span>
    <span id=b_opt class=pill>OPT</span><span id=b_es class=pill>E-STOP</span>
  </div>
</div>

<div class=hero>
  <div class=card>
    <h2><span>Battery</span><span id=adc>ADC 0</span></h2>
    <div class=batwrap>
      <b class=big><span id=bp>--</span>%</b>
      <b style="font-size:20px;color:var(--a)" id=bv>-- V</b>
    </div>
    <div class=batbar><div id=bbar class=batfill></div></div>
  </div>
  <div class=card>
    <h2><span>Drone Power Control</span><span id=pwr_txt>IDLE</span></h2>
    <div class=ctrls>
      <button class=ok onclick="sendCmd('power=on','Turn ON Drone')">Turn ON Drone</button>
      <button class=bad onclick="sendCmd('power=off','Turn OFF Drone')">Turn OFF Drone</button>
    </div>
    <div style="margin-top:6px;font-size:10px;color:var(--m)">Standby keeps RX/battery active for instant Web Turn ON.</div>
  </div>
  <div class=card>
    <h2><span>Drone LED &amp; Dimmer</span><span id=led_txt>AUTO (STOCK)</span></h2>
    <div class=ctrls>
      <button id=ledOnBtn onclick="setLed(100)">ON</button>
      <button id=ledOffBtn onclick="setLed(0)">OFF</button>
      <button id=ledAutoBtn class=act onclick="sendCmd('led=auto','LED AUTO')">AUTO</button>
      <b id=led_pct style="margin-left:auto;font-variant-numeric:tabular-nums">100%</b>
    </div>
    <input id=ledSl type=range min=0 max=100 value=100 oninput="onLedSlide(this.value)" onchange="setLed(this.value)">
  </div>
</div>

<div class=grid>
  <div class=card>
    <h2><span>Barometer (SPL06 Full Data)</span><span><button onclick="altZero=lastPa;prevAlt=null;vario=0">Zero Alt</button></span></h2>
    <div class=g3>
      <div class=v><span>PRESSURE (hPa)</span><b id=pr>0.00</b><span id=pa_raw style="font-size:9px">0 Pa</span></div>
      <div class=v><span>BARO TEMP (°C)</span><b id=bt>-- °C</b><span id=bmeta style="font-size:9px">chip --</span></div>
      <div class=v><span>BASELINE P0</span><b id=p0>0.00 hPa</b></div>
      <div class=v><span>REL ALT (m)</span><b id=al>0.00</b></div>
      <div class=v><span>MCU ALT (m)</span><b id=mal>0.00</b></div>
      <div class=v><span>CLIMB (m/s)</span><b id=vario>0.00</b></div>
    </div>
    <canvas id=ac></canvas>
  </div>
  <div class=card>
    <h2><span>Joysticks (Mode 2)</span><span id=stk_txt>T:128 Y:128 P:128 R:128</span></h2>
    <div class=g2>
      <div><canvas id=jsL class=sq></canvas><div class=g2 style="margin-top:6px"><div class=v><span>THROTTLE</span><b id=rt>128</b></div><div class=v><span>YAW</span><b id=ry>128</b></div></div></div>
      <div><canvas id=jsR class=sq></canvas><div class=g2 style="margin-top:6px"><div class=v><span>PITCH</span><b id=rp>128</b></div><div class=v><span>ROLL</span><b id=rr>128</b></div></div></div>
    </div>
  </div>
  <div class=card>
    <h2><span>Attitude &amp; Accel (g)</span><span id=att_txt>R 0.0° · P 0.0° · Y 0.0°</span></h2>
    <div class=g2>
      <canvas id=hor class=sq></canvas>
      <div style="display:flex;flex-direction:column;gap:5px">
        <div class=v><span>ROLL / PITCH / YAW</span><b id=rpy>0.0° / 0.0° / 0.0°</b></div>
        <div class=v><span>ACCEL X (g)</span><b id=ax>0.000</b></div>
        <div class=v><span>ACCEL Y (g)</span><b id=ay>0.000</b></div>
        <div class=v><span>ACCEL Z (g)</span><b id=az>1.000</b></div>
      </div>
    </div>
  </div>
  <div class=card>
    <h2><span>Gyroscope (°/s)</span><span id=seq>seq 0 · 0.0s</span></h2>
    <div class=g3><div class=v><span>GX</span><b id=gx>0.0</b></div><div class=v><span>GY</span><b id=gy>0.0</b></div><div class=v><span>GZ</span><b id=gz>0.0</b></div></div>
    <canvas id=gc></canvas>
  </div>
  <div class=card>
    <h2><span>Motors M1–M4 (GTIM1)</span><span>0–999 PWM</span></h2>
    <div class=g4>
      <div class=v><span>M1</span><b id=m1>0</b><div class=mb><div id=m1b class=mf></div></div></div>
      <div class=v><span>M2</span><b id=m2>0</b><div class=mb><div id=m2b class=mf></div></div></div>
      <div class=v><span>M3</span><b id=m3>0</b><div class=mb><div id=m3b class=mf></div></div></div>
      <div class=v><span>M4</span><b id=m4>0</b><div class=mb><div id=m4b class=mf></div></div></div>
    </div>
  </div>
  <div class=card>
    <h2><span>Controller Buttons (Live + Clicks)</span><span id=bmask>0x0000</span></h2>
    <div id=btns class=bgrid></div>
  </div>
  <div class="card wide" id=oasCard style="display:none">
    <h2>
      <span>Obstacle Avoidance Sensor (OAS · 4-Dir IR) <span id=oasPill class="pill live">CONNECTED</span></span>
      <span class=ctrls>
        <button id=oasAvoidBtn onclick="sendCmd(curOasEn?'oas=off':'oas=on','OAS Avoid')">Avoid: OFF</button>
        <span id=oasRawTxt style="font-size:10px;color:var(--m)">F:0 B:0 L:0 R:0</span>
      </span>
    </h2>
    <div class=oasgrid>
      <div class=oascross>
        <div></div>
        <div class=oasbox id=oasF><span>FRONT</span><b>CLEAR</b></div>
        <div></div>
        <div class=oasbox id=oasL><span>LEFT</span><b>CLEAR</b></div>
        <div class=oasbox style="border-style:dashed"><span>DRONE</span><b id=oasAny style="color:var(--ok)">CLEAR</b></div>
        <div class=oasbox id=oasR><span>RIGHT</span><b>CLEAR</b></div>
        <div></div>
        <div class=oasbox id=oasB><span>BACK</span><b>CLEAR</b></div>
        <div></div>
      </div>
      <div>
        <div style="display:flex;gap:12px;font-size:10px;margin-bottom:4px;color:var(--m)">
          <span><b style="color:#38bdf8">&#9632;</b> LEFT</span>
          <span><b style="color:#f87171">&#9632;</b> RIGHT</span>
          <span><b style="color:#4ade80">&#9632;</b> FRONT</span>
          <span><b style="color:#fbbf24">&#9632;</b> BACK</span>
          <span style="margin-left:auto">Real-time Left/Right/Front/Back Graph</span>
        </div>
        <canvas id=oasc style="height:152px"></canvas>
      </div>
    </div>
  </div>
  <div class="card wide">
    <h2>
      <span>Real-Time Event &amp; Telemetry Log</span>
      <span style="display:flex;gap:8px;align-items:center">
        <label><input type=checkbox id=logStk checked>Log Sticks</label>
        <button id=pauseBtn onclick="paused=!paused;this.textContent=paused?'Resume':'Pause'">Pause</button>
        <button onclick="document.getElementById('log').innerHTML=''">Clear</button>
      </span>
    </h2>
    <div id=log class=logbox></div>
  </div>
</div>
<script>
const BNAMES=['Speed+','B1','Opt/Cal','Takeoff','3D Flip','B5','Headless','Photo/Vid','AltHold','Speed-','B10','GyroCal','E-Stop','B13','B14','B15'];
const N=120,H={gx:[],gy:[],gz:[],al:[],oL:[],oR:[],oF:[],oB:[]};
let altZero=0,lastPa=0,paused=false,prevF=-1,prevF2=-1,prevBl=0,prevConn=null,prevMot=0,prevSeq=0,prevPwr=-1,prevAck=-1,curOasEn=0,prevOasConn=0,prevOasDirs=0,lastStkLog=[128,128,128,128];
let prevAlt=null,prevAltMs=0,vario=0,ledTimer=null,userSliding=false,sseOk=false,lastSseMs=0,es=null;
const bCnt=new Array(16).fill(0);
const bEl=document.getElementById('btns');
BNAMES.forEach((nm,i)=>{const d=document.createElement('div');d.className='btni';d.id='b'+i;d.innerHTML=`<span>#${i} ${nm}</span><b>0</b>`;bEl.appendChild(d)});
function ts(){const d=new Date();return d.toTimeString().slice(0,8)+'.'+String(d.getMilliseconds()).padStart(3,'0')}
function addLog(cls,msg){if(paused)return;const l=document.getElementById('log'),r=document.createElement('div');r.className=cls;r.textContent=`[${ts()}] ${msg}`;l.appendChild(r);while(l.children.length>140)l.removeChild(l.firstChild);l.scrollTop=l.scrollHeight}
const push=(a,v)=>{a.push(v);if(a.length>N)a.shift()};
async function sendCmd(q,label){
  try{
    const r=await fetch('/api/cmd?'+q);
    const j=await r.json();
    addLog(j.ok?'l-st':'l-err',(label||'CMD')+': '+(j.msg||'OK'));
  }catch(e){addLog('l-err',(label||'CMD')+' failed')}
}
function onLedSlide(v){
  userSliding=true;
  document.getElementById('led_pct').textContent=v+'%';
  if(ledTimer)return;
  ledTimer=setTimeout(()=>{ledTimer=null;fetch('/api/cmd?led='+document.getElementById('ledSl').value).catch(()=>{})},60);
}
function setLed(v){
  userSliding=false;
  document.getElementById('ledSl').value=v;
  document.getElementById('led_pct').textContent=v+'%';
  sendCmd('led='+v,'LED '+v+'%');
}
function drawStick(id,vx,vy,lx,ly,col){
  const c=document.getElementById(id),w=c.width=c.clientWidth,h=c.height=c.clientHeight,x=c.getContext('2d'),cx=w/2,cy=h/2,R=Math.min(w,h)*.42;
  x.clearRect(0,0,w,h);
  x.strokeStyle='#1f2b3d';x.lineWidth=1;x.strokeRect(cx-R,cy-R,R*2,R*2);
  x.beginPath();x.moveTo(cx-R,cy);x.lineTo(cx+R,cy);x.moveTo(cx,cy-R);x.lineTo(cx,cy+R);x.stroke();
  x.beginPath();x.arc(cx,cy,R*.15,0,6.28);x.stroke();
  const nx=(vx-128)/127,ny=(vy-128)/127,px=cx+Math.max(-1,Math.min(1,nx))*R,py=cy-Math.max(-1,Math.min(1,ny))*R;
  x.strokeStyle=col;x.lineWidth=2;x.beginPath();x.moveTo(cx,cy);x.lineTo(px,py);x.stroke();
  x.fillStyle=col;x.beginPath();x.arc(px,py,9,0,6.28);x.fill();
  x.fillStyle='#8b9bb4';x.font='10px sans-serif';x.fillText(ly+' ↑',6,13);x.fillText(lx+' →',w-44,h-6);
}
function drawHorizon(r,p){
  const c=document.getElementById('hor'),w=c.width=c.clientWidth,h=c.height=c.clientHeight,x=c.getContext('2d'),cx=w/2,cy=h/2;
  x.clearRect(0,0,w,h);x.save();x.beginPath();x.arc(cx,cy,Math.min(w,h)*.44,0,6.28);x.clip();
  x.translate(cx,cy);x.rotate(-r*Math.PI/180);const py=Math.max(-55,Math.min(55,p))*1.6;
  x.fillStyle='#0c4a6e';x.fillRect(-w,-h+py,w*2,h);x.fillStyle='#451a03';x.fillRect(-w,py,w*2,h);
  x.strokeStyle='#e6edf3';x.lineWidth=2;x.beginPath();x.moveTo(-w,py);x.lineTo(w,py);x.stroke();x.restore();
  x.strokeStyle='#f59e0b';x.lineWidth=2;x.beginPath();x.moveTo(cx-16,cy);x.lineTo(cx-5,cy);x.moveTo(cx+5,cy);x.lineTo(cx+16,cy);x.stroke();
}
function plot(id,ss,cs,mn,mx,auto){
  const c=document.getElementById(id),w=c.width=c.clientWidth,h=c.height=c.clientHeight,x=c.getContext('2d');
  x.clearRect(0,0,w,h);
  if(auto&&ss[0].length>1){mn=1e9;mx=-1e9;ss.forEach(s=>s.forEach(v=>{mn=Math.min(mn,v);mx=Math.max(mx,v)}));const p=Math.max(.15,(mx-mn)*.2);mn-=p;mx+=p}
  ss.forEach((s,k)=>{if(s.length<2)return;x.strokeStyle=cs[k];x.lineWidth=2;x.beginPath();
  s.forEach((v,i)=>{const px=i/(N-1)*w,py=h-Math.max(0,Math.min(1,(v-mn)/(mx-mn||1)))*h;i?x.lineTo(px,py):x.moveTo(px,py)});x.stroke()});
}
function plotOas(){
  const c=document.getElementById('oasc'),w=c.width=c.clientWidth,h=c.height=c.clientHeight,x=c.getContext('2d');
  x.clearRect(0,0,w,h);
  const lanes=[['LEFT',H.oL,'#38bdf8'],['RIGHT',H.oR,'#f87171'],['FRONT',H.oF,'#4ade80'],['BACK',H.oB,'#fbbf24']];
  const lh=h/4;
  lanes.forEach(([nm,arr,col],idx)=>{
    const top=idx*lh,bot=top+lh;
    x.strokeStyle='#172033';x.lineWidth=1;x.beginPath();x.moveTo(0,bot);x.lineTo(w,bot);x.stroke();
    x.fillStyle='#8b9bb4';x.font='10px sans-serif';x.fillText(nm,6,top+13);
    if(arr.length<2)return;
    x.strokeStyle=col;x.lineWidth=2;x.beginPath();
    arr.forEach((v,i)=>{
      const px=i/(N-1)*w,py=v?(top+6):(bot-5);
      if(!i)x.moveTo(px,py);else{const prev=arr[i-1]?(top+6):(bot-5);if(prev!==py)x.lineTo(px,prev);x.lineTo(px,py);}
    });
    x.stroke();
  });
}
function setPill(id,txt,cls){const e=document.getElementById(id);e.textContent=txt;e.className='pill'+(cls?' '+cls:'')}
function apply(d){
  const st=document.getElementById('st');
  st.textContent=d.connected?`LIVE ${d.fps} Hz · RX G${d.rx_pin} · ${d.baud}`:'Waiting (press drone 1-click button)';
  st.className='pill'+(d.connected?' live':'');
  if(prevConn!==d.connected){
    addLog(d.connected?'l-st':'l-err',d.connected?`STREAM LIVE @ ${d.baud} baud (RX G${d.rx_pin})`:'STREAM WAITING / DRONE OFF');
    prevConn=d.connected;
    if(!d.connected){setPill('b_pwr','OFF / WAIT','bad');document.getElementById('pwr_txt').textContent='OFF / NO LINK';}
  }
  if(!d.connected){document.getElementById('oasCard').style.display='none';prevOasConn=0;drawStick('jsL',128,128,'YAW','THR','#38bdf8');drawStick('jsR',128,128,'ROL','PIT','#a78bfa');drawHorizon(0,0);return}
  if(d.seq<prevSeq){altZero=0;prevAlt=null;vario=0;addLog('l-st','DRONE RESTARTED (seq '+d.seq+') - auto-reconnected')}
  prevSeq=d.seq;
  if(prevPwr!==d.pwr){
    addLog('l-st',d.pwr===2?'DRONE SOFT STANDBY (OFF)':(d.pwr===1?'DRONE POWER ACTIVE (ON)':'DRONE POWER IDLE'));
    prevPwr=d.pwr;
  }
  setPill('b_pwr',d.pwr===2?'STANDBY OFF':(d.pwr===1?'POWER ON':'IDLE'),d.pwr===1?'live':'warn');
  document.getElementById('pwr_txt').textContent=d.pwr===2?'STANDBY (OFF)':(d.pwr===1?'ACTIVE (ON)':'IDLE');
  if(prevAck!==-1&&d.ack!==prevAck)addLog('l-btn',`MCU CMD ACK #${d.ack} (LED ${d.lmode?d.lpct+'%':'AUTO'})`);
  prevAck=d.ack;

  document.getElementById('bp').textContent=d.bat_pct;
  document.getElementById('bv').textContent=d.vbat_v.toFixed(2)+' V';
  document.getElementById('adc').textContent='ADC '+d.adc;
  document.getElementById('bbar').style.width=Math.max(0,Math.min(100,d.bat_pct))+'%';

  document.getElementById('led_txt').textContent=d.lmode?`MANUAL PWM (${d.lpct}%)`:'AUTO (STOCK BLINK)';
  if(!userSliding){
    document.getElementById('ledSl').value=d.lpct;
    document.getElementById('led_pct').textContent=d.lpct+'%';
  }
  document.getElementById('ledOnBtn').className=(d.lmode&&d.lpct>=95)?'act':'';
  document.getElementById('ledOffBtn').className=(d.lmode&&d.lpct===0)?'act':'';
  document.getElementById('ledAutoBtn').className=(!d.lmode)?'act':'';

  const f=d.flags,f2=d.flags2,gear=f2&7;
  setPill('b_rf',f&4?'RF LINK':'NO RF',f&4?'live':'');
  setPill('b_arm',f&1?'ARMED':'DISARMED',f&1?'warn':'');
  setPill('b_fly',f&2?'FLYING':'ON GROUND',f&2?'on':'');
  setPill('b_gear','GEAR '+gear,gear?'on':'');
  setPill('b_hl','HEADLESS',f&64?'warn':'');
  setPill('b_flp','FLIP',f&128?'warn':'');
  setPill('b_opt','OPT FLOW',f2&16?'on':'');
  setPill('b_es','E-STOP',f2&64?'bad':'');
  if(prevF!==-1){
    if((f^prevF)&1)addLog('l-st',f&1?'STATE: ARMED':'STATE: DISARMED');
    if((f^prevF)&2)addLog('l-st',f&2?'STATE: FLYING (In Air)':'STATE: LANDED / IDLE');
    if((f^prevF)&4)addLog('l-st',f&4?'RF LINK LOCKED':'RF LINK LOST');
    if((f^prevF)&32&&f&32)addLog('l-err','ALERT: LOW BATTERY!');
    if((f^prevF)&64)addLog('l-st','HEADLESS -> '+((f&64)?'ON':'OFF'));
    if((f^prevF)&128&&f&128)addLog('l-st','MODE: 3D FLIP ARMED');
  }
  if(prevF2!==-1){
    if((f2&7)!==(prevF2&7))addLog('l-st','SPEED GEAR -> '+gear);
    if((f2^prevF2)&16)addLog('l-st','OPTICAL FLOW -> '+((f2&16)?'ON':'OFF'));
    if((f2^prevF2)&32&&(f2&32))addLog('l-st','ACTION: TAKEOFF / LAND SEQUENCE');
    if((f2^prevF2)&64)addLog('l-err','EMERGENCY STOP -> '+((f2&64)?'ON':'OFF'));
    if((f2^prevF2)&128&&(f2&128))addLog('l-st','GYRO/ACCEL CALIBRATING');
  }
  prevF=f;prevF2=f2;
  const motActive=(d.m1>0||d.m2>0||d.m3>0||d.m4>0)?1:0;
  if(motActive!==prevMot){addLog('l-st',motActive?`MOTORS SPINNING (${d.m1}/${d.m2}/${d.m3}/${d.m4})`:'MOTORS STOPPED');prevMot=motActive}
  const bm=d.bl||d.bn;
  document.getElementById('bmask').textContent='0x'+bm.toString(16).padStart(4,'0').toUpperCase();
  for(let i=0;i<16;i++){
    const bit=1<<i,on=(bm&bit)!==0,el=document.getElementById('b'+i);
    if(on){el.classList.add('hit');if(!(prevBl&bit)){bCnt[i]++;el.querySelector('b').textContent=bCnt[i];addLog('l-btn',`BTN CLICKED: #${i} ${BNAMES[i]}`)}}
    else el.classList.remove('hit');
  }
  prevBl=bm;
  if(document.getElementById('logStk').checked){
    const s=[d.thr,d.yaw_rc,d.pit,d.rol];
    if(Math.abs(s[0]-lastStkLog[0])>10||Math.abs(s[1]-lastStkLog[1])>10||Math.abs(s[2]-lastStkLog[2])>10||Math.abs(s[3]-lastStkLog[3])>10){
      addLog('l-stk',`STICKS T:${d.thr} Y:${d.yaw_rc} P:${d.pit} R:${d.rol}`);
      lastStkLog=s;
    }
  }
  document.getElementById('rt').textContent=d.thr;document.getElementById('ry').textContent=d.yaw_rc;
  document.getElementById('rp').textContent=d.pit;document.getElementById('rr').textContent=d.rol;
  document.getElementById('stk_txt').textContent=`T:${d.thr} Y:${d.yaw_rc} P:${d.pit} R:${d.rol}`;
  drawStick('jsL',d.yaw_rc,d.thr,'YAW','THR','#38bdf8');
  drawStick('jsR',d.rol,d.pit,'ROL','PIT','#a78bfa');
  drawHorizon(d.roll,d.pitch);
  document.getElementById('att_txt').textContent=`R ${d.roll.toFixed(1)}° · P ${d.pitch.toFixed(1)}° · Y ${d.yaw.toFixed(1)}°`;
  document.getElementById('rpy').textContent=`${d.roll.toFixed(1)}° / ${d.pitch.toFixed(1)}° / ${d.yaw.toFixed(1)}°`;
  document.getElementById('ax').textContent=d.ax.toFixed(3);document.getElementById('ay').textContent=d.ay.toFixed(3);document.getElementById('az').textContent=d.az.toFixed(3);
  document.getElementById('gx').textContent=d.gx.toFixed(1);document.getElementById('gy').textContent=d.gy.toFixed(1);document.getElementById('gz').textContent=d.gz.toFixed(1);
  document.getElementById('seq').textContent=`seq ${d.seq} · ${(d.up_ms/1000).toFixed(1)}s`;

  const hpa=d.baro_pa/100;lastPa=hpa;if(!altZero&&hpa>100&&d.seq>=3)altZero=hpa;
  const relAlt=(altZero&&hpa>100)?44330*(1-Math.pow(hpa/altZero,.190295)):d.alt_m;
  const nowMs=performance.now();
  if(prevAlt!==null&&nowMs-prevAltMs>40){
    const inst=(relAlt-prevAlt)/((nowMs-prevAltMs)/1000);
    if(Math.abs(inst)<20)vario=vario*0.8+inst*0.2;
    prevAlt=relAlt;prevAltMs=nowMs;
  }else if(prevAlt===null){prevAlt=relAlt;prevAltMs=nowMs}
  document.getElementById('pr').textContent=hpa.toFixed(2);
  document.getElementById('pa_raw').textContent=Math.round(d.baro_pa)+' Pa';
  document.getElementById('bt').textContent=(d.btemp!==0||d.bchip===0)?d.btemp.toFixed(2)+' °C':'raw '+d.btraw;
  document.getElementById('bmeta').textContent=(d.bchip?'WF100DP':'SPL06')+' Traw '+d.btraw;
  document.getElementById('p0').textContent=(altZero?altZero.toFixed(2):'--')+' hPa';
  document.getElementById('al').textContent=relAlt.toFixed(2);
  document.getElementById('mal').textContent=d.alt_m.toFixed(2);
  document.getElementById('vario').textContent=(vario>=0?'+':'')+vario.toFixed(2);

  ['m1','m2','m3','m4'].forEach(k=>{document.getElementById(k).textContent=d[k];document.getElementById(k+'b').style.height=Math.min(100,d[k]/10)+'%'});
  push(H.gx,d.gx);push(H.gy,d.gy);push(H.gz,d.gz);push(H.al,relAlt);
  plot('gc',[H.gx,H.gy,H.gz],['#f87171','#4ade80','#38bdf8'],-250,250,false);
  plot('ac',[H.al],['#38bdf8'],-1,1,true);

  const oasCard=document.getElementById('oasCard');
  const oasConn=((d.oas_st||0)&9)!==0;
  if(!oasConn){
    oasCard.style.display='none';
    if(prevOasConn){addLog('l-err','OAS SENSOR DISCONNECTED / OFF');prevOasConn=0;}
    prevOasDirs=0;
  }else{
    oasCard.style.display='block';
    if(!prevOasConn){addLog('l-st','OAS 4-DIR IR SENSOR CONNECTED');prevOasConn=1;}
    curOasEn=((d.oas_st||0)&2)?1:0;
    const ab=document.getElementById('oasAvoidBtn');
    ab.textContent=curOasEn?'Avoid: ON':'Avoid: OFF';
    ab.className=curOasEn?'ok':'';
    const dm=d.oas_dirs||0,oF=(dm&1)?1:0,oB=(dm&2)?1:0,oL=(dm&4)?1:0,oR=(dm&8)?1:0;
    const setOasBox=(id,hit)=>{const e=document.getElementById(id);e.className='oasbox '+(hit?'hit':'clr');e.querySelector('b').textContent=hit?'OBSTACLE':'CLEAR';};
    setOasBox('oasF',oF);setOasBox('oasB',oB);setOasBox('oasL',oL);setOasBox('oasR',oR);
    const anyHit=oF||oB||oL||oR;
    const ctr=document.getElementById('oasAny');
    ctr.textContent=anyHit?'ALERT':'OK';
    ctr.style.color=anyHit?'var(--bad)':'var(--ok)';
    const r=d.oas_r||[0,0,0,0];
    document.getElementById('oasRawTxt').textContent=`F:${r[0]} B:${r[1]} L:${r[2]} R:${r[3]} ${(d.oas_st&4)?'PB7=H':'PB7=L'}`;
    if((dm&15)!==(prevOasDirs&15)){
      const hits=[];if(oL)hits.push('LEFT');if(oR)hits.push('RIGHT');if(oF)hits.push('FRONT');if(oB)hits.push('BACK');
      if(hits.length)addLog('l-err','OAS OBSTACLE -> '+hits.join(' + '));
    }
    prevOasDirs=dm;
    push(H.oL,oL);push(H.oR,oR);push(H.oF,oF);push(H.oB,oB);
    plotOas();
  }
}
function openSse(){
  if(es){try{es.close()}catch(_){} es=null;}
  try{
    es=new EventSource('http://'+location.hostname+':81/');
    es.onopen=()=>{sseOk=true;lastSseMs=Date.now();addLog('l-st','SSE Real-Time 50Hz Link Open (:81)')};
    es.onmessage=e=>{sseOk=true;lastSseMs=Date.now();try{apply(JSON.parse(e.data))}catch(_){}};
    es.onerror=()=>{sseOk=false};
  }catch(_){sseOk=false}
}
openSse();
setInterval(()=>{if(Date.now()-lastSseMs>2500){sseOk=false;lastSseMs=Date.now();openSse();}},1000);
setInterval(async()=>{if(!sseOk){try{apply(await(await fetch('/api/telemetry')).json())}catch(_){}}},200);
</script></body></html>)rawliteral";

static void handleApiCmd() {
  String led = server.arg("led");
  String pwr = server.arg("power");
  String oas = server.arg("oas");
  bool ok = false;
  char msg[96] = "Unknown command";

  if (led.length() > 0) {
    if (led == "auto") {
      sendDroneUartCmd(0x4CU, 255U);
      ok = true;
      snprintf(msg, sizeof(msg), "LED -> AUTO (Stock Blink)");
    } else if (led == "off") {
      sendDroneUartCmd(0x4CU, 0U);
      ok = true;
      snprintf(msg, sizeof(msg), "LED -> OFF (0%%)");
    } else if (led == "on") {
      sendDroneUartCmd(0x4CU, 100U);
      ok = true;
      snprintf(msg, sizeof(msg), "LED -> ON (100%%)");
    } else {
      int v = led.toInt();
      if (v < 0) v = 0;
      if (v > 100) v = 100;
      sendDroneUartCmd(0x4CU, (uint8_t)v);
      ok = true;
      snprintf(msg, sizeof(msg), "LED -> %d%% PWM", v);
    }
  } else if (pwr.length() > 0) {
    if (pwr == "off") {
      sendDroneUartCmd(0x50U, 0U);
      ok = true;
      snprintf(msg, sizeof(msg), "Drone -> Standby OFF (motors & LEDs off)");
    } else if (pwr == "on") {
      if (gTel.valid && (millis() - gTel.lastRxMs < 1000)) {
        sendDroneUartCmd(0x50U, 1U);
        ok = true;
        snprintf(msg, sizeof(msg), "Drone -> Woken ON via UART1");
      } else if (trySwdWakeDrone()) {
        delay(80);
        pollUartBridge();
        sendDroneUartCmd(0x50U, 1U);
        ok = true;
        snprintf(msg, sizeof(msg), "Drone -> Woken ON from Standby via SWD");
      } else {
        ok = false;
        snprintf(msg, sizeof(msg), "Hardware power OFF (VDD=0V) - press physical button");
      }
    }
  } else if (oas.length() > 0) {
    if (oas == "off") {
      sendDroneUartCmd(0x4FU, 0U);
      ok = true;
      snprintf(msg, sizeof(msg), "OAS Flight Avoidance -> OFF");
    } else if (oas == "on") {
      sendDroneUartCmd(0x4FU, 1U);
      ok = true;
      snprintf(msg, sizeof(msg), "OAS Flight Avoidance -> ON");
    }
  }

  char resp[160];
  snprintf(resp, sizeof(resp), "{\"ok\":%s,\"msg\":\"%s\"}", ok ? "true" : "false", msg);
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", resp);
}

static void setupWebServer() {
  server.on("/", HTTP_GET, []() {
    server.send_P(200, "text/html", INDEX_HTML);
  });
  server.on("/api/telemetry", HTTP_GET, []() {
    char json[1024];
    formatTelemetryJson(json, sizeof(json), 0U);
    server.sendHeader("Cache-Control", "no-store");
    server.send(200, "application/json", json);
  });
  server.on("/api/cmd", HTTP_GET, handleApiCmd);
  server.on("/api/cmd", HTTP_POST, handleApiCmd);
  server.begin();
  sseServer.begin();
}

static bool gMdnsStarted = false;
static bool gWifiAnnounced = false;

void setup() {
  Serial.begin(115200);
#if defined(CONFIG_IDF_TARGET_ESP32C3)
  Serial0.end(); // Ensure ROM UART0 releases GPIO20/GPIO21 before HiZ
#endif
  allHiZ();
  delay(600);
  Serial.println("\r\n[BOOT] CW32L010 Bridge starting...");

  startUartBridge(false); // Start passive 460800/115200 UART1 listener immediately

  WiFi.mode(WIFI_STA);   // Initialize LwIP / tcpip stack BEFORE starting servers
#if defined(CONFIG_IDF_TARGET_ESP32C3)
  WiFi.setTxPower(WIFI_POWER_11dBm); // Avoid SuperMini ceramic-antenna RF spike / brownout
#endif
  WiFi.setSleep(false);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  setupWebServer();

  uint32_t t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 4000) {
    if (UART_MODE) pollUartBridge();
    delay(50);
  }
  if (WiFi.status() == WL_CONNECTED) {
    gMdnsStarted = MDNS.begin("drone");
    gWifiAnnounced = true;
  }

  Serial.println("=== CW32L010 SWD + 460800 UART1 + 50Hz SSE WEB UI v19 READY ===");
  Serial.printf("PINS A=G%d B=G%d | WIFI=%s IP=http://%s/ (http://drone.local/)\r\n",
                DRONE_PIN_A, DRONE_PIN_B,
                WiFi.status() == WL_CONNECTED ? "CONNECTED" : "CONNECTING",
                WiFi.localIP().toString().c_str());
}

void loop() {
  if (WiFi.status() == WL_CONNECTED) {
    if (!gMdnsStarted) gMdnsStarted = MDNS.begin("drone");
    if (!gWifiAnnounced) {
      gWifiAnnounced = true;
      Serial.printf("WIFI=OK IP=http://%s/ (http://drone.local/)\r\n", WiFi.localIP().toString().c_str());
    }
  }
  server.handleClient();
  if (UART_MODE) pollUartBridge();
  if (gUartTxOpen && (!UART_MODE || !gTel.valid || (millis() - gTel.lastRxMs > 1200))) {
    closeUartTx();
  }
  pollSseClients();

  static char lineBuf[512];
  static int pos = 0;
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (pos == 0 && (c == 'p' || c == 'd' || c == 'i' || c == 'I' || c == 'u')) {
      lineBuf[0] = c; lineBuf[1] = 0;
      handleLine(lineBuf);
      continue;
    }
    if (c == '\n' || c == '\r') {
      if (pos > 0) {
        lineBuf[pos] = 0;
        handleLine(lineBuf);
        pos = 0;
      }
    } else if (pos < (int)sizeof(lineBuf) - 1) {
      lineBuf[pos++] = c;
    }
  }
}
