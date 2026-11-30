// High-resolution ESC protocol analyzer on ESP32-S3 GPIO 4 (Hi-Z INPUT only)
#include <Arduino.h>
#include "soc/gpio_reg.h"
#include "soc/soc.h"
#include "esp_cpu.h"

static const int ESC_PIN = 4;

struct Pulse {
  uint8_t level;   // level during this duration (0 or 1)
  uint32_t cycles; // CPU cycles at 240 MHz
};

static inline int fastRead4() {
  return (int)((REG_READ(GPIO_IN_REG) >> ESC_PIN) & 1);
}

static const char* classify4() {
  pinMode(ESC_PIN, INPUT_PULLUP);
  delayMicroseconds(300);
  int up = fastRead4();
  pinMode(ESC_PIN, INPUT_PULLDOWN);
  delayMicroseconds(300);
  int dn = fastRead4();
  pinMode(ESC_PIN, INPUT);
  if (up == 1 && dn == 1) return "DRIVEN HIGH";
  if (up == 0 && dn == 0) return "DRIVEN LOW";
  return "FLOATING";
}

static void sampleAndReport() {
  const uint32_t mhz = ESP.getCpuFreqMHz();
  const char* st = classify4();
  Serial.printf("\r\n--- GPIO%d PROBE: %s (cpu=%luMHz) ---\r\n",
                ESC_PIN, st, (unsigned long)mhz);

  // Fast 100 ms capture using cycle counter (handles 50Hz PWM up to DShot600)
  static Pulse pulses[256];
  int count = 0;

  pinMode(ESC_PIN, INPUT);
  delayMicroseconds(50);

  int prev = fastRead4();
  uint32_t prevCyc = esp_cpu_get_cycle_count();
  uint32_t t0 = millis();
  uint32_t totalEdges = 0;

  while (millis() - t0 < 120) {
    int v = fastRead4();
    if (v != prev) {
      uint32_t nowCyc = esp_cpu_get_cycle_count();
      uint32_t dc = nowCyc - prevCyc;
      if (count < 256) {
        pulses[count].level = (uint8_t)prev;
        pulses[count].cycles = dc;
        count++;
      }
      totalEdges++;
      prev = v;
      prevCyc = nowCyc;
    }
  }

  Serial.printf("120ms edges=%lu, captured=%d, end_level=%d\r\n",
                (unsigned long)totalEdges, count, prev);

  if (count == 0) {
    Serial.println("No transitions detected on GPIO4.");
    return;
  }

  float minH = 1e9f, maxH = 0.0f, sumH = 0.0f; int nH = 0;
  float minL = 1e9f, maxL = 0.0f, sumL = 0.0f; int nL = 0;

  for (int i = 1; i < count; i++) { // skip partial first pulse [0]
    float us = (float)pulses[i].cycles / (float)mhz;
    if (pulses[i].level == 1) {
      if (us < minH) minH = us;
      if (us > maxH) maxH = us;
      sumH += us; nH++;
    } else {
      if (us < minL) minL = us;
      if (us > maxL) maxL = us;
      sumL += us; nL++;
    }
  }

  if (nH) Serial.printf("HIGH pulses (n=%d): min=%.2fus avg=%.2fus max=%.2fus\r\n",
                        nH, minH, sumH / nH, maxH);
  if (nL) Serial.printf("LOW  pulses (n=%d): min=%.2fus avg=%.2fus max=%.2fus\r\n",
                        nL, minL, sumL / nL, maxL);

  Serial.print("First pulses: ");
  int show = (count < 32) ? count : 32;
  for (int i = 0; i < show; i++) {
    float us = (float)pulses[i].cycles / (float)mhz;
    Serial.printf("%c:%.1fus ", pulses[i].level ? 'H' : 'L', us);
  }
  Serial.println();
}

void setup() {
  Serial.begin(115200);
  delay(400);
  Serial.println("\r\n=== ESP32-S3 GPIO4 ESC ANALYZER ===");
  sampleAndReport();
}

void loop() {
  static uint32_t last = 0;
  if (millis() - last >= 1500) {
    last = millis();
    sampleAndReport();
  }
}
