#pragma once

#include <Arduino.h>
#include <EEPROM.h>
#include <Adafruit_GFX.h>

struct PressureSample {
  float pressure;
  float temperature;
  uint32_t timestamp;
  uint8_t aggregate_level;
};

#ifndef BLACK
#define BLACK   0x0000
#endif
#ifndef BLUE
#define BLUE    0x001F
#endif
#ifndef RED
#define RED     0xF800
#endif
#ifndef GREEN
#define GREEN   0x07E0
#endif
#ifndef CYAN
#define CYAN    0x07FF
#endif
#ifndef MAGENTA
#define MAGENTA 0xF81F
#endif
#ifndef YELLOW
#define YELLOW  0xFFE0
#endif
#ifndef WHITE
#define WHITE   0xFFFF
#endif

static constexpr int EEPROM_CONFIG_BASE = 0;
static constexpr int EEPROM_CONFIG_SIZE = 16;
static constexpr int EEPROM_SAMPLE_BASE = EEPROM_CONFIG_BASE + EEPROM_CONFIG_SIZE;
static constexpr int MAX_SAMPLES = 315;

class SampleBuffer {
public:
  SampleBuffer() : count(0) {}

  int getCount() const { return count; }

  bool getSample(int index, PressureSample &out) const {
    if (index < 0 || index >= count) return false;
    out = samples[index];
    return true;
  }

  void addSample(float pressure, float temperature, uint32_t timestamp) {
    if (count >= MAX_SAMPLES) {
      for (int i = 1; i < count; i++) {
        samples[i - 1] = samples[i];
        saveSampleToEEPROM(i - 1);
      }
      count--;
    }

    samples[count++] = {pressure, temperature, timestamp, 0};
    saveSampleToEEPROM(count - 1);
    EEPROM.put(lastTimestampAddr(), timestamp);
    EEPROM.commit();
  }

  void drawGraph(Adafruit_GFX& tft, uint32_t current_time, uint32_t period_sec,
                 int x0, int y0, int width, int height) {
    if (count < 2) return;

    uint32_t start_time = (current_time > period_sec) ? current_time - period_sec : 0;

    float minP = 2000.0f, maxP = 0.0f;
    float minT = 100.0f, maxT = -50.0f;

    for (int i = 0; i < count; i++) {
      if (samples[i].timestamp >= start_time && samples[i].timestamp <= current_time) {
        if (samples[i].pressure < minP) minP = samples[i].pressure;
        if (samples[i].pressure > maxP) maxP = samples[i].pressure;
        if (samples[i].temperature < minT) minT = samples[i].temperature;
        if (samples[i].temperature > maxT) maxT = samples[i].temperature;
      }
    }

    if (maxP <= minP) maxP = minP + 1.0f;
    if (maxT <= minT) maxT = minT + 0.5f;

    const int legend = 50;
    tft.fillRect(x0 - legend, y0 - 10, width + legend + 10, height + 15, BLACK);
    drawPressureYAxis(tft, minP, maxP, x0 - legend, y0, height, legend, width);
    drawTemperatureYAxis(tft, minT, maxT, x0 + width - legend, y0, height);

    int denom = (current_time > start_time) ? (int)(current_time - start_time) : 1;

    for (int i = 1; i < count; i++) {
      if (samples[i - 1].timestamp < start_time || samples[i].timestamp > current_time) continue;

      int x1 = x0 + ((int32_t)(samples[i - 1].timestamp - start_time) * width) / denom;
      int x2 = x0 + ((int32_t)(samples[i].timestamp - start_time) * width) / denom;

      int y1 = y0 + height - (int)(((samples[i - 1].pressure - minP) * height) / (maxP - minP));
      int y2 = y0 + height - (int)(((samples[i].pressure - minP) * height) / (maxP - minP));

      int ty1 = y0 + height - (int)(((samples[i - 1].temperature - minT) * height) / (maxT - minT));
      int ty2 = y0 + height - (int)(((samples[i].temperature - minT) * height) / (maxT - minT));

      if (inRect(x1, y1, x0, y0, width, height) && inRect(x2, y2, x0, y0, width, height)) {
        tft.drawLine(x1, y1, x2, y2, YELLOW);
      }
      if (inRect(x1, ty1, x0, y0, width, height) && inRect(x2, ty2, x0, y0, width, height)) {
        tft.drawLine(x1, ty1, x2, ty2, BLUE);
      }
    }
  }

  void loadFromEEPROM() {
    count = 0;
    for (int i = 0; i < MAX_SAMPLES; i++) {
      PressureSample s;
      EEPROM.get(sampleAddr(i), s);
      if (s.timestamp == 0xFFFFFFFF || s.timestamp == 0) break;
      samples[count++] = s;
    }
  }

private:
  PressureSample samples[MAX_SAMPLES];
  int count;

  static bool inRect(int x, int y, int x0, int y0, int w, int h) {
    return x >= x0 && x <= x0 + w && y >= y0 && y <= y0 + h;
  }

  static int sampleSize() { return sizeof(PressureSample); }
  static int sampleAddr(int index) { return EEPROM_SAMPLE_BASE + index * sampleSize(); }
  static int lastTimestampAddr() { return EEPROM_SAMPLE_BASE + MAX_SAMPLES * sampleSize(); }

  void saveSampleToEEPROM(int index) {
    if (index < 0 || index >= MAX_SAMPLES) return;
    EEPROM.put(sampleAddr(index), samples[index]);
  }

  void drawPressureYAxis(Adafruit_GFX& tft, float minP, float maxP,
                         int x0, int y0, int height, int legend, int width) {
    tft.setTextSize(1);
    tft.setTextColor(WHITE);

    float range = maxP - minP;
    float step = range / 5.0f;
    if (step < 0.2f) step = 0.2f;

    for (float p = minP; p <= maxP + 0.001f; p += step) {
      int y = y0 + height - (int)(((p - minP) * height) / range);
      if (y < y0 || y > y0 + height) continue;

      tft.setCursor(x0 + 2, y - 4);
      tft.print(p, 1);
      tft.drawLine(x0 + legend, y, x0 + width + 3, y, WHITE);
    }
  }

  void drawTemperatureYAxis(Adafruit_GFX& tft, float minT, float maxT,
                            int x0, int y0, int height) {
    tft.setTextSize(1);
    tft.setTextColor(WHITE);

    float range = maxT - minT;
    float step = range / 5.0f;
    if (step < 0.2f) step = 0.2f;

    for (float v = minT; v <= maxT + 0.001f; v += step) {
      int y = y0 + height - (int)(((v - minT) * height) / range);
      if (y < y0 || y > y0 + height) continue;

      tft.setCursor(x0 + 20, y - 4);
      tft.print(v, 1);
    }
  }
};
