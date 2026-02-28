#pragma once

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_GFX.h>

struct PressureSample {
  float pressure;
  float temperature;
  uint32_t timestamp;
  float humidity;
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

static constexpr uint16_t AT24_ADDR_DEFAULT = 0x50;
static constexpr uint16_t AT24_PAGE_SIZE = 64;
static constexpr uint16_t AT24_TOTAL_BYTES = 32768;
static constexpr uint16_t AT24_HEADER_ADDR = 0;
static constexpr uint16_t AT24_SAMPLE_BASE = 64;
static constexpr uint16_t MAX_SAMPLES = 1500;

class SampleBuffer {
public:
  SampleBuffer()
    : wire(&Wire), at24Addr(AT24_ADDR_DEFAULT), storageReady(false), head(0), count(0) {}

  bool begin(TwoWire& i2c = Wire, uint8_t eepromAddr = AT24_ADDR_DEFAULT) {
    wire = &i2c;
    at24Addr = eepromAddr;
    storageReady = probeDevice();
    return storageReady;
  }

  bool isStorageReady() const { return storageReady; }

  int getCount() const { return count; }

  bool getSample(int index, PressureSample &out) const {
    if (index < 0 || index >= count) return false;
    uint16_t physical = physicalIndex((uint16_t)index);
    out = samples[physical];
    return true;
  }

  void addSample(float pressure, float temperature, float humidity, uint32_t timestamp) {
    PressureSample sample = {pressure, temperature, timestamp, humidity};

    uint16_t physical = 0;
    if (count < MAX_SAMPLES) {
      physical = (head + count) % MAX_SAMPLES;
      count++;
    } else {
      physical = head;
      head = (head + 1) % MAX_SAMPLES;
    }

    samples[physical] = sample;

    if (storageReady) {
      writeSample(physical, sample);
      writeHeader();
    }
  }

  void drawGraph(Adafruit_GFX& tft, uint32_t current_time, uint32_t period_sec,
                 int x0, int y0, int width, int height) {
    if (count < 2) return;

    uint32_t start_time = (current_time > period_sec) ? current_time - period_sec : 0;

    float minP = 2000.0f, maxP = 0.0f;
    float minT = 100.0f, maxT = -50.0f;

    for (int i = 0; i < count; i++) {
      PressureSample s;
      if (!getSample(i, s)) continue;
      if (s.timestamp >= start_time && s.timestamp <= current_time) {
        if (s.pressure < minP) minP = s.pressure;
        if (s.pressure > maxP) maxP = s.pressure;
        if (s.temperature < minT) minT = s.temperature;
        if (s.temperature > maxT) maxT = s.temperature;
      }
    }

    if (maxP <= minP) maxP = minP + 1.0f;
    if (maxT <= minT) maxT = minT + 0.5f;

    const int leftLegend = 50;
    const int rightLegend = 50;
    const int plotWidth = width - rightLegend;
    if (plotWidth <= 8) return;

    tft.fillRect(x0 - leftLegend, y0 - 10, leftLegend + plotWidth + rightLegend + 10, height + 15, BLACK);
    drawPressureYAxis(tft, minP, maxP, x0 - leftLegend, y0, height, leftLegend, plotWidth);
    drawTemperatureYAxis(tft, minT, maxT, x0 + plotWidth, y0, height);

    int denom = (current_time > start_time) ? (int)(current_time - start_time) : 1;


    for (int i = 1; i < count; i++) {
      PressureSample a, b;
      if (!getSample(i - 1, a) || !getSample(i, b)) continue;
      if (a.timestamp < start_time || b.timestamp > current_time) continue;

      int x1 = x0 + ((int32_t)(a.timestamp - start_time) * plotWidth) / denom;
      int x2 = x0 + ((int32_t)(b.timestamp - start_time) * plotWidth) / denom;

      int y1 = y0 + height - (int)(((a.pressure - minP) * height) / (maxP - minP));
      int y2 = y0 + height - (int)(((b.pressure - minP) * height) / (maxP - minP));

      int ty1 = y0 + height - (int)(((a.temperature - minT) * height) / (maxT - minT));
      int ty2 = y0 + height - (int)(((b.temperature - minT) * height) / (maxT - minT));

      if (inRect(x1, y1, x0, y0, plotWidth, height) && inRect(x2, y2, x0, y0, plotWidth, height)) {
        tft.drawLine(x1, y1, x2, y2, YELLOW);
      }
      if (inRect(x1, ty1, x0, y0, plotWidth, height) && inRect(x2, ty2, x0, y0, plotWidth, height)) {
        tft.drawLine(x1, ty1, x2, ty2, BLUE);
      }
    }
  }

  void loadFromStorage() {
    head = 0;
    count = 0;

    if (!storageReady) return;

    if (!readHeader()) {
      head = 0;
      count = 0;
      writeHeader();
      return;
    }

    if (count > MAX_SAMPLES) count = 0;
    if (head >= MAX_SAMPLES) head = 0;

    for (uint16_t logical = 0; logical < count; logical++) {
      uint16_t physical = (head + logical) % MAX_SAMPLES;
      PressureSample s;
      if (!readSample(physical, s)) {
        count = logical;
        break;
      }
      if (s.timestamp == 0 || s.timestamp == 0xFFFFFFFF) {
        count = logical;
        break;
      }
      if (!isfinite(s.humidity) || s.humidity < 0.0f || s.humidity > 100.0f) {
        s.humidity = NAN;
      }
      samples[physical] = s;
    }
  }

private:
  struct Header {
    uint32_t magic;
    uint16_t head;
    uint16_t count;
    uint16_t version;
    uint16_t reserved;
  };

  static constexpr uint32_t HEADER_MAGIC = 0x4D455445; // 'METE'
  static constexpr uint16_t HEADER_VERSION = 1;

  TwoWire* wire;
  uint8_t at24Addr;
  bool storageReady;

  PressureSample samples[MAX_SAMPLES];
  uint16_t head;
  uint16_t count;

  static bool inRect(int x, int y, int x0, int y0, int w, int h) {
    return x >= x0 && x <= x0 + w && y >= y0 && y <= y0 + h;
  }

  static constexpr uint16_t sampleSize() { return sizeof(PressureSample); }
  static constexpr uint16_t sampleAddr(uint16_t physicalIndex) {
    return AT24_SAMPLE_BASE + physicalIndex * sampleSize();
  }

  uint16_t physicalIndex(uint16_t logicalIndex) const {
    return (head + logicalIndex) % MAX_SAMPLES;
  }

  bool probeDevice() {
    wire->beginTransmission(at24Addr);
    return wire->endTransmission() == 0;
  }

  bool writeBytes(uint16_t addr, const uint8_t* data, size_t len) {
    while (len > 0) {
      size_t pageRemain = AT24_PAGE_SIZE - (addr % AT24_PAGE_SIZE);
      size_t chunk = (len < pageRemain) ? len : pageRemain;

      wire->beginTransmission(at24Addr);
      wire->write((uint8_t)(addr >> 8));
      wire->write((uint8_t)(addr & 0xFF));
      for (size_t i = 0; i < chunk; i++) wire->write(data[i]);
      if (wire->endTransmission() != 0) return false;

      delay(6);
      addr += (uint16_t)chunk;
      data += chunk;
      len -= chunk;
    }
    return true;
  }

  bool readBytes(uint16_t addr, uint8_t* data, size_t len) {
    while (len > 0) {
      size_t chunk = (len > 32) ? 32 : len;

      wire->beginTransmission(at24Addr);
      wire->write((uint8_t)(addr >> 8));
      wire->write((uint8_t)(addr & 0xFF));
      if (wire->endTransmission(false) != 0) return false;

      size_t got = wire->requestFrom((int)at24Addr, (int)chunk);
      if (got != chunk) return false;
      for (size_t i = 0; i < chunk; i++) data[i] = (uint8_t)wire->read();

      addr += (uint16_t)chunk;
      data += chunk;
      len -= chunk;
    }
    return true;
  }

  bool readHeader() {
    Header h;
    if (!readBytes(AT24_HEADER_ADDR, reinterpret_cast<uint8_t*>(&h), sizeof(h))) return false;
    if (h.magic != HEADER_MAGIC || h.version != HEADER_VERSION) return false;
    head = h.head;
    count = h.count;
    return true;
  }

  void writeHeader() {
    Header h;
    h.magic = HEADER_MAGIC;
    h.head = head;
    h.count = count;
    h.version = HEADER_VERSION;
    h.reserved = 0;
    writeBytes(AT24_HEADER_ADDR, reinterpret_cast<const uint8_t*>(&h), sizeof(h));
  }

  bool readSample(uint16_t physicalIndex, PressureSample& out) {
    if (physicalIndex >= MAX_SAMPLES) return false;
    return readBytes(sampleAddr(physicalIndex), reinterpret_cast<uint8_t*>(&out), sizeof(out));
  }

  void writeSample(uint16_t physicalIndex, const PressureSample& sample) {
    if (physicalIndex >= MAX_SAMPLES) return;
    writeBytes(sampleAddr(physicalIndex), reinterpret_cast<const uint8_t*>(&sample), sizeof(sample));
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
      tft.drawLine(x0 + legend, y, x0 + legend + width, y, WHITE);
    }
  }

  void drawTemperatureYAxis(Adafruit_GFX& tft, float minT, float maxT,
                            int x0, int y0, int height) {
    tft.setTextSize(1);
    tft.setTextColor(WHITE);

    float range = maxT - minT;
    float step = range / 5.0f;
    if (step < 0.2f) step = 0.2f;

    tft.drawLine(x0, y0, x0, y0 + height, WHITE);

    for (float v = minT; v <= maxT + 0.001f; v += step) {
      int y = y0 + height - (int)(((v - minT) * height) / range);
      if (y < y0 || y > y0 + height) continue;

      tft.drawLine(x0, y, x0 + 3, y, WHITE);
      tft.setCursor(x0 + 6, y - 4);
      tft.print(v, 1);
    }
  }
};
