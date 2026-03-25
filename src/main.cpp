#include <Arduino.h>
#include <WiFi.h>
#include <ESPAsyncWebServer.h>
//#include <WebServer.h>
#include <PubSubClient.h>
#include <Wire.h>
#include <SPI.h>
#include <Adafruit_ST7789.h>
#include <Adafruit_GFX.h>
#include <Encoder.h>
#include <DHT.h>
#include <Adafruit_BMP280.h>
#include <Adafruit_BME280.h>
//#include <Adafruit_BME680.h>
#include <bsec.h>
#include <Preferences.h>
#include <SPIFFS.h>
#include <HTTPClient.h>
#include <Update.h>
#include <ArduinoJson.h>
#include <DS1302.h>
#include <WiFiUdp.h>
#include "SampleBuffer.h"

#if __has_include(<NMEA2000_esp32.h>) && __has_include(<N2kMessages.h>)
#include <NMEA2000_esp32.h>
#include <N2kMessages.h>
#define HAS_N2K 1
#else
#define HAS_N2K 0
#endif

String FW_VERSION = "1.0.0";

// ================== USER CONFIG ==================
// Wi‑Fi
const char* ssid = "AndrejMi";
const char* password = "debil123"; // removed hard-coded password; use web UI / NVS
// ⚙️ Statická IP konfigurácia
IPAddress local_IP(192, 168, 1, 30);
IPAddress gateway(192, 168, 0, 90);
IPAddress subnet(255, 255, 255, 0);
IPAddress primaryDNS(8, 8, 8, 8);   // voliteľné
IPAddress secondaryDNS(8, 8, 4, 4); // voliteľné


// MQTT broker
// const char* MQTT_HOST = "192.168.1.216"; // IP alebo hostname
// const uint16_t MQTT_PORT = 1883;
// const char* MQTT_USER = "mqtt"; // nechaj prázdne, ak netreba
// const char* MQTT_PASSWORD = "mqtt1234"; // nechaj prázdne, ak netreba


// Názvy a témy
String deviceName = "esp32-meteo"; // zobrazované meno zariadenia
//String deviceId = "esp32_meteo"; // identifikátor (bez medzier)


// DHT11
#define DHTPIN 4
#define DHTTYPE DHT11

// TFT 2.4" SPI (ST7789)
#define TFT_CS 5
#define TFT_DC 13
#define TFT_RST 4

// I2C + RTC

#define RTC_RST_PIN 27
#define RTC_DAT_PIN 26
#define RTC_CLK_PIN 25

#ifndef I2C_SDA_PIN
#define I2C_SDA_PIN 21
#endif
#ifndef I2C_SCL_PIN
#define I2C_SCL_PIN 22
#endif
#ifndef SEALEVEL_HPA
#define SEALEVEL_HPA 1013.25
#endif

// Intervaly (ms)
unsigned long readIntervalMs = 5000; // čítanie senzora
const unsigned long publishIntervalMs = 10000; // MQTT publish


// ================== GLOBALS ==================
Adafruit_ST7789 tft(TFT_CS, TFT_DC, TFT_RST);
DS1302 rtc(RTC_RST_PIN, RTC_DAT_PIN, RTC_CLK_PIN);
SampleBuffer sampleBuffer;
DHT dht(DHTPIN, DHTTYPE);
Adafruit_BMP280 bmp; // I2C
Adafruit_BME280 bme280; // I2C

//BME680
//Adafruit_BME680 bme680; // I2C
Bsec iaqSensor;


WiFiClient espClient;
PubSubClient mqtt(espClient);
//WebServer server(80);
AsyncWebServer server(80);
Preferences prefs; // NVS storage
bool httpStarted = false; // začneme až keď je Wi‑Fi/AP pripravená
bool displayOk = false;
bool display_update = true;
bool bmpOk = false;
bool bme280Ok = false;
bool bmeOk = false;
uint32_t display_period = 300;
float lastStoredPressure = NAN;
const int encoderA = 32;
const int encoderB = 33;
const int encoderBtn = 14;
const int encoderDirection = -1; // set to -1 if direction is reversed
Encoder* menuEncoder = nullptr;
long lastEncoderPos = 0;
bool lastButtonState = HIGH;
unsigned long lastButtonChangeMs = 0;
unsigned long lastEncoderLogMs = 0;
long lastLoggedEncoderPos = 0;
uint8_t lastEncoderAB = 0;
int8_t encoderStepAccum = 0;

#if HAS_N2K
constexpr int N2K_CAN_RX_PIN = 16;
constexpr int N2K_CAN_TX_PIN = 17;
tNMEA2000_esp32 NMEA2000((gpio_num_t)N2K_CAN_TX_PIN, (gpio_num_t)N2K_CAN_RX_PIN);
const unsigned long n2kPublishIntervalMs = 2000;
unsigned long lastN2kPublishMs = 0;
bool n2kStarted = false;
uint8_t n2kSid = 0;
#endif

constexpr uint16_t MIRROR_UDP_PORT = 1234;
constexpr uint16_t MIRROR_TCP_PORT = 1235;
constexpr uint8_t MIRROR_TCP_MAX_CLIENTS = 4;
WiFiUDP mirrorUdp;
WiFiServer mirrorTcpServer(MIRROR_TCP_PORT);
WiFiClient mirrorTcpClients[MIRROR_TCP_MAX_CLIENTS];
bool mirrorSocketsStarted = false;

#if HAS_N2K
class MirrorActisenseBufferStream : public Stream {
public:
  static const size_t MAX_LEN = 256;
  uint8_t data[MAX_LEN];
  size_t len = 0;

  void reset() { len = 0; }

  int available() override { return 0; }
  int read() override { return -1; }
  int peek() override { return -1; }
  void flush() override {}

  size_t write(uint8_t b) override {
    if (len < MAX_LEN) data[len++] = b;
    return 1;
  }

  size_t write(const uint8_t *buffer, size_t size) override {
    size_t writable = (len < MAX_LEN) ? (MAX_LEN - len) : 0;
    size_t copyLen = (size < writable) ? size : writable;
    for (size_t i = 0; i < copyLen; i++) data[len + i] = buffer[i];
    len += copyLen;
    return copyLen;
  }
};

MirrorActisenseBufferStream mirrorActisenseBuffer;
#endif

enum MenuState {
  MENU_IDLE,
  MENU_MAIN,
  MENU_SET_TIME_DATE,
  MENU_SELECT_DATE_TIME,
  MENU_EDIT_DATE,
  MENU_EDIT_TIME,
  MENU_SET_INTERVAL_TLAK,
  MENU_SET_INTERVAL_TEPL,
  MENU_SET_DELTA,
  MENU_CONFIG
};

MenuState menuState = MENU_IDLE;
int selectedIndex = 0;
Time editTime(2026, 1, 1, 0, 0, 0, Time::kThursday);
uint8_t tlakIntervalSec = 30;
uint16_t pressure_delta_x100 = 2;

float currentGas = NAN;   // BME680 gas resistance (ohms)
String sensorName = "bmp280";

unsigned long bootMs = 0;
float bsecIaq = NAN;
float bsecEco2 = NAN;   // ppm (odhad)
float bsecBvoc = NAN;   // ppm (odhad)
uint8_t bsecAcc = 0;    // 0..3

// ---- runtime config (loaded from NVS) ----
struct Config {
  String wifi_ssid = ssid;
  String wifi_pass = password;
  bool ip_static = false;
  String ip;
  String gw;
  String sub;
  String dns;


  bool mqtt_enabled = false;
  String mqtt_host = "192.168.1.216";
  uint32_t mqtt_port = 1883;
  // String mqtt_user = "mqtt";
  // String mqtt_pass= "mqtt1234";
  String mqtt_user;
  String mqtt_pass;


  String meteo_id = "m1";
  String suggested_area = "Home";

  uint8_t sensor_type = 0;   // 0=BMP280, 1=BME680, 2=DHT11, 3=BME280
  bool has_display = true;   // display pripojeny?
  uint8_t i2c_addr_bmp = 0x76;
  uint8_t i2c_addr_bme = 0x77;
  bool auto_update = false; // auto-download updates announced via MQTT
} cfg;

String baseTopic; // home/meteo
String stateTopic; // .../state
String availabilityTopic; // .../status
String updateAnnounceTopic; // .../update/announce (HA tells device about update)
String updateCmdTopic; // .../update/cmd (start update)

bool updateAvailable = false;
String updateUrl = "";
String updateVersion = "";
bool updating = false;
String fwUpdateUrl = "";
String fsUpdateUrl = "";
String fsVersion = "unknown";
String fwMin = "0.0.0";

float currentTemp = NAN;
float currentHum = NAN;
float currentPres = NAN;

unsigned long lastReadMs = 0;
unsigned long lastPublishMs = 0;
unsigned long lastClockRefreshMs = 0;

unsigned long lastBsecRunMs = 0;
const unsigned long bsecRunIntervalMs = 200; // 100..500 ms je OK

uint32_t toUnixTimestamp(Time t) {
  const uint16_t daysInMonth[] = {31,28,31,30,31,30,31,31,30,31,30,31};
  uint32_t days = 0;

  for (int y = 1970; y < t.yr; y++) {
    days += (y % 4 == 0) ? 366 : 365;
  }
  for (int m = 1; m < t.mon; m++) {
    days += daysInMonth[m - 1];
    if (m == 2 && t.yr % 4 == 0) days += 1;
  }

  days += (t.date > 0 ? t.date - 1 : 0);
  return days * 86400UL + t.hr * 3600UL + t.min * 60UL + t.sec;
}

uint32_t getCurrentTime() {
  Time now = rtc.time();
  return toUnixTimestamp(now);
}

uint8_t vypocitajDOW(uint16_t year, uint8_t month, uint8_t day);
void drawItem(int index, const String &label);
void drawMenu();
void drawIdleScreen();
void processButtonPress();
void updateDateField();
void updateTimeField();
void handleEncoder();
void handleButton();
void logWithTime(const String &msg);
void scanAt24c256();
void handleApiHistory(AsyncWebServerRequest *request);
const char* graphPeriodLabel(uint32_t seconds);
void initN2k();
void handleN2k(unsigned long nowMs);
void initMirrorSockets();
void handleMirrorTcp();
void mirrorTelemetryLine(const String &line);
#if HAS_N2K
void mirrorN2kActisense(const tN2kMsg &msg);
#endif

// ================== HELPERS ==================
String chipIdHex() {
  uint64_t chipid = ESP.getEfuseMac();
  char buf[17];
  sprintf(buf, "%04X%08X", (uint16_t)(chipid >> 32), (uint32_t)chipid);
  return String(buf);
}

IPAddress parseIP(const String &s) {
IPAddress ip;
if (ip.fromString(s)) return ip;
  return IPAddress(); // 0.0.0.0
}

// Read a file from SPIFFS, return fallback if file missing or read fails
String readFileOrFallback(const char* path, const String &fallback) {
  if (!SPIFFS.exists(path)) return fallback;
  File f = SPIFFS.open(path, "r");
  if (!f) return fallback;
  String s;
  s.reserve(f.size());
  while (f.available()) s += (char)f.read();
  f.close();
  return s;
}

String toHexAddr(uint8_t a) {
  char buf[6];
  snprintf(buf, sizeof(buf), "0x%02X", a);
  return String(buf);
}

void logWithTime(const String &msg) {
  Time now = rtc.time();
  if (now.yr >= 2020 && now.yr <= 2099) {
    char ts[24];
    snprintf(ts, sizeof(ts), "%04u-%02u-%02u %02u:%02u:%02u",
             now.yr, now.mon, now.date, now.hr, now.min, now.sec);
    Serial.printf("[%s] %s\n", ts, msg.c_str());
  } else {
    Serial.printf("[t+%lus] %s\n", millis() / 1000UL, msg.c_str());
  }
}

void scanAt24c256() {
  bool found = false;
  for (uint8_t addr = 0x50; addr <= 0x57; addr++) {
    Wire.beginTransmission(addr);
    uint8_t err = Wire.endTransmission();
    if (err == 0) {
      found = true;
      logWithTime(String("[I2C] EEPROM AT24C256 detected at ") + toHexAddr(addr));
    }
  }
  if (!found) {
    logWithTime("[I2C] EEPROM AT24C256 not found on 0x50..0x57");
  }
}

const char* graphPeriodLabel(uint32_t seconds) {
  switch (seconds) {
    case 300: return "5m";
    case 3600: return "1h";
    case 10800: return "3h";
    case 21600: return "6h";
    case 86400: return "24h";
    default: return "?";
  }
}

void initMirrorSockets() {
  if (mirrorSocketsStarted) return;
  mirrorUdp.begin(MIRROR_UDP_PORT);
  mirrorTcpServer.begin();
  mirrorTcpServer.setNoDelay(true);
  mirrorSocketsStarted = true;
  logWithTime("[MIRROR] UDP 1234 + TCP 1235 started");
}

void handleMirrorTcp() {
  if (!mirrorSocketsStarted || WiFi.status() != WL_CONNECTED) return;

  WiFiClient incoming = mirrorTcpServer.available();
  if (!incoming) return;

  for (uint8_t i = 0; i < MIRROR_TCP_MAX_CLIENTS; i++) {
    if (!mirrorTcpClients[i] || !mirrorTcpClients[i].connected()) {
      if (mirrorTcpClients[i]) mirrorTcpClients[i].stop();
      mirrorTcpClients[i] = incoming;
      incoming = WiFiClient();
      logWithTime(String("[MIRROR] TCP client connected slot=") + String(i));
      break;
    }
  }

  if (incoming) {
    incoming.stop();
    logWithTime("[MIRROR] TCP client rejected (no free slot)");
  }
}

void mirrorTelemetryLine(const String &line) {
  if (!mirrorSocketsStarted || WiFi.status() != WL_CONNECTED) return;

  mirrorUdp.beginPacket(IPAddress(255, 255, 255, 255), MIRROR_UDP_PORT);
  mirrorUdp.print(line);
  mirrorUdp.endPacket();

  for (uint8_t i = 0; i < MIRROR_TCP_MAX_CLIENTS; i++) {
    if (!mirrorTcpClients[i]) continue;
    if (!mirrorTcpClients[i].connected()) {
      mirrorTcpClients[i].stop();
      continue;
    }
    mirrorTcpClients[i].print(line);
  }
}

#if HAS_N2K
void mirrorN2kActisense(const tN2kMsg &msg) {
  if (!mirrorSocketsStarted || WiFi.status() != WL_CONNECTED) return;

  mirrorActisenseBuffer.reset();
  msg.SendInActisenseFormat(&mirrorActisenseBuffer);
  if (mirrorActisenseBuffer.len == 0) return;

  mirrorUdp.beginPacket(IPAddress(255, 255, 255, 255), MIRROR_UDP_PORT);
  mirrorUdp.write(mirrorActisenseBuffer.data, mirrorActisenseBuffer.len);
  mirrorUdp.endPacket();

  for (uint8_t i = 0; i < MIRROR_TCP_MAX_CLIENTS; i++) {
    if (!mirrorTcpClients[i]) continue;
    if (!mirrorTcpClients[i].connected()) {
      mirrorTcpClients[i].stop();
      continue;
    }
    mirrorTcpClients[i].write(mirrorActisenseBuffer.data, mirrorActisenseBuffer.len);
  }
}
#endif

void initN2k() {
#if HAS_N2K
  NMEA2000.SetN2kCANMsgBufSize(4);
  NMEA2000.SetN2kCANReceiveFrameBufSize(250);
  NMEA2000.SetN2kCANSendFrameBufSize(250);

  NMEA2000.SetProductInformation(
    "1001",
    100,
    "ESP32 METEO",
    FW_VERSION.c_str(),
    FW_VERSION.c_str()
  );
  NMEA2000.SetDeviceInformation(1, 130, 75, 2046);
  NMEA2000.SetMode(tNMEA2000::N2km_NodeOnly, 22);
  NMEA2000.EnableForward(false);
  NMEA2000.Open();

  n2kStarted = true;
  logWithTime("[N2K] started on ESP32 TWAI RX=16 TX=17");
#else
  logWithTime("[N2K] library not available in build");
#endif
}

void handleN2k(unsigned long nowMs) {
#if HAS_N2K
  if (!n2kStarted) return;

  NMEA2000.ParseMessages();

  if (nowMs - lastN2kPublishMs < n2kPublishIntervalMs) return;
  lastN2kPublishMs = nowMs;

  tN2kMsg n2kMsg;

  if (!isnan(currentTemp)) {
    SetN2kPGN130312(n2kMsg, n2kSid++, 0, N2kts_OutsideTemperature, currentTemp + 273.15, N2kDoubleNA);
    NMEA2000.SendMsg(n2kMsg);
    mirrorN2kActisense(n2kMsg);
  }

  if (!isnan(currentHum)) {
    SetN2kPGN130313(n2kMsg, n2kSid++, 0, N2khs_OutsideHumidity, currentHum, N2kDoubleNA);
    NMEA2000.SendMsg(n2kMsg);
    mirrorN2kActisense(n2kMsg);
  }

  if (!isnan(currentPres)) {
    SetN2kPGN130314(n2kMsg, n2kSid++, 0, N2kps_Atmospheric, currentPres *10);
    NMEA2000.SendMsg(n2kMsg);
    mirrorN2kActisense(n2kMsg);
  }
#else
  (void)nowMs;
#endif
}

String normalizeVersion(String v) {
  v.trim();
  if (v.startsWith("v") || v.startsWith("V")) v = v.substring(1);
  return v;
}

int semverCompare(const String &leftRaw, const String &rightRaw) {
  String left = normalizeVersion(leftRaw);
  String right = normalizeVersion(rightRaw);

  int l1 = 0, l2 = 0, l3 = 0;
  int r1 = 0, r2 = 0, r3 = 0;

  if (sscanf(left.c_str(), "%d.%d.%d", &l1, &l2, &l3) != 3) return -2;
  if (sscanf(right.c_str(), "%d.%d.%d", &r1, &r2, &r3) != 3) return 2;

  if (l1 != r1) return l1 > r1 ? 1 : -1;
  if (l2 != r2) return l2 > r2 ? 1 : -1;
  if (l3 != r3) return l3 > r3 ? 1 : -1;
  return 0;
}

void saveConfig() {
  prefs.begin("barometer", false);
  prefs.putString("wifi_ssid", cfg.wifi_ssid);
  prefs.putString("wifi_pass", cfg.wifi_pass);
  prefs.putUChar("ip_static", cfg.ip_static ? 1 : 0);
  prefs.putString("ip", cfg.ip);
  prefs.putString("gw", cfg.gw);
  prefs.putString("sub", cfg.sub);
  prefs.putString("dns", cfg.dns);


  prefs.putUChar("mqtt_en", cfg.mqtt_enabled ? 1 : 0);
  prefs.putString("mqtt_host", cfg.mqtt_host);
  prefs.putUInt("mqtt_port", cfg.mqtt_port);
  prefs.putString("mqtt_user", cfg.mqtt_user);
  prefs.putString("mqtt_pass", cfg.mqtt_pass);


  prefs.putString("meteo_id", cfg.meteo_id);
  prefs.putString("area", cfg.suggested_area);
  
  prefs.putUChar("sensor_type", cfg.sensor_type);
  prefs.putUChar("has_display", cfg.has_display ? 1 : 0);
  prefs.putUChar("bmp_addr", cfg.i2c_addr_bmp);
  prefs.putUChar("bme_addr", cfg.i2c_addr_bme);
  prefs.putUChar("auto_update", cfg.auto_update ? 1 : 0);
  prefs.putUInt("read_ms", readIntervalMs);
  prefs.putUShort("p_delta", pressure_delta_x100);
  prefs.end();
}


void loadConfig() {
  prefs.begin("barometer", true);
  Serial.print("[Config] begin");
  String storedWifi = prefs.getString("wifi_ssid", "");
  String storedMeteoId = prefs.getString("meteo_id", "");

  cfg.wifi_ssid = prefs.getString("wifi_ssid", cfg.wifi_ssid);
  Serial.println(cfg.wifi_ssid);
  cfg.wifi_pass = prefs.getString("wifi_pass", cfg.wifi_pass);
  Serial.println(cfg.wifi_pass);
  cfg.ip_static = prefs.getUChar("ip_static", cfg.ip_static ? 1 : 0);
  Serial.println(cfg.ip_static);
  cfg.ip = prefs.getString("ip", cfg.ip);
  Serial.println(cfg.ip);
  cfg.gw = prefs.getString("gw", cfg.gw);
  Serial.println(cfg.gw);
  cfg.sub = prefs.getString("sub", cfg.sub);
  Serial.println(cfg.sub);
  cfg.dns = prefs.getString("dns", cfg.dns);
  Serial.println(cfg.dns);


  cfg.mqtt_enabled = prefs.getUChar("mqtt_en", cfg.mqtt_enabled ? 1 : 0);
  Serial.printf("mqtt_enabled=%d\n", cfg.mqtt_enabled ? 1 : 0);
  cfg.mqtt_host = prefs.getString("mqtt_host", cfg.mqtt_host);
  Serial.println(cfg.mqtt_host);
  cfg.mqtt_port = prefs.getUInt("mqtt_port", cfg.mqtt_port);
  Serial.println(cfg.mqtt_port);
  cfg.mqtt_user = prefs.getString("mqtt_user", cfg.mqtt_user);
  Serial.println(cfg.mqtt_user);
  cfg.mqtt_pass = prefs.getString("mqtt_pass", cfg.mqtt_pass);
  Serial.println(cfg.mqtt_pass);


  cfg.meteo_id = prefs.getString("meteo_id", cfg.meteo_id);
  Serial.println(cfg.meteo_id);
  cfg.suggested_area = prefs.getString("area", cfg.suggested_area);
  Serial.println(cfg.suggested_area);
  
  cfg.sensor_type = prefs.getUChar("sensor_type", cfg.sensor_type);
  Serial.println(cfg.sensor_type);
  cfg.has_display = prefs.getUChar("has_display", cfg.has_display ? 1 : 0);
  Serial.println(cfg.has_display);
  cfg.i2c_addr_bmp = prefs.getUChar("bmp_addr", cfg.i2c_addr_bmp);
  Serial.println(cfg.i2c_addr_bmp);
  cfg.i2c_addr_bme = prefs.getUChar("bme_addr", cfg.i2c_addr_bme);
  Serial.println(cfg.i2c_addr_bme);

  cfg.auto_update = prefs.getUChar("auto_update", cfg.auto_update ? 1 : 0);
  Serial.printf("auto_update=%d\n", cfg.auto_update ? 1 : 0);

  readIntervalMs = prefs.getUInt("read_ms", readIntervalMs);
  tlakIntervalSec = (uint8_t)max(1UL, readIntervalMs / 1000UL);
  pressure_delta_x100 = prefs.getUShort("p_delta", pressure_delta_x100);
  Serial.printf("readIntervalMs=%lu pressure_delta_x100=%u\n", readIntervalMs, pressure_delta_x100);

  prefs.end();
  Serial.println(" [End]");

  (void)storedWifi;
  (void)storedMeteoId;

}


void applyNetworkConfig() {
  if (cfg.ip_static) {
    IPAddress lip = parseIP(cfg.ip);
    IPAddress gw = parseIP(cfg.gw);
    IPAddress sub = parseIP(cfg.sub);
    IPAddress dns = parseIP(cfg.dns);
    if (dns == IPAddress()) dns = gw; // fallback
    if (lip != IPAddress() && gw != IPAddress() && sub != IPAddress()) {
      WiFi.config(lip, gw, sub, dns);
    }
  } else {
    // clear any previous static config
    WiFi.config(0U, 0U, 0U);
  }
}


void startApConfig() {
  String ap = String("METEO-") + chipIdHex();
  WiFi.mode(WIFI_AP);
  WiFi.softAP(ap.c_str());
  Serial.printf("[WiFi] AP mode: %s IP: %s", ap.c_str(), WiFi.softAPIP().toString().c_str());
}

void ensureWifi() {
  if (WiFi.status() == WL_CONNECTED) return;
  WiFi.mode(WIFI_STA);
  applyNetworkConfig();
  WiFi.begin(cfg.wifi_ssid, cfg.wifi_pass);
  Serial.printf("\n[WiFi] Connecting to %s P:%s ...\n", cfg.wifi_ssid, cfg.wifi_pass);
  unsigned long start = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - start < 15000) {
    delay(200);
    Serial.print(".");
  }
  if (WiFi.status() == WL_CONNECTED) {
    Serial.println("\n[WiFi]WiFi pripojené! IP: " + WiFi.localIP().toString());
    Serial.printf("[WiFi] Connected. IP: %s\n", WiFi.localIP().toString().c_str());
  } else {
    Serial.println("[WiFi] Failed to connect (timeout). Will retry...");
  }
}

void drawDisplay() {
  if (!displayOk) return;
  if (menuState != MENU_IDLE) return;
  if (!display_update) return;

  Time now = rtc.time();

  tft.fillRect(0, 0, 320, 130, BLACK);
  tft.setTextSize(1);
  tft.setTextColor(WHITE);
  tft.setCursor(10, 5);
  tft.print(now.date);
  tft.print(".");
  tft.print(now.mon);
  tft.print(".");
  tft.print(now.yr);
  tft.print(" ");
  if (now.hr < 10) tft.print("0");
  tft.print(now.hr);
  tft.print(":");
  if (now.min < 10) tft.print("0");
  tft.print(now.min);
  tft.print(":");
  if (now.sec < 10) tft.print("0");
  tft.print(now.sec);

  tft.setTextSize(1);
  tft.setTextColor(WHITE);
  tft.setCursor(240, 5);
  tft.print("Graf:");
  tft.setCursor(270, 5);
  tft.print(graphPeriodLabel(display_period));

  tft.setTextSize(3);
  tft.setTextColor(YELLOW);
  tft.setCursor(10, 45);
  tft.print("P: ");
  if (isnan(currentPres)) tft.print("--.-");
  else tft.print(currentPres, 2);
  tft.print("hPa");

  tft.setTextColor(CYAN);
  tft.setCursor(10, 85);
  tft.print("T: ");
  if (isnan(currentTemp)) tft.print("--.-");
  else tft.print(currentTemp, 1);
  tft.print("C");

  tft.setCursor(200, 85);
  if (isnan(currentHum)) tft.print("--");
  else tft.print(currentHum, 0);
  tft.print("%");

  sampleBuffer.drawGraph(tft, getCurrentTime(), display_period, 50, 140, 260, 90);
  display_update = false;
}

String deviceJson() {
  String dev = "{";
  dev += "\"identifiers\":[\"" + cfg.meteo_id + "_" + chipIdHex() + "\"],";
  dev += "\"name\":\"" + deviceName + "\",";
  dev += "\"manufacturer\":\"AGR\",\"model\":\"ESP32 METEO\",\"sw_version\":\"" + FW_VERSION + "\",";
  dev += "\"suggested_area\":\"" + String(cfg.suggested_area) + "\"";
  dev += "}";
  return dev;
}

void publishDiscovery() {
  String dev = deviceJson();


  // temperature sensor
  String tTopic = "homeassistant/sensor/" + cfg.meteo_id + "_temperature/config";
  String tPayload = "{";
  tPayload += "\"name\":\"" + deviceName + " Temperature\",";
  tPayload += "\"unique_id\":\"" + deviceName + "_" + cfg.meteo_id + "_temperature\",";
  tPayload += "\"state_topic\":\"" + stateTopic + "\",";
  tPayload += "\"value_template\":\"{{ value_json.temperature }}\",";
  tPayload += "\"device_class\":\"temperature\",";
  tPayload += "\"unit_of_measurement\":\"°C\",";
  tPayload += "\"state_class\":\"measurement\",";
  tPayload += "\"availability_topic\":\"" + availabilityTopic + "\",";
  tPayload += "\"device\":" + dev + "}";
  mqtt.publish(tTopic.c_str(), tPayload.c_str(), true);


  // humidity sensor
  String hTopic = "homeassistant/sensor/" + cfg.meteo_id + "_humidity/config";
  String hPayload = "{";
  hPayload += "\"name\":\"" + deviceName + " Humidity\",";
  hPayload += "\"unique_id\":\"" + deviceName + "_" + cfg.meteo_id + "_humidity\",";
  hPayload += "\"state_topic\":\"" + stateTopic + "\",";
  hPayload += "\"value_template\":\"{{ value_json.humidity }}\",";
  hPayload += "\"device_class\":\"humidity\",";
  hPayload += "\"unit_of_measurement\":\"%\",";
  hPayload += "\"state_class\":\"measurement\",";
  hPayload += "\"availability_topic\":\"" + availabilityTopic + "\",";
  hPayload += "\"device\":" + dev + "}";
  mqtt.publish(hTopic.c_str(), hPayload.c_str(), true);

  // pressure sensor
  String pTopic = "homeassistant/sensor/" + cfg.meteo_id + "_pressure/config";
  String pPayload = "{";
  pPayload += "\"name\":\"" + deviceName + " Pressure\",";
  pPayload += "\"unique_id\":\"" + deviceName + "_" + cfg.meteo_id + "_pressure\",";
  pPayload += "\"state_topic\":\"" + stateTopic + "\",";
  pPayload += "\"value_template\":\"{{ value_json.pressure }}\",";
  pPayload += "\"device_class\":\"pressure\",";
  pPayload += "\"unit_of_measurement\":\"hPa\",";
  pPayload += "\"state_class\":\"measurement\",";
  pPayload += "\"availability_topic\":\"" + availabilityTopic + "\",";
  pPayload += "\"device\":" + dev + "}";
  mqtt.publish(pTopic.c_str(), pPayload.c_str(), true);

  // gas sensor (BME680)
  String gTopic = "homeassistant/sensor/" + cfg.meteo_id + "_gas/config";
  String gPayload = "{";
  gPayload += "\"name\":\"" + deviceName + " Gas\",";
  gPayload += "\"unique_id\":\"" + deviceName + "_" + cfg.meteo_id + "_gas\",";
  gPayload += "\"state_topic\":\"" + stateTopic + "\",";
  gPayload += "\"value_template\":\"{{ value_json.gas }}\",";
  gPayload += "\"unit_of_measurement\":\"Ω\",";
  gPayload += "\"state_class\":\"measurement\",";
  gPayload += "\"availability_topic\":\"" + availabilityTopic + "\",";
  gPayload += "\"device\":" + dev + "}";
  mqtt.publish(gTopic.c_str(), gPayload.c_str(), true);

  //eCO2
  String c2Topic = "homeassistant/sensor/" + cfg.meteo_id + "_eco2/config";
  String c2Payload = "{";
  c2Payload += "\"name\":\"" + deviceName + " eCO2\",";
  c2Payload += "\"unique_id\":\"" + deviceName + "_" + cfg.meteo_id + "_eco2\",";
  c2Payload += "\"state_topic\":\"" + stateTopic + "\",";
  c2Payload += "\"value_template\":\"{{ value_json.eco2 }}\",";
  c2Payload += "\"device_class\":\"carbon_dioxide\",";
  c2Payload += "\"unit_of_measurement\":\"ppm\",";
  c2Payload += "\"state_class\":\"measurement\",";
  c2Payload += "\"availability_topic\":\"" + availabilityTopic + "\",";
  c2Payload += "\"device\":" + dev + "}";
  mqtt.publish(c2Topic.c_str(), c2Payload.c_str(), true);

  //bVOC
  String vTopic = "homeassistant/sensor/" + cfg.meteo_id + "_bvoc/config";
  String vPayload = "{";
  vPayload += "\"name\":\"" + deviceName + " bVOC\",";
  vPayload += "\"unique_id\":\"" + deviceName + "_" + cfg.meteo_id + "_bvoc\",";
  vPayload += "\"state_topic\":\"" + stateTopic + "\",";
  vPayload += "\"value_template\":\"{{ value_json.bvoc }}\",";
  vPayload += "\"unit_of_measurement\":\"ppm\",";
  vPayload += "\"state_class\":\"measurement\",";
  vPayload += "\"availability_topic\":\"" + availabilityTopic + "\",";
  vPayload += "\"device\":" + dev + "}";
  mqtt.publish(vTopic.c_str(), vPayload.c_str(), true);

  //IAQ
  String iTopic = "homeassistant/sensor/" + cfg.meteo_id + "_iaq/config";
  String iPayload = "{";
  iPayload += "\"name\":\"" + deviceName + " IAQ\",";
  iPayload += "\"unique_id\":\"" + deviceName + "_" + cfg.meteo_id + "_iaq\",";
  iPayload += "\"state_topic\":\"" + stateTopic + "\",";
  iPayload += "\"value_template\":\"{{ value_json.iaq }}\",";
  iPayload += "\"state_class\":\"measurement\",";
  iPayload += "\"availability_topic\":\"" + availabilityTopic + "\",";
  iPayload += "\"device\":" + dev + "}";
  mqtt.publish(iTopic.c_str(), iPayload.c_str(), true);

  String aTopic = "homeassistant/sensor/" + cfg.meteo_id + "_iaq_acc/config";
  String aPayload = "{";
  aPayload += "\"name\":\"" + deviceName + " IAQ Accuracy\",";
  aPayload += "\"unique_id\":\"" + deviceName + "_" + cfg.meteo_id + "_iaq_acc\",";
  aPayload += "\"state_topic\":\"" + stateTopic + "\",";
  aPayload += "\"value_template\":\"{{ value_json.iaq_acc }}\",";
  aPayload += "\"state_class\":\"measurement\",";
  aPayload += "\"availability_topic\":\"" + availabilityTopic + "\",";
  aPayload += "\"device\":" + dev + "}";
  mqtt.publish(aTopic.c_str(), aPayload.c_str(), true);

  // update available binary_sensor
  String uTopic = "homeassistant/binary_sensor/" + cfg.meteo_id + "_update/config";
  String uPayload = "{";
  uPayload += "\"name\":\"" + deviceName + " Update Available\",";
  uPayload += "\"unique_id\":\"" + deviceName + "_" + cfg.meteo_id + "_update\",";
  uPayload += "\"state_topic\":\"" + stateTopic + "\",";
  uPayload += "\"value_template\":\"{{ value_json.update_available }}\",";
  uPayload += "\"availability_topic\":\"" + availabilityTopic + "\",";
  uPayload += "\"device\":" + dev + "}";
  mqtt.publish(uTopic.c_str(), uPayload.c_str(), true);
}

void publishAvailability(const char* status) {
  mqtt.publish(availabilityTopic.c_str(), status, true);
}

void loadFsManifest() {
  if (!SPIFFS.exists("/manifest.json")) {
    Serial.println("[FS] manifest.json missing");
    return;
  }

  File f = SPIFFS.open("/manifest.json", "r");
  if (!f) return;

  StaticJsonDocument<256> doc;
  DeserializationError err = deserializeJson(doc, f);
  f.close();

  if (err) {
    Serial.println("[FS] manifest parse error");
    return;
  }

  fsVersion = doc["fs_version"] | "unknown";
  fwMin     = doc["fw_min"] | "0.0.0";

  Serial.printf("[FS] version=%s fw_min=%s\n",
                fsVersion.c_str(), fwMin.c_str());
}

bool fsCompatible() {
  return semverCompare(FW_VERSION, fwMin) >= 0;
}

bool announcementTargetsMe(const String &payload) {
  // payload may be JSON like {"version":"1.2","url":"http://..."}
  // optional fields: "target":"t1" or "targets":["t1","t2"] or "target":"all"
  if (payload.indexOf("\"target\"") >= 0) {
    int i = payload.indexOf('\"', payload.indexOf("\"target\"")+8);
    if (i >= 0) {
      int j = payload.indexOf('\"', i+1);
      if (j > i) {
        String val = payload.substring(i+1, j);
        val.toLowerCase();
        if (val == "all") return true;
        if (val == cfg.meteo_id) return true;
        return false;
      }
    }
  }
  if (payload.indexOf("\"targets\"") >= 0) {
    // crude check: look for "<id>" somewhere after "targets"
    int pos = payload.indexOf(cfg.meteo_id);
    if (pos >= 0) return true;
    return false;
  }
  // no explicit target -> intended for all
  return true;
}

void performUpdate(const String &url, bool isFirmware) {
    HTTPClient http;
    http.begin(url);
    int code = http.GET();
    if (code == HTTP_CODE_OK) {
        int len = http.getSize();
        WiFiClient *stream = http.getStreamPtr();
        if (Update.begin(len, isFirmware ? U_FLASH : U_SPIFFS)) {
            size_t written = Update.writeStream(*stream);
            if (written == (size_t)len) {
                Serial.printf("[UPDATE] %s write complete\n", isFirmware ? "FW" : "FS");
                if (Update.end(true)) {
                    Serial.printf("[UPDATE] %s update successful\n", isFirmware ? "FW" : "FS");
                    if (isFirmware) {
                        Serial.println("[UPDATE] Rebooting...");
                        delay(500);
                        ESP.restart();
                    }
                } else {
                    Serial.printf("[UPDATE] %s update failed: %d\n", isFirmware ? "FW" : "FS", Update.getError());
                }
            } else {
                Serial.printf("[UPDATE] %s written %u/%d bytes\n", isFirmware ? "FW" : "FS", (unsigned)written, len);
            }
        } else {
            Serial.printf("[UPDATE] Cannot begin %s update\n", isFirmware ? "FW" : "FS");
        }
    } else {
        Serial.printf("[UPDATE] HTTP GET %s failed: %d\n", url.c_str(), code);
    }
    http.end();
}

void mqttCallback(char* topic, byte* payload, unsigned int length) {
  String t = String(topic);
  String msg;
  for (unsigned int i = 0; i < length; i++) msg += (char)payload[i];
  msg.trim();


  if (t == updateAnnounceTopic) {
  // payload:
  // { "version":"1.4.1", "fw_url":"...", "fs_url":"...", "target":"all" }

  String s = msg;

  updateVersion = "";
  fwUpdateUrl = "";
  fsUpdateUrl = "";
  updateAvailable = false;

  auto extract = [&](const char* key) -> String {
    int i = s.indexOf(key);
    if (i < 0) return "";
    int p = s.indexOf('"', i + strlen(key));
    int q = s.indexOf('"', p + 1);
    if (p >= 0 && q > p) return s.substring(p + 1, q);
    return "";
  };

  updateVersion = extract("\"version\"");
  fwUpdateUrl   = extract("\"fw_url\"");
  fsUpdateUrl   = extract("\"fs_url\"");

  updateVersion = normalizeVersion(updateVersion);
  fwUpdateUrl.trim();
  fsUpdateUrl.trim();

  if (!announcementTargetsMe(s)) {
    Serial.println("[UPDATE] Announcement not for me");
    return;
  }

  if (semverCompare(updateVersion, FW_VERSION) > 0) {
    Serial.printf("[UPDATE] FW update available: %s\n", updateVersion.c_str());
  } else {
    fwUpdateUrl = "";
  }
  if (semverCompare(updateVersion, fsVersion) > 0 && fsCompatible()) {
    Serial.printf("[UPDATE] FS update available: %s\n", updateVersion.c_str());
  } else {
    fsUpdateUrl = "";
  }
  
  updateAvailable = fwUpdateUrl.length() || fsUpdateUrl.length();

  Serial.printf(
    "[UPDATE] Announce v=%s fw=%s fs=%s\n",
    updateVersion.c_str(),
    fwUpdateUrl.c_str(),
    fsUpdateUrl.c_str()
  );

  Serial.printf(
    "[UPDATE] Local versions fw=%s fs=%s | cmp(v,fw)=%d cmp(v,fs)=%d\n",
    FW_VERSION.c_str(),
    fsVersion.c_str(),
    semverCompare(updateVersion, FW_VERSION),
    semverCompare(updateVersion, fsVersion)
  );

  lastPublishMs = 0;

  if (!cfg.auto_update || updating || !updateAvailable) return;

  updating = true;
  Serial.println("[UPDATE] Auto update enabled → starting task");

  xTaskCreate([](void*) {

    // 1️⃣ FS UPDATE FIRST (ak existuje)
    if (fsUpdateUrl.length()) {
      Serial.println("[UPDATE] Updating FS...");
      performUpdate(fsUpdateUrl, false);

      // po FS update sa NERESTARTUJE
      Serial.println("[UPDATE] FS update done");
      delay(500);
    }

    // 2️⃣ FW UPDATE (ak existuje)
    if (fwUpdateUrl.length()) {
      Serial.println("[UPDATE] Updating FW...");
      performUpdate(fwUpdateUrl, true);
      // performUpdate(FW) robí restart
    }

    // fallback (ak bol len FS update)
    Serial.println("[UPDATE] Only FS updated → reboot");
    delay(500);
    ESP.restart();

  }, "otaAuto", 8192, nullptr, 1, nullptr);
}


  else if (t == updateCmdTopic) {
    String s = msg;
    s.trim(); s.toLowerCase();
    if (s == "start") {
      // attempt immediate update (if announced)
      Serial.println("[UPDATE] start command via MQTT");
      if (updateAvailable && updateUrl.length() && !updating) {
        // reuse API start behaviour: create a task
        xTaskCreate([](void* param){
          String url = updateUrl;
          HTTPClient http;
          http.begin(url);
          int code = http.GET();
          if (code == HTTP_CODE_OK) {
            int len = http.getSize();
            Serial.printf("[UPDATE] Got %d bytes\n", len);
            WiFiClient *stream = http.getStreamPtr();
            if (Update.begin(len)) {
              size_t written = Update.writeStream(*stream);
              if (written == (size_t)len) {
                Serial.println("[UPDATE] Write complete, finalizing...");
                if (Update.end(true)) {
                  Serial.println("[UPDATE] Update successful, rebooting...");
                  delay(500);
                  ESP.restart();
                } else {
                  Serial.printf("[UPDATE] Update failed: %d\n", Update.getError());
                }
              } else {
                Serial.printf("[UPDATE] Written %u/%d bytes\n", (unsigned)written, len);
              }
            } else {
              Serial.println("[UPDATE] Not enough space or cannot begin update");
            }
          } else {
            Serial.printf("[UPDATE] HTTP GET failed: %d\n", code);
          }
          updating = false;
          vTaskDelete(NULL);
        }, "updateCmd", 8192, NULL, 1, NULL);
      }
    }
  }
}

bool ensureMqtt() {
  if (!cfg.mqtt_enabled) {
    if (mqtt.connected()) {
      mqtt.disconnect();
      Serial.println("[MQTT] Disabled in config -> disconnected");
    }
    return false;
  }

  if (mqtt.connected()) return true;
  mqtt.setServer(cfg.mqtt_host.c_str(), cfg.mqtt_port);
  mqtt.setCallback(mqttCallback);


  String clientId = deviceName + "_" + cfg.meteo_id + String("_") + chipIdHex();
  availabilityTopic = "home/meteo/" + cfg.meteo_id + "/status";


  Serial.printf("\n[MQTT] Connecting as %s to %s:%u...", clientId.c_str(), cfg.mqtt_host, cfg.mqtt_port);

  bool ok = false;
  if (strlen(cfg.mqtt_user.c_str())) {
    ok = mqtt.connect(clientId.c_str(), cfg.mqtt_user.c_str(), cfg.mqtt_pass.c_str(),
    availabilityTopic.c_str(), 0, true, "offline");
  } else {
    ok = mqtt.connect(clientId.c_str(), availabilityTopic.c_str(), 0, true, "offline");
  }


  if (!ok) {
    Serial.printf("[MQTT] Failed, rc=%d", mqtt.state());
    return false;
  }
  Serial.println("[MQTT] Connected");
  mqtt.setBufferSize(1536);


  // topics
  mqtt.subscribe(updateAnnounceTopic.c_str());
  // also listen for broadcast announcements published to a common topic
  mqtt.subscribe("home/meteo/broadcast/update/announce");
  mqtt.subscribe(updateCmdTopic.c_str());

  publishAvailability("online");
  publishDiscovery();
  return true;
}
void startHttpServerIfNeeded() {
  if (httpStarted) return;
  wifi_mode_t m = WiFi.getMode();
  if (m == WIFI_AP || (m == WIFI_STA && WiFi.status() == WL_CONNECTED)) {
    delay(50); // malá rezerva po LWIP init
    server.begin();
    httpStarted = true;
    Serial.println("[HTTP] Server started");
  }
}

// ================== WEB UI ==================
String htmlWifi() {
String fallback = R"HTML(
<!doctype html><html><head><meta name=viewport content="width=device-width, initial-scale=1"><title>WiFi & Config</title>
<style>body{font-family:system-ui,-apple-system,Segoe UI,Roboto,Arial,sans-serif;max-width:800px;margin:20px auto;padding:0 12px}
.card{padding:16px;border:1px solid #ddd;border-radius:12px;box-shadow:0 2px 8px rgba(0,0,0,.06);margin-bottom:16px}
.grid{display:grid;grid-template-columns:1fr 1fr;gap:12px}
label{font-weight:600} input,select{width:100%;padding:8px;border:1px solid #ccc;border-radius:8px}
button{padding:10px 14px;border:0;border-radius:10px;background:#007aff;color:#fff;font-weight:600;cursor:pointer}
.topnav{display:flex;gap:8px;margin:10px 0 14px}
.btn{display:inline-block;padding:8px 10px;border:1px solid #007aff;border-radius:8px;color:#007aff;text-decoration:none;font-weight:600}
small{color:#666}
</style></head><body>
<h1>Wi‑Fi & Konfigurácia</h1>
<div class="topnav"><a class="btn" href="/">Home</a><a class="btn" href="/update">Update</a></div>
<form method="POST" action="/api/config/save">
<div class=card>
<h3>Wi‑Fi</h3>
<div class=grid>
<div><label>SSID</label><input name="wifi_ssid" value="%wifi_ssid%"></div>
<div><label>Heslo</label><input name="wifi_pass" value="%wifi_pass%" type="password"></div>
</div>
</div>
<div class=card>
<h3>IP adresa</h3>
<div><label><input type=checkbox name="ip_static" %ip_static_checked%> Použiť statickú IP</label></div>
<div class=grid>
<div><label>IP</label><input name="ip" value="%ip%"></div>
<div><label>Maska</label><input name="sub" value="%sub%"></div>
<div><label>Brána</label><input name="gw" value="%gw%"></div>
<div><label>DNS</label><input name="dns" value="%dns%"></div>
</div>
<small>Ak je zaškrtnuté, zariadenie sa pokúsi nastaviť statickú IP po reštarte.</small>
</div>
<div class=card>
<h3>MQTT</h3>
<div><label><input type=checkbox name="mqtt_enabled" %mqtt_enabled_checked%> Povoliť MQTT komunikáciu</label></div>
<div class=grid>
<div><label>Host</label><input name="mqtt_host" value="%mqtt_host%"></div>
<div><label>Port</label><input name="mqtt_port" value="%mqtt_port%" type="number"></div>
<div><label>Užívateľ</label><input name="mqtt_user" value="%mqtt_user%"></div>
<div><label>Heslo</label><input name="mqtt_pass" value="%mqtt_pass%" type="password"></div>
</div>
</div>
<div class=card>
<h3>Hardware</h3>
<div class=grid>
  <div>
    <label>Senzor</label>
    <select name="sensor_type">
      <option value="0" %sel_bmp%>BMP280</option>
      <option value="1" %sel_bme%>BME680</option>
      <option value="2" %sel_dht%>DHT11</option>
      <option value="3" %sel_bme280%>BME280</option>
    </select>
  </div>
  <div>
    <label>I2C adresa (BMP)</label>
    <input name="bmp_addr" value="%bmp_addr%">
  </div>
  <div>
    <label>I2C adresa (BME680/BME280)</label>
    <input name="bme_addr" value="%bme_addr%">
  </div>
  <div>
    <label><input type=checkbox name="has_display" %has_display_checked%> TFT display pripojený</label>
  </div>
  <div>
    <label><input type=checkbox name="auto_update" %auto_update_checked%> Auto update po announce</label>
  </div>
</div>
<small>Vyber iba jeden typ senzora. Adresy dávaj v tvare 0x76 / 0x77.</small>
</div>
<div class=card>
<h3>Identita</h3>
<div class=grid>
<div><label>meteo_id</label><input name="meteo_id" value="%meteo_id%"></div>
<div><label>suggested_area</label><input name="suggested_area" value="%suggested_area%"></div>
</div>
</div>
<button type=submit>Uložiť & Reštart</button>
</form>
<p><small>Po uložení sa zariadenie reštartuje a skúsi sa pripojiť podľa novej konfigurácie.</small></p>
</body></html>
)HTML";
String h = readFileOrFallback("/www/wifi.html", fallback);
h.replace("%wifi_ssid%", cfg.wifi_ssid);
h.replace("%wifi_pass%", cfg.wifi_pass);
h.replace("%ip%", cfg.ip);
h.replace("%gw%", cfg.gw);
h.replace("%sub%", cfg.sub);
h.replace("%dns%", cfg.dns);
h.replace("%mqtt_host%", cfg.mqtt_host);
h.replace("%mqtt_port%", String((uint32_t)cfg.mqtt_port));
h.replace("%mqtt_user%", cfg.mqtt_user);
h.replace("%mqtt_pass%", cfg.mqtt_pass);
h.replace("%mqtt_enabled_checked%", cfg.mqtt_enabled ? "checked" : "");
h.replace("%meteo_id%", cfg.meteo_id);
h.replace("%suggested_area%", cfg.suggested_area);
h.replace("%ip_static_checked%", cfg.ip_static ? "checked" : "");
h.replace("%sel_bmp%", cfg.sensor_type == 0 ? "selected" : "");
h.replace("%sel_bme%", cfg.sensor_type == 1 ? "selected" : "");
h.replace("%sel_dht%", cfg.sensor_type == 2 ? "selected" : "");
h.replace("%sel_bme280%", cfg.sensor_type == 3 ? "selected" : "");

h.replace("%has_display_checked%", cfg.has_display ? "checked" : "");

h.replace("%bmp_addr%", "0x" + String(cfg.i2c_addr_bmp, HEX));
h.replace("%bme_addr%", "0x" + String(cfg.i2c_addr_bme, HEX));

h.replace("%auto_update_checked%", cfg.auto_update ? "checked" : "");
return h;
}


void handleWifiPage(AsyncWebServerRequest *request) { request->send(200, "text/html; charset=utf-8", htmlWifi()); }

void handleApiI2cScan(AsyncWebServerRequest *request) {
  String json = "{\"devices\":[";
  bool first = true;

  for (uint8_t addr = 0x03; addr <= 0x77; addr++) {
    Wire.beginTransmission(addr);
    uint8_t err = Wire.endTransmission();
    if (err != 0) continue;

    if (!first) json += ",";
    first = false;

    String type = "unknown";
    if (addr >= 0x50 && addr <= 0x57) type = "AT24C256";
    else if (addr == 0x76 || addr == 0x77) type = "BMP/BME";

    char addrHex[6];
    snprintf(addrHex, sizeof(addrHex), "0x%02X", addr);

    json += "{\"addr\":\"";
    json += addrHex;
    json += "\",\"type\":\"";
    json += type;
    json += "\"}";
  }

  json += "],\"count\":";
  int count = first ? 0 : 1;
  if (!first) {
    count = 0;
    for (uint8_t addr = 0x03; addr <= 0x77; addr++) {
      Wire.beginTransmission(addr);
      if (Wire.endTransmission() == 0) count++;
    }
  }
  json += String(count);
  json += "}";

  request->send(200, "application/json; charset=utf-8", json);
}


void handleConfigSave(AsyncWebServerRequest *request) {
  auto getPost = [&](const char* name, const String& def="") -> String {
    if (request->hasParam(name, true)) return request->getParam(name, true)->value();
    return def;
  };

  cfg.wifi_ssid = getPost("wifi_ssid", cfg.wifi_ssid);
  cfg.wifi_pass = getPost("wifi_pass", cfg.wifi_pass);

  cfg.ip_static = request->hasParam("ip_static", true);
  cfg.ip  = getPost("ip", cfg.ip);
  cfg.sub = getPost("sub", cfg.sub);
  cfg.gw  = getPost("gw", cfg.gw);
  cfg.dns = getPost("dns", cfg.dns);

  cfg.mqtt_host = getPost("mqtt_host", cfg.mqtt_host);
  cfg.mqtt_port = (uint32_t)getPost("mqtt_port", String(cfg.mqtt_port)).toInt();
  cfg.mqtt_user = getPost("mqtt_user", cfg.mqtt_user);
  cfg.mqtt_pass = getPost("mqtt_pass", cfg.mqtt_pass);
  cfg.mqtt_enabled = request->hasParam("mqtt_enabled", true);

  cfg.meteo_id = getPost("meteo_id", cfg.meteo_id);
  cfg.suggested_area = getPost("suggested_area", cfg.suggested_area);

  // NEW
  cfg.sensor_type = (uint8_t)getPost("sensor_type", String(cfg.sensor_type)).toInt();
  cfg.has_display = request->hasParam("has_display", true);

  // adresy 0x76 / 0x77
  String bmpa = getPost("bmp_addr", "0x76");
  String bmea = getPost("bme_addr", "0x77");
  cfg.i2c_addr_bmp = (uint8_t)strtol(bmpa.c_str(), nullptr, 0);
  cfg.i2c_addr_bme = (uint8_t)strtol(bmea.c_str(), nullptr, 0);

  cfg.auto_update = request->hasParam("auto_update", true);

  saveConfig();
  request->send(200, "text/html; charset=utf-8", "<html><body>Saved. Rebooting...</body></html>");
  delay(300);
  ESP.restart();
}

void handleRoot(AsyncWebServerRequest *request) {
Serial.println("----- New HTTP request -----");

  // metóda
  // if (server.method() == HTTP_GET) {
  //   Serial.println("Method: GET");
  // } else if (server.method() == HTTP_POST) {
  //   Serial.println("Method: POST");
  // } else {
  //   Serial.print("Method code: ");
  //   Serial.println((int)server.method());
  // }

  // URL
  // Serial.print("URI: ");
  // Serial.println(server.uri());

  // parametre (GET query aj POST form)
  // int args = server.args();
  // Serial.print("Args count: ");
  // Serial.println(args);
  // for (int i = 0; i < args; i++) {
  //   Serial.print("  ");
  //   Serial.print(server.argName(i));
  //   Serial.print(" = ");
  //   Serial.println(server.arg(i));
  // }

String fallback = R"HTML(
<!doctype html><html><head>
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>ESP32 Meteo</title>
<style>
body{font-family:system-ui,-apple-system,Segoe UI,Roboto,Ubuntu,Arial,sans-serif;max-width:600px;margin:20px auto;padding:0 12px}
.card{padding:16px;border:1px solid #ddd;border-radius:12px;box-shadow:0 2px 8px rgba(0,0,0,.06)}
.grid{display:grid;grid-template-columns:1fr 1fr;gap:12px}
h1{font-size:20px}
.val{font-size:40px;margin:8px 0}
small{color:#666}.toolbar{display:flex;gap:8px;margin:12px 0}
.btn{display:inline-block;padding:10px 12px;border:1px solid #007aff;border-radius:10px;text-decoration:none;color:#007aff;font-weight:600}
</style>
</head><body>
<h1>%UPDATE_ALERT%Meteo/<span id="id">%METEO_ID%</span></h1>
<div class="toolbar">
  <a class="btn" href="/wifi">Settings</a>
  <a class="btn" href="/update">Update</a>
</div>
<div class="card">
<div class="grid">
<div><div>Temperature</div><div id="t" class="val">--.- °C</div></div>
<div><div>Humidity</div><div id="h" class="val">-- %</div></div></div>
<div class="grid">
<div><div>Pressure</div><div id="p" class="val">----.- hPa</div></div>
<div><div>IAQ</div><div id="iaq" class="val">--</div></div>
</div>
</div>
<script>
async function tick(){
  try{
    const r = await fetch('/api/state');
    const s = await r.json();
    const fmt = (v,d)=> (v===null || Number.isNaN(v)) ? '--' : Number(v).toFixed(d);
    document.getElementById('t').textContent = fmt(s.temperature,1) + ' °C';
    document.getElementById('h').textContent = fmt(s.humidity,0) + ' %';
    document.getElementById('p').textContent = fmt(s.pressure,2) + ' hPa';
    document.getElementById('iaq').textContent = (s.iaq===null ? '--' : Number(s.iaq).toFixed(0));
  }catch(e){}
}
tick();
setInterval(tick, 3000);
</script>
</body></html>
" )HTML";
String html = readFileOrFallback("/www/index.html", fallback);
html.replace("%METEO_ID%", cfg.meteo_id);
html.replace("%UPDATE_ALERT%", updateAvailable ? "<span style='color:#ffb000;margin-right:6px;' title='Update available'>⚠</span>" : "");
request->send(200, "text/html; charset=utf-8", html);
}

void handleApiState(AsyncWebServerRequest *request) {
  String json = "{";
  bool bsecAvailable = (cfg.sensor_type == 1 && bmeOk);
  
  json += "\"sensor\":\"" + sensorName + "\",";
  json += "\"has_display\":"; json += (cfg.has_display ? "true" : "false"); json += ",";

  json += "\"temperature\":"; json += (isnan(currentTemp)?"null":String(currentTemp,2)); json += ",";
  json += "\"humidity\":"; json += (isnan(currentHum)? "null":String(currentHum,0)); json += ",";
  json += "\"pressure\":";    json += (isnan(currentPres)?"null":String(currentPres,2)); json += ",";
  json += "\"gas\":";         json += (isnan(currentGas) ?"null":String(currentGas,0));  json += ",";

  // --- BSEC ---
  json += "\"iaq\":";     json += (bsecAvailable && !isnan(bsecIaq) ? String(bsecIaq,0) : "null"); json += ",";
  json += "\"eco2\":";    json += (bsecAvailable && !isnan(bsecEco2) ? String(bsecEco2,0) : "null"); json += ",";
  json += "\"bvoc\":";    json += (bsecAvailable && !isnan(bsecBvoc) ? String(bsecBvoc,2) : "null"); json += ",";
  json += "\"iaq_acc\":"; json += (bsecAvailable ? String(bsecAcc) : "null");
  
  json += "}";

  request->send(200, "application/json", json);
}

void handleApiHistory(AsyncWebServerRequest *request) {
  uint32_t periodSec = 3600;
  if (request->hasParam("period")) {
    long parsed = request->getParam("period")->value().toInt();
    if (parsed > 0) periodSec = (uint32_t)parsed;
  }

  if (periodSec > 86400UL) periodSec = 86400UL;

  uint32_t nowTs = getCurrentTime();
  uint32_t startTs = (nowTs > periodSec) ? (nowTs - periodSec) : 0;
  const uint32_t baseSamplingSec = max(1UL, readIntervalMs / 1000UL);

  auto targetIntervalForAge = [](uint32_t ageSec) -> uint32_t {
    if (ageSec <= 3600UL) return 5UL;
    if (ageSec <= 3UL * 3600UL) return 30UL;
    if (ageSec <= 6UL * 3600UL) return 60UL;
    if (ageSec <= 12UL * 3600UL) return 300UL;
    return 600UL;
  };

  String json = "{\"period\":" + String(periodSec) + ",\"samples\":[";
  bool first = true;
  int outCount = 0;

  auto appendSample = [&](uint32_t ts, float pressure, float temperature, float humidity) {
    if (!first) json += ",";
    first = false;
    outCount++;

    json += "{\"ts\":" + String(ts) + ",\"pressure\":";
    if (isnan(pressure)) json += "null";
    else json += String(pressure, 2);

    json += ",\"temperature\":";
    if (isnan(temperature)) json += "null";
    else json += String(temperature, 2);

    json += ",\"humidity\":";
    if (isnan(humidity) || humidity < 0.0f || humidity > 100.0f) json += "null";
    else json += String(humidity, 1);

    json += "}";
  };

  bool bucketActive = false;
  uint32_t bucketStart = 0;
  uint32_t bucketInterval = 0;
  float sumPressure = 0.0f;
  float sumTemperature = 0.0f;
  float sumHumidity = 0.0f;
  uint16_t countPressure = 0;
  uint16_t countTemperature = 0;
  uint16_t countHumidity = 0;

  auto flushBucket = [&]() {
    if (!bucketActive) return;

    float avgPressure = countPressure ? (sumPressure / (float)countPressure) : NAN;
    float avgTemperature = countTemperature ? (sumTemperature / (float)countTemperature) : NAN;
    float avgHumidity = countHumidity ? (sumHumidity / (float)countHumidity) : NAN;
    uint32_t bucketTs = bucketStart + (bucketInterval / 2UL);
    if (bucketTs < startTs) bucketTs = startTs;
    if (bucketTs > nowTs) bucketTs = nowTs;

    appendSample(bucketTs, avgPressure, avgTemperature, avgHumidity);
    bucketActive = false;
    sumPressure = 0.0f;
    sumTemperature = 0.0f;
    sumHumidity = 0.0f;
    countPressure = 0;
    countTemperature = 0;
    countHumidity = 0;
  };

  int sampleCount = sampleBuffer.getCount();
  for (int i = 0; i < sampleCount; i++) {
    PressureSample s;
    if (!sampleBuffer.getSample(i, s)) continue;
    if (s.timestamp < startTs || s.timestamp > nowTs) continue;
    uint32_t ageSec = nowTs - s.timestamp;
    if (ageSec > 86400UL) continue;

    uint32_t targetInterval = targetIntervalForAge(ageSec);
    bool aggregateThis = baseSamplingSec <= targetInterval;

    if (!aggregateThis) {
      flushBucket();
      appendSample(s.timestamp, s.pressure, s.temperature, s.humidity);
      continue;
    }

    uint32_t currentBucketStart = (s.timestamp / targetInterval) * targetInterval;

    if (!bucketActive || currentBucketStart != bucketStart || targetInterval != bucketInterval) {
      flushBucket();
      bucketActive = true;
      bucketStart = currentBucketStart;
      bucketInterval = targetInterval;
    }

    if (!isnan(s.pressure)) {
      sumPressure += s.pressure;
      countPressure++;
    }
    if (!isnan(s.temperature)) {
      sumTemperature += s.temperature;
      countTemperature++;
    }
    if (!isnan(s.humidity) && s.humidity >= 0.0f && s.humidity <= 100.0f) {
      sumHumidity += s.humidity;
      countHumidity++;
    }
  }

  flushBucket();

  json += "],\"count\":" + String(outCount) + "}";

  request->send(200, "application/json; charset=utf-8", json);
}

// Serve the update page
void handleUpdatePage(AsyncWebServerRequest *request) {
  String fallback = R"HTML(<html><body><h1>Update</h1><p>Use /api/update/check and /api/update/start</p></body></html>)HTML";
  String html = readFileOrFallback("/www/update.html", fallback);
  html.replace("%UPDATE_AVAILABLE%", updateAvailable ? "true" : "false");
  html.replace("%UPDATE_VERSION%", updateVersion);
  html.replace("%FW_URL%", fwUpdateUrl);
  html.replace("%FS_URL%", fsUpdateUrl);
  html.replace("%FW_VERSION%", FW_VERSION);
  html.replace("%FS_VERSION%", fsVersion);

  request->send(200, "text/html; charset=utf-8", html);
}

// API: check (dummy here, mostly reacts to announcements via MQTT)
void handleApiUpdateCheck(AsyncWebServerRequest *request) {
    String json = "{";
    json += "\"available\":"; json += (updateAvailable ? "true" : "false"); json += ",";
    json += "\"version\":\"" + updateVersion + "\",";
    json += "\"fw_url\":\"" + fwUpdateUrl + "\",";
    json += "\"fs_url\":\"" + fsUpdateUrl + "\",";
    json += "\"fw_version\":\"" + FW_VERSION + "\"";  // <- pridáme
    json += ",\"fs_version\":\"" + fsVersion + "\"";
    json += "}";
    
    request->send(200, "application/json", json);
}

// API: start update now
void handleApiUpdateStart(AsyncWebServerRequest *request) {
    if (!updateAvailable) {
        String msg = String("{\"ok\":false,\"msg\":\"no_update\",") +
                     "\"fwUpdateUrl\":\"" + fwUpdateUrl + "\"," +
                     "\"fsUpdateUrl\":\"" + fsUpdateUrl + "\"}";
        request->send(200, "application/json", msg);
        return;
    }

    // Hneď posielame odpoveď
    request->send(200, "application/json", "{\"ok\":true,\"msg\":\"starting update\"}");

    if (updating) return;
    updating = true;

    // Spustíme OTA task na samostatnom vlákne
    xTaskCreate([](void*){
        // --- FW update ---
        if (semverCompare(updateVersion, FW_VERSION) > 0) {
            Serial.printf("[UPDATE] Starting FW update from %s\n", fwUpdateUrl.c_str());

            HTTPClient http;
            if (!http.begin(fwUpdateUrl)) {
                Serial.println("[UPDATE] HTTPClient.begin() failed");
                updating = false;
                vTaskDelete(NULL);
                return;
            }

            int code = http.GET();
            if (code != HTTP_CODE_OK) {
                Serial.printf("[UPDATE] FW HTTP GET failed: %d\n", code);
                http.end();
                updating = false;
                vTaskDelete(NULL);
                return;
            }

            int len = http.getSize();
            if (!Update.begin(len)) {
                Serial.println("[UPDATE] Not enough space for FW");
                http.end();
                updating = false;
                vTaskDelete(NULL);
                return;
            }

            WiFiClient *stream = http.getStreamPtr();
            size_t written = Update.writeStream(*stream);
            if (written != (size_t)len) {
                Serial.printf("[UPDATE] Written %u/%d bytes\n", (unsigned)written, len);
                Update.end();
                http.end();
                updating = false;
                vTaskDelete(NULL);
                return;
            }

            if (!Update.end(true)) {
                Serial.printf("[UPDATE] FW Update failed: %d\n", Update.getError());
                http.end();
                updating = false;
                vTaskDelete(NULL);
                return;
            }

            http.end();
            Serial.println("[UPDATE] FW Update successful, rebooting...");
            delay(500);
            ESP.restart();
        }

        // --- FS update ---
        if (semverCompare(updateVersion, fsVersion) > 0) {
            Serial.printf("[UPDATE] Starting FS update from %s\n", fsUpdateUrl.c_str());

            HTTPClient http;
            if (!http.begin(fsUpdateUrl)) {
                Serial.println("[UPDATE] HTTPClient.begin() failed");
                updating = false;
                vTaskDelete(NULL);
                return;
            }

            int code = http.GET();
            if (code != HTTP_CODE_OK) {
                Serial.printf("[UPDATE] FS HTTP GET failed: %d\n", code);
                http.end();
                updating = false;
                vTaskDelete(NULL);
                return;
            }

            int len = http.getSize();
            if (!Update.begin(len, U_SPIFFS)) {
                Serial.println("[UPDATE] Not enough space for FS");
                http.end();
                updating = false;
                vTaskDelete(NULL);
                return;
            }

            WiFiClient *stream = http.getStreamPtr();
            size_t written = Update.writeStream(*stream);
            if (written != (size_t)len) {
                Serial.printf("[UPDATE] Written %u/%d bytes\n", (unsigned)written, len);
                Update.end();
                http.end();
                updating = false;
                vTaskDelete(NULL);
                return;
            }

            if (!Update.end(true)) {
                Serial.printf("[UPDATE] FS Update failed: %d\n", Update.getError());
                http.end();
                updating = false;
                vTaskDelete(NULL);
                return;
            }

            http.end();
            Serial.println("[UPDATE] FS Update successful, rebooting...");
            delay(500);
            ESP.restart();
        }

        updating = false;
        vTaskDelete(NULL);
    }, "otaTask", 8192, NULL, 1, NULL);
}



uint8_t readReg(uint8_t addr, uint8_t reg) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return 0xFF;
  Wire.requestFrom((int)addr, 1);
  if (Wire.available()) return Wire.read();
  return 0xFF;
}

bool detectBmpOrBme280(uint8_t &detectedType, uint8_t &detectedAddr) {
  const uint8_t candidates[] = {0x76, 0x77};

  for (uint8_t addr : candidates) {
    const uint8_t chipId = readReg(addr, 0xD0);

    if (chipId == 0x60) {
      detectedType = 3; // BME280
      detectedAddr = addr;
      return true;
    }

    if (chipId == 0x58) {
      detectedType = 0; // BMP280
      detectedAddr = addr;
      return true;
    }
  }

  return false;
}

void autoDetectAndApplySensorConfig() {
  if (cfg.sensor_type != 0 && cfg.sensor_type != 3) {
    Serial.println("[SENSOR] autodetect skipped (not BMP/BME280 mode)");
    return;
  }

  uint8_t detectedType = cfg.sensor_type;
  uint8_t detectedAddr = 0;

  if (!detectBmpOrBme280(detectedType, detectedAddr)) {
    Serial.println("[SENSOR] autodetect: BMP/BME280 not found on 0x76/0x77");
    return;
  }

  bool changed = false;

  if (cfg.sensor_type != detectedType) {
    cfg.sensor_type = detectedType;
    changed = true;
  }

  if (detectedType == 0 && cfg.i2c_addr_bmp != detectedAddr) {
    cfg.i2c_addr_bmp = detectedAddr;
    changed = true;
  }

  if (detectedType == 3 && cfg.i2c_addr_bme != detectedAddr) {
    cfg.i2c_addr_bme = detectedAddr;
    changed = true;
  }

  Serial.printf(
    "[SENSOR] autodetect: %s on 0x%02X%s\n",
    detectedType == 3 ? "BME280" : "BMP280",
    detectedAddr,
    changed ? " (config updated)" : ""
  );

  if (changed) saveConfig();
}

void initDisplayIfNeeded() {
  displayOk = false;

  if (!cfg.has_display) {
    logWithTime("[TFT] disabled in config");
    return;
  }

  char tftPins[96];
  snprintf(tftPins, sizeof(tftPins), "[TFT] init SPI CS=%d DC=%d RST=%d SCK=18 MOSI=23 MISO=19", TFT_CS, TFT_DC, TFT_RST);
  logWithTime(String(tftPins));

  //tft.begin(115200);
  tft.init(240,320); //zdy portrait rozzmer. set rotation prehodi
  delay(50);
  
  tft.setRotation(1); // landscape
  tft.invertDisplay(false); // invert colors (match ST7735)
  tft.setTextWrap(false);
  char tftInfo[96];
  snprintf(tftInfo, sizeof(tftInfo), "[TFT] rotation=%d size=%dx%d", 1, tft.width(), tft.height());
  logWithTime(String(tftInfo));
  logWithTime("[TFT] self-test RGB start");

  tft.fillScreen(ST77XX_BLACK);

  const char* bootText = "METEO";
  int16_t tx, ty;
  uint16_t tw, th;
  tft.setTextColor(ST77XX_WHITE);
  tft.setTextSize(4);
  tft.getTextBounds(bootText, 0, 0, &tx, &ty, &tw, &th);
  tft.setCursor((tft.width() - tw) / 2, (tft.height() - th) / 2);
  tft.print(bootText);
  delay(1000);

  displayOk = true;
  display_update = true;
  logWithTime("[TFT] self-test RGB done");
  logWithTime("[TFT] init OK (content drawn, SPI=10MHz)");
}

void checkBsecStatus() {
  if (iaqSensor.bsecStatus < BSEC_OK) {
    Serial.printf("[BSEC] ERROR status=%d\n", iaqSensor.bsecStatus);
  } else if (iaqSensor.bsecStatus > BSEC_OK) {
    Serial.printf("[BSEC] WARNING status=%d\n", iaqSensor.bsecStatus);
  }

  if (iaqSensor.bme68xStatus < BME68X_OK) {
    Serial.printf("[BME680] ERROR status=%d\n", iaqSensor.bme68xStatus);
  } else if (iaqSensor.bme68xStatus > BME68X_OK) {
    Serial.printf("[BME680] WARNING status=%d\n", iaqSensor.bme68xStatus);
  }
}

void initSelectedSensor() {
  bmpOk = false;
  bme280Ok = false;
  bmeOk = false;

  if (cfg.sensor_type == 0) {
    sensorName = "bmp280";
    bmpOk = bmp.begin(cfg.i2c_addr_bmp);
    Serial.printf("[BMP280] begin(0x%02X) => %s\n", cfg.i2c_addr_bmp, bmpOk ? "OK" : "FAIL");
    if (bmpOk) {
      bmp.setSampling(
        Adafruit_BMP280::MODE_NORMAL,
        Adafruit_BMP280::SAMPLING_X2,
        Adafruit_BMP280::SAMPLING_X16,
        Adafruit_BMP280::FILTER_X16,
        Adafruit_BMP280::STANDBY_MS_125
      );
    }
  } else if (cfg.sensor_type == 1) {
      sensorName = "bme680_bsec";

      iaqSensor.begin(cfg.i2c_addr_bme, Wire);
      checkBsecStatus();

      // čo chceme z BSEC dostať
      bsec_virtual_sensor_t sensorList[] = {
        BSEC_OUTPUT_IAQ,
        BSEC_OUTPUT_CO2_EQUIVALENT,
        BSEC_OUTPUT_BREATH_VOC_EQUIVALENT,
        BSEC_OUTPUT_SENSOR_HEAT_COMPENSATED_TEMPERATURE,
        BSEC_OUTPUT_SENSOR_HEAT_COMPENSATED_HUMIDITY,
        BSEC_OUTPUT_RAW_PRESSURE
      };

      // LP = rýchlejšie (ULP je veľmi pomalé)
      iaqSensor.updateSubscription(sensorList, sizeof(sensorList) / sizeof(sensorList[0]), BSEC_SAMPLE_RATE_LP);
      checkBsecStatus();

      bmeOk = (iaqSensor.bsecStatus >= BSEC_OK && iaqSensor.bme68xStatus >= BME68X_OK);
      Serial.printf("[BME68X+BSEC] init => %s\n", bmeOk ? "OK" : "FAIL");
  } else if (cfg.sensor_type == 3) {
      sensorName = "bme280";
      bme280Ok = bme280.begin(cfg.i2c_addr_bme, &Wire);
      Serial.printf("[BME280] begin(0x%02X) => %s\n", cfg.i2c_addr_bme, bme280Ok ? "OK" : "FAIL");
      if (bme280Ok) {
        bme280.setSampling(
          Adafruit_BME280::MODE_NORMAL,
          Adafruit_BME280::SAMPLING_X2,
          Adafruit_BME280::SAMPLING_X16,
          Adafruit_BME280::SAMPLING_X1,
          Adafruit_BME280::FILTER_X16,
          Adafruit_BME280::STANDBY_MS_125
        );
      }
  } else {
    sensorName = "dht11";
    Serial.println("[DHT11] selected");
  }
}

int maxIndexForMenuState() {
  switch (menuState) {
    case MENU_MAIN: return 1;
    case MENU_SELECT_DATE_TIME: return 1;
    case MENU_EDIT_DATE: return 3;
    case MENU_EDIT_TIME: return 3;
    case MENU_CONFIG: return 1;
    case MENU_SET_INTERVAL_TLAK: return 1;
    case MENU_SET_DELTA: return 1;
    default: return 4;
  }
}

void drawItem(int index, const String &label) {
  if (!displayOk) return;
  if (index == selectedIndex) {
    tft.setTextColor(BLACK, WHITE);
  } else {
    tft.setTextColor(WHITE, BLACK);
  }
  tft.setCursor(10, 30 + index * 30);
  tft.print(label);
}

void drawMenu() {
  if (!displayOk) return;

  tft.fillScreen(BLACK);
  tft.setTextSize(2);
  tft.setTextColor(WHITE);

  switch (menuState) {
    case MENU_MAIN:
      drawItem(0, "Nastavit cas/datum");
      drawItem(1, "Konfiguracia");
      break;
    case MENU_SELECT_DATE_TIME:
      drawItem(0, "Datum");
      drawItem(1, "Cas");
      break;
    case MENU_EDIT_DATE:
      drawItem(0, "Den: " + String(editTime.date));
      drawItem(1, "Mes: " + String(editTime.mon));
      drawItem(2, "Rok: " + String(editTime.yr));
      drawItem(3, "Ulozit");
      break;
    case MENU_EDIT_TIME:
      drawItem(0, "Hod: " + String(editTime.hr));
      drawItem(1, "Min: " + String(editTime.min));
      drawItem(2, "Sek: " + String(editTime.sec));
      drawItem(3, "Ulozit");
      break;
    case MENU_CONFIG:
      drawItem(0, "Frekvencia merania");
      drawItem(1, "Delta");
      break;
    case MENU_SET_INTERVAL_TLAK:
      drawItem(0, String(tlakIntervalSec) + " s");
      drawItem(1, "Ulozit");
      break;
    case MENU_SET_DELTA:
      drawItem(0, String((float)pressure_delta_x100 / 100.0f, 2) + " hPa");
      drawItem(1, "Ulozit");
      break;
    default:
      break;
  }
}

void drawIdleScreen() {
  menuState = MENU_IDLE;
  selectedIndex = 0;
  display_update = true;
  drawDisplay();
}

uint8_t vypocitajDOW(uint16_t year, uint8_t month, uint8_t day) {
  if (month < 3) {
    month += 12;
    year -= 1;
  }
  uint16_t K = year % 100;
  uint16_t J = year / 100;
  uint8_t h = (day + 13 * (month + 1) / 5 + K + K / 4 + J / 4 + 5 * J) % 7;
  return (h + 6) % 7;
}

void updateDateField() {
  switch (selectedIndex) {
    case 0:
      editTime.date++;
      if (editTime.date > 31) editTime.date = 1;
      break;
    case 1:
      editTime.mon++;
      if (editTime.mon > 12) editTime.mon = 1;
      break;
    case 2:
      editTime.yr++;
      if (editTime.yr > 2035) editTime.yr = 2026;
      break;
    case 3: {
      Time t = rtc.time();
      t.date = editTime.date;
      t.mon = editTime.mon;
      t.yr = editTime.yr;
      uint8_t dow = vypocitajDOW(editTime.yr, editTime.mon, editTime.date); // 0..6
      t.day = static_cast<Time::Day>(dow + 1); // 1..7
      rtc.time(t);
      drawIdleScreen();
      return;
    }
  }
  drawMenu();
}

void updateTimeField() {
  switch (selectedIndex) {
    case 0:
      editTime.hr++;
      if (editTime.hr > 23) editTime.hr = 0;
      break;
    case 1:
      editTime.min++;
      if (editTime.min > 59) editTime.min = 0;
      break;
    case 2:
      editTime.sec = 0;
      break;
    case 3:
      {
        Time t = rtc.time();
        t.hr = editTime.hr;
        t.min = editTime.min;
        t.sec = editTime.sec;
        rtc.time(t);
      }
      drawIdleScreen();
      return;
  }
  drawMenu();
}

void processButtonPress() {
  switch (menuState) {
    case MENU_IDLE:
      menuState = MENU_MAIN;
      selectedIndex = 0;
      drawMenu();
      break;
    case MENU_MAIN:
      if (selectedIndex == 0) {
        editTime = rtc.time();
        menuState = MENU_SELECT_DATE_TIME;
      } else {
        menuState = MENU_CONFIG;
      }
      selectedIndex = 0;
      drawMenu();
      break;
    case MENU_SELECT_DATE_TIME:
      menuState = (selectedIndex == 0) ? MENU_EDIT_DATE : MENU_EDIT_TIME;
      selectedIndex = 0;
      drawMenu();
      break;
    case MENU_EDIT_DATE:
      updateDateField();
      break;
    case MENU_EDIT_TIME:
      updateTimeField();
      break;
    case MENU_CONFIG:
      menuState = (selectedIndex == 0) ? MENU_SET_INTERVAL_TLAK : MENU_SET_DELTA;
      selectedIndex = 0;
      drawMenu();
      break;
    case MENU_SET_INTERVAL_TLAK:
      if (selectedIndex == 0) {
        tlakIntervalSec += 5;
        if (tlakIntervalSec > 120) tlakIntervalSec = 5;
      } else {
        readIntervalMs = (unsigned long)tlakIntervalSec * 1000UL;
        saveConfig();
        menuState = MENU_CONFIG;
        selectedIndex = 0;
      }
      drawMenu();
      break;
    case MENU_SET_DELTA:
      if (selectedIndex == 0) {
        pressure_delta_x100++;
        if (pressure_delta_x100 > 200) pressure_delta_x100 = 1;
      } else {
        saveConfig();
        menuState = MENU_CONFIG;
        selectedIndex = 0;
      }
      drawMenu();
      break;
    default:
      drawIdleScreen();
      break;
  }
}

void handleEncoder() {
  int delta = 0;
  uint8_t a = (digitalRead(encoderA) == HIGH) ? 1 : 0;
  uint8_t b = (digitalRead(encoderB) == HIGH) ? 1 : 0;
  uint8_t ab = (a << 1) | b;
  if (ab == lastEncoderAB) return;

  uint8_t idx = (lastEncoderAB << 2) | ab;
  static const int8_t transitionTable[16] = {
    0, -1,  1,  0,
    1,  0,  0, -1,
   -1,  0,  0,  1,
    0,  1, -1,  0
  };

  int8_t step = transitionTable[idx];
  lastEncoderAB = ab;
  if (step == 0) return;

  encoderStepAccum += step;
  if (encoderStepAccum >= 4) {
    delta = 1;
    encoderStepAccum = 0;
  } else if (encoderStepAccum <= -4) {
    delta = -1;
    encoderStepAccum = 0;
  }

  if (delta == 0) return;
  delta *= encoderDirection;
  lastEncoderPos += delta;

  if (millis() - lastEncoderLogMs > 80 || labs(lastEncoderPos - lastLoggedEncoderPos) >= 2) {
    logWithTime(String("[ENC] pos=") + String(lastEncoderPos) + String(" delta=") + String(delta));
    lastEncoderLogMs = millis();
    lastLoggedEncoderPos = lastEncoderPos;
  }

  if (menuState == MENU_IDLE) {
    selectedIndex += delta;
    if (selectedIndex < 0) selectedIndex = 0;
    if (selectedIndex > 4) selectedIndex = 4;

    switch (selectedIndex) {
      case 0: display_period = 300; break;
      case 1: display_period = 3600; break;
      case 2: display_period = 10800; break;
      case 3: display_period = 21600; break;
      case 4: display_period = 86400; break;
    }
    display_update = true;
    logWithTime(String("[ENC] graph interval -> ") + graphPeriodLabel(display_period));
    drawDisplay();
    return;
  }

  selectedIndex += delta;
  int maxIndex = maxIndexForMenuState();
  if (selectedIndex < 0) selectedIndex = 0;
  if (selectedIndex > maxIndex) selectedIndex = maxIndex;
  drawMenu();
}

void handleButton() {
  int reading = digitalRead(encoderBtn);
  unsigned long now = millis();

  if (reading != lastButtonState) {
    lastButtonChangeMs = now;
    lastButtonState = reading;
  }

  if (now - lastButtonChangeMs < 30) return;
  if (reading == LOW) {
    logWithTime(String("[ENC] button pressed, menuState=") + String((int)menuState) + String(" selectedIndex=") + String(selectedIndex));
    processButtonPress();
    while (digitalRead(encoderBtn) == LOW) delay(5);
    logWithTime("[ENC] button released");
    lastButtonState = HIGH;
    lastButtonChangeMs = millis();
  }
}

void setup() {
  Serial.begin(115200);
  delay(100);
  logWithTime("Starting");
  
  if (!SPIFFS.begin(true)) {
    logWithTime("SPIFFS mount failed");
  } else {
    logWithTime("SPIFFS mounted");
    loadFsManifest();
    if (!fsCompatible()) {
      logWithTime("[UPDATE] FS incompatible with FW -> forcing FS update");
    }
  }

  // I2C + encoder
  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
  bool extStorageReady = sampleBuffer.begin(Wire, 0x50);
  sampleBuffer.loadFromStorage();
  logWithTime(String("[STORAGE] AT24C256 ") + (extStorageReady ? "ready" : "not found, RAM-only buffer"));
  pinMode(encoderA, INPUT_PULLUP);
  pinMode(encoderB, INPUT_PULLUP);
  pinMode(encoderBtn, INPUT_PULLUP);
  menuEncoder = nullptr;
  lastEncoderPos = 0;
  lastEncoderAB = ((digitalRead(encoderA) == HIGH) ? 2 : 0) | ((digitalRead(encoderB) == HIGH) ? 1 : 0);
  encoderStepAccum = 0;
  scanAt24c256();

  loadConfig();
  logWithTime("Config loaded");

  autoDetectAndApplySensorConfig();

  initDisplayIfNeeded();
  rtc.writeProtect(false);
  rtc.halt(false);
  Time now = rtc.time();
  if (now.yr < 2020 || now.yr > 2099) {
    Time t(2026, 1, 1, 0, 0, 0, Time::kThursday);
    rtc.time(t);
  }

  dht.begin();
  initSelectedSensor();

  baseTopic = "home/meteo/";
  String baseTopicMeteo = baseTopic +  cfg.meteo_id ;
  stateTopic = baseTopicMeteo + "/state";
  availabilityTopic = baseTopicMeteo + "/status";
  updateAnnounceTopic = baseTopic + "update/announce";
  updateCmdTopic = baseTopic + "update/cmd";

  logWithTime("Topics initialized");

  // Web routes
  server.on("/", HTTP_ANY, [](AsyncWebServerRequest *request){handleRoot(request);});
  Serial.println("/");
  server.on("/wifi", HTTP_GET, [](AsyncWebServerRequest *request){handleWifiPage(request);});
  Serial.println("/wifi");
  server.on("/settings", HTTP_GET, [](AsyncWebServerRequest *request){handleWifiPage(request);});
  Serial.println("/settings");
  server.on("/api/config/save", HTTP_POST, [](AsyncWebServerRequest *request){handleConfigSave(request);});
  Serial.println("/api/config/save");
  server.on("/api/i2cscan", HTTP_GET, [](AsyncWebServerRequest *request){handleApiI2cScan(request);});
  Serial.println("/api/i2cscan");
  server.on("/api/state", HTTP_GET, [](AsyncWebServerRequest *request){handleApiState(request);});
  Serial.println("/api/state");
  server.on("/api/history", HTTP_GET, [](AsyncWebServerRequest *request){handleApiHistory(request);});
  Serial.println("/api/history");
  server.on("/update", HTTP_GET, [](AsyncWebServerRequest *request){handleUpdatePage(request);});
  server.on("/api/update/check", HTTP_POST, [](AsyncWebServerRequest *request){handleApiUpdateCheck(request);});
  server.on("/api/update/start", HTTP_POST, [](AsyncWebServerRequest *request){handleApiUpdateStart(request);});

  //server.onNotFound(handleRoot);
  //Serial.println("handle not found");
  //server.begin();
  server.on("/x", HTTP_GET, [](AsyncWebServerRequest *request){
  String html = "<h1>Nastavenie</h1>";
  request->send(200, "text/html", html);
  });

  // Serve static files (templates, assets) from SPIFFS at /www
  server.serveStatic("/www", SPIFFS, "/www/");

  logWithTime("Server routes configured");

  ensureWifi();
  logWithTime("WiFi init done");
  initMirrorSockets();
  startHttpServerIfNeeded();
  logWithTime("HTTP server started");

  if (WiFi.getMode() == WIFI_STA && cfg.mqtt_enabled) ensureMqtt();

  initN2k();

  bootMs = millis();

  logWithTime("Setup done");

}


void loop() {
  ensureWifi();
  startHttpServerIfNeeded();
  handleMirrorTcp();
  handleEncoder();
  handleButton();
   
  unsigned long now = millis();
  handleN2k(now);
 if (cfg.mqtt_enabled && WiFi.getMode() == WIFI_STA) {
    ensureMqtt();
    mqtt.loop();
  } else if (mqtt.connected()) {
    mqtt.disconnect();
  }
    if (menuState == MENU_IDLE && now - lastClockRefreshMs >= 1000) {
      lastClockRefreshMs = now;
      display_update = true;
      drawDisplay();
    }

  //server.handleClient();

  if (cfg.sensor_type == 1 && bmeOk) {
    if (cfg.sensor_type == 1 && bmeOk && (now - lastBsecRunMs >= bsecRunIntervalMs)) {
      lastBsecRunMs = now;

      if (iaqSensor.run()) {
        // update globals immediately
        currentTemp = iaqSensor.temperature;
        currentHum  = iaqSensor.humidity;
        currentPres = iaqSensor.pressure / 100.0f;
        // gasResistance is valid only when > 0
        if (iaqSensor.gasResistance > 0.0f) currentGas = iaqSensor.gasResistance;
        else currentGas = NAN;
        // Always update BSEC outputs (even when accuracy is low). Caller/UI may choose how to show them.
        bsecAcc  = iaqSensor.iaqAccuracy;
        bsecIaq  = iaqSensor.iaq;
        bsecEco2 = iaqSensor.co2Equivalent;
        bsecBvoc = iaqSensor.breathVocEquivalent;
      }
    }
  }

  if (now - lastReadMs >= readIntervalMs) {
    lastReadMs = now;

    float t = NAN, h = NAN, p = NAN, g = NAN;

    if (cfg.sensor_type == 0) {
      // BMP280
      if (bmpOk) {
        t = bmp.readTemperature();
        p = bmp.readPressure() / 100.0f; // hPa
      }
      // humidity nie je
    } else if (cfg.sensor_type == 1) {
      // BME680+BSEC values are updated in the fast BSEC loop above
      t = currentTemp;
      h = currentHum;
      p = currentPres;
      g = currentGas;
    } else if (cfg.sensor_type == 3) {
      // BME280
      if (bme280Ok) {
        t = bme280.readTemperature();
        h = bme280.readHumidity();
        p = bme280.readPressure() / 100.0f; // hPa
      }
    } else {
      // DHT11
      t = currentTemp + (dht.readTemperature()-currentTemp)/10;  //only 10% of new temperature is used of DHT11. clean all spikes
      h = dht.readHumidity();          
      // pressure/gas nie je
    }

    if (!isnan(t)) currentTemp = t;
    if (!isnan(h)) currentHum = h;
    if (!isnan(p)) currentPres = p;
    if (!isnan(g)) currentGas = g;

    if (!isnan(currentPres) && !isnan(currentTemp)) {
      float pressureDelta = (float)pressure_delta_x100 / 100.0f;
      if (isnan(lastStoredPressure) || fabsf(currentPres - lastStoredPressure) >= pressureDelta) {
        sampleBuffer.addSample(currentPres, currentTemp, currentHum, getCurrentTime());
        lastStoredPressure = currentPres;
      }
    }

    display_update = true;
    drawDisplay();
  }


  if (cfg.mqtt_enabled && now - lastPublishMs >= publishIntervalMs && mqtt.connected()) {
    lastPublishMs = now;
    String payload = "{";
    payload += "\"sensor\":\"" + sensorName + "\",";
    payload += "\"temperature\":"; payload += (isnan(currentTemp)?"null":String(currentTemp,2)); payload += ",";
    payload += "\"humidity\":"; payload += (isnan(currentHum)? "null":String(currentHum,0)); payload += ",";
    payload += "\"pressure\":"; payload += (isnan(currentPres)? "null":String(currentPres,2)); payload += ",";
    payload += "\"gas\":";     payload += (isnan(currentGas)?"null":String(currentGas,0)); payload += ",";
    payload += "\"iaq\":";      payload += (isnan(bsecIaq) ?"null":String(bsecIaq,0)); payload += ",";
    payload += "\"eco2\":";     payload += (isnan(bsecEco2)?"null":String(bsecEco2,0)); payload += ",";
    payload += "\"bvoc\":";     payload += (isnan(bsecBvoc)?"null":String(bsecBvoc,2)); payload += ",";
    payload += "\"iaq_acc\":";  payload += String(bsecAcc); payload += ",";
    payload += "\"version\":"; payload += "\"" + FW_VERSION + "\""; payload += ",";
    payload += "\"update_available\":"; payload += (updateAvailable?"true":"false"); payload += ",";
    payload += "\"update_version\":\""; payload += updateVersion; payload += "\"";
    payload += "}";
    mqtt.publish(stateTopic.c_str(), payload.c_str(), true);
  }
}