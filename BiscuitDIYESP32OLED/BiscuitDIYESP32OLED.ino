// Makes an original ESP32 (D0WD, WROOM-32/32U) work with the Biscuit Manager
// app like a DIY Biscuit, for scanning and wardriving. 2.4 GHz WiFi and BLE.
// Listens only: attack and update commands are refused. MIT License.
//
// This is BiscuitDIYESP32 plus the screen of the ideaspark ESP32 OLED-0.96 V3.0.
// The screen runs in its own task; if it is missing, scanning works as usual.
// BOOT: tap = turn the picture, hold 1 second = screen off or on.
//
// Unofficial. Not made or endorsed by Biscuit Shop.
#include <Arduino.h>
#include <WiFi.h>
#include <esp_wifi.h>
#include <NimBLEDevice.h>
#include <Preferences.h>
#include <Wire.h>
#include <U8g2lib.h>
#include <atomic>
#include "BiscuitLink.h"
#include "ScreenView.h"

// What the app is told. These values are already accepted by the app in the
// open PURE-WARDRIVER firmware; without them it keeps reconnecting.
static const char* INFO_MAKER = "Biscuit Shop";
static const char* INFO_MODEL = "Biscuit DIY";
static const char* INFO_VERSION = "v1.17.0";

static const bool PASSIVE_SCAN = true;     // true = send no WiFi probe requests
static const uint32_t WIFI_DWELL_MS = 130;  // longer than one beacon interval
static const uint32_t BLE_SLICE_MS = 1500;
static const int LED_PIN = 2;
static const int SDA_PIN = 21, SCL_PIN = 22, BUTTON_PIN = 0;
static const uint8_t SCREEN_ADDR = 0x3C, BRIGHTNESS = 90;  // brightness 0-255

#define SVC_UUID "4fafc201-1fb5-459e-8fcc-c5c9c331914b"
#define CMD_UUID "beb5483e-36e1-4688-b7f5-ea07361b26a8"
#define RSP_UUID "beb5483e-36e1-4688-b7f5-ea07361b26a9"
#define STA_UUID "beb5483e-36e1-4688-b7f5-ea07361b26aa"
#define SET_UUID "beb5483e-36e1-4688-b7f5-ea07361b26ab"

// Bluetooth callbacks run in another task, so they only queue events.
enum EventType : uint8_t { EV_SUBSCRIBE, EV_DISCONNECT, EV_WRITE };
struct Event { EventType type; uint16_t len; char data[256]; };
static QueueHandle_t events;

static NimBLEServer* server;
static NimBLECharacteristic *rspChr, *staChr;
static volatile uint16_t conn = 0xFFFF;

struct EspPort : bl::Port {
  uint32_t now() override { return millis(); }
  size_t room() override {
    const uint16_t mtu = conn == 0xFFFF ? 23 : server->getPeerMTU(conn);
    return mtu > 23 ? mtu - 3 : 20;
  }
  bool notify(const uint8_t* d, size_t n) override { return conn != 0xFFFF && rspChr->notify(d, n, conn); }
  void log(const char* s) override { Serial.printf("[%lu] %s\n", (unsigned long)millis(), s); }
};
static EspPort port;
static bl::Link app(port);

static void queueEvent(EventType type, const uint8_t* data = nullptr, size_t len = 0) {
  static Event e;  // only the Bluetooth task uses this
  e.type = type;
  e.len = (uint16_t)(len > sizeof(e.data) ? sizeof(e.data) : len);
  if (e.len) memcpy(e.data, data, e.len);
  xQueueSend(events, &e, 0);
}

class ServerEvents : public NimBLEServerCallbacks {
  void onConnect(NimBLEServer* s, NimBLEConnInfo& info) override {
    conn = info.getConnHandle();
    s->updateConnParams(conn, 24, 48, 0, 800);  // 30-60 ms, 8 s timeout
  }
  void onDisconnect(NimBLEServer*, NimBLEConnInfo&, int) override {
    conn = 0xFFFF;
    queueEvent(EV_DISCONNECT);
  }
} serverEvents;

class ChrEvents : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic* c, NimBLEConnInfo&) override {
    const NimBLEAttValue v = c->getValue();
    queueEvent(EV_WRITE, v.data(), v.size());
  }
  void onSubscribe(NimBLECharacteristic*, NimBLEConnInfo&, uint16_t value) override {
    if (value) queueEvent(EV_SUBSCRIBE);
  }
} chrEvents;

// ----------------------------------------------------------------- screen ----
static U8G2_SSD1306_128X64_NONAME_F_HW_I2C screen(U8G2_R3, U8X8_PIN_NONE, SCL_PIN, SDA_PIN);
static sv::Unique unique;  // only loop() uses this
static std::atomic<uint32_t> apCount{0}, btCount{0}, scanStart{0}, scanEnd{0};
static std::atomic<bool> showLinked{false}, showWifi{false}, showBle{false};

// Copies the state for the screen task; a new scan starts the counts again.
static void updateScreenState() {
  static bool was = false;
  const bool on = app.scanning();
  const uint32_t t = millis();
  if (on) scanEnd = t;  // before scanStart, so the screen never sees a negative time
  if (on && !was) { unique.clear(); apCount = btCount = 0; scanStart = t; }
  was = on;
  showLinked = app.subscribed();
  showWifi = app.wifi();
  showBle = app.ble();
}

static void screenTask(void*) {
  static const u8g2_cb_t* const turns[] = {U8G2_R3, U8G2_R0, U8G2_R1, U8G2_R2};
  Preferences prefs;
  prefs.begin("screen");
  uint8_t turn = prefs.getUChar("turn", 0) % 4;
  bool on = true, held = false;
  uint32_t downAt = 0, drawnAt = 0;
  screen.setDisplayRotation(turns[turn]);
  for (;;) {
    const uint32_t t = millis();
    if (digitalRead(BUTTON_PIN) == LOW) {
      if (!downAt) downAt = t | 1;
      else if (!held && t - downAt > 1000) { held = true; on = !on; screen.setPowerSave(!on); }
    } else {
      if (downAt && !held && t - downAt > 40) {
        if (on) {
          turn = (turn + 1) % 4;
          screen.setDisplayRotation(turns[turn]);
          prefs.putUChar("turn", turn);
          drawnAt = 0;
        } else {
          on = true;
          screen.setPowerSave(0);
        }
      }
      downAt = 0;
      held = false;
    }
    if (on && (!drawnAt || t - drawnAt >= 500)) {
      drawnAt = t | 1;
      sv::State s;
      s.linked = showLinked;
      s.wifi = showWifi;
      s.ble = showBle;
      s.aps = apCount;
      s.bts = btCount;
      s.seconds = (scanEnd - scanStart) / 1000;
      sv::draw(screen.getU8g2(), s, (int)(t / 60000 % 4));
      screen.sendBuffer();
    }
    delay(20);
  }
}

static void startScreen() {
  pinMode(BUTTON_PIN, INPUT_PULLUP);
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.beginTransmission(SCREEN_ADDR);
  if (Wire.endTransmission() != 0) { Serial.println("No screen found, carrying on without it"); return; }
  screen.setI2CAddress(SCREEN_ADDR * 2);
  screen.setBusClock(400000);
  screen.begin();
  screen.setContrast(BRIGHTNESS);
  xTaskCreatePinnedToCore(screenTask, "screen", 4096, nullptr, 1, nullptr, 1);
  Serial.println("Screen ready");
}

static void led() {
  const uint32_t t = millis();
  digitalWrite(LED_PIN, app.scanning() ? HIGH : app.subscribed() ? (t / 1000) % 2 : (t / 150) % 2);
}

// Handles the app. Called constantly, also in the middle of scans.
static void pump() {
  static Event e;
  while (xQueueReceive(events, &e, 0) == pdTRUE) {
    const bool was = app.scanning();
    if (e.type == EV_SUBSCRIBE) { app.onSubscribe(); port.log("App connected"); }
    else if (e.type == EV_DISCONNECT) { app.onDisconnect(); port.log("App disconnected"); }
    else app.onWrite(e.data, e.len);
    if (was != app.scanning()) staChr->setValue(app.status());
  }
  app.tick();
  updateScreenState();
  led();
}

static const char* authLabel(wifi_auth_mode_t m) {
  switch (m) {
    case WIFI_AUTH_OPEN:            return "[OPEN]";
    case WIFI_AUTH_WEP:             return "[WEP]";
    case WIFI_AUTH_WPA_PSK:         return "[WPA_PSK]";
    case WIFI_AUTH_WPA2_PSK:        return "[WPA2_PSK]";
    case WIFI_AUTH_WPA_WPA2_PSK:    return "[WPA_WPA2_PSK]";
    case WIFI_AUTH_WPA2_ENTERPRISE: return "[WPA2_ENTERPRISE]";
    case WIFI_AUTH_WPA3_PSK:        return "[WPA3_PSK]";
    case WIFI_AUTH_WPA2_WPA3_PSK:   return "[WPA2_WPA3_PSK]";
    default:                        return "[UNDEFINED]";
  }
}

static void scanWifi() {
  static const uint8_t channels[] = {1, 6, 11, 2, 7, 3, 8, 4, 9, 5, 10};
  for (uint8_t ch : channels) {
    if (!app.wifi()) return;
    if (WiFi.scanNetworks(true, true, PASSIVE_SCAN, WIFI_DWELL_MS, ch) == WIFI_SCAN_FAILED) { delay(20); pump(); continue; }
    int found;
    while ((found = WiFi.scanComplete()) == WIFI_SCAN_RUNNING) { pump(); delay(5); }
    for (int i = 0; i < found; ++i) {
      uint8_t mac[6];
      if (WiFi.BSSID(i, mac)) {
        if (app.wifi() && unique.add(mac, 1)) ++apCount;
        app.ap(mac, WiFi.SSID(i).c_str(), WiFi.channel(i), WiFi.RSSI(i), authLabel(WiFi.encryptionType(i)));
      }
    }
    WiFi.scanDelete();
    pump();
  }
}

static void scanBle() {
  NimBLEScan* s = NimBLEDevice::getScan();
  if (!s->start(BLE_SLICE_MS, false)) { delay(50); return; }
  while (s->isScanning()) {
    pump();
    if (!app.ble()) s->stop();
    delay(5);
  }
  NimBLEScanResults r = s->getResults();
  for (int i = 0; i < r.getCount(); ++i) {
    const NimBLEAdvertisedDevice* d = r.getDevice(i);
    unsigned b[6];
    if (sscanf(d->getAddress().toString().c_str(), "%x:%x:%x:%x:%x:%x",
               &b[0], &b[1], &b[2], &b[3], &b[4], &b[5]) != 6) continue;
    uint8_t mac[6];
    for (int k = 0; k < 6; ++k) mac[k] = (uint8_t)b[k];
    if (app.ble() && unique.add(mac, 2)) ++btCount;
    app.bt(mac, d->getName().c_str(), d->getRSSI());
  }
  s->clearResults();
  pump();
}

static void readOnly(NimBLEService* s, uint16_t uuid, const char* text) {
  s->createCharacteristic(NimBLEUUID(uuid), NIMBLE_PROPERTY::READ)->setValue(text);
}

void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println("\n=== DIY Biscuit-compatible scanner for ESP32 with OLED, build 0.1.0 ===");
  pinMode(LED_PIN, OUTPUT);
  events = xQueueCreate(10, sizeof(Event));

  WiFi.persistent(false);
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(false);
  esp_wifi_set_ps(WIFI_PS_MIN_MODEM);  // this chip needs WiFi sleep on while Bluetooth runs

  NimBLEDevice::init("Biscuit");
  NimBLEDevice::setMTU(517);
  server = NimBLEDevice::createServer();
  server->setCallbacks(&serverEvents, false);
  server->advertiseOnDisconnect(true);

  NimBLEService* svc = server->createService(SVC_UUID);
  svc->createCharacteristic(CMD_UUID, NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::WRITE_NR)->setCallbacks(&chrEvents);
  rspChr = svc->createCharacteristic(RSP_UUID, NIMBLE_PROPERTY::NOTIFY);
  rspChr->setCallbacks(&chrEvents);
  staChr = svc->createCharacteristic(STA_UUID, NIMBLE_PROPERTY::READ);
  staChr->setValue(app.status());
  svc->createCharacteristic(SET_UUID, NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::NOTIFY)
      ->setValue("{}");
  svc->start();

  NimBLEService* info = server->createService(NimBLEUUID((uint16_t)0x180A));
  readOnly(info, 0x2A29, INFO_MAKER);
  readOnly(info, 0x2A24, INFO_MODEL);
  readOnly(info, 0x2A26, INFO_VERSION);
  info->start();

  NimBLEScan* s = NimBLEDevice::getScan();
  s->setActiveScan(false);
  s->setInterval(100);
  s->setWindow(60);  // leaves radio time for the phone link
  s->setMaxResults(80);

  NimBLEAdvertising* adv = NimBLEDevice::getAdvertising();
  NimBLEAdvertisementData ad, sr;
  ad.setFlags(0x06);
  ad.addServiceUUID(SVC_UUID);
  sr.setName("Biscuit");
  adv->setAdvertisementData(ad);
  adv->setScanResponseData(sr);
  startScreen();
  Serial.println(adv->start() ? "Ready: open Biscuit Manager and connect" : "Bluetooth advertising failed");
}

void loop() {
  pump();
  if (app.wifi()) scanWifi();
  if (app.ble()) scanBle();
  if (!app.scanning()) delay(10);

  static uint32_t last = 0;
  if (millis() - last > 10000) {
    last = millis();
    Serial.printf("[%lu] app=%d scanning=%d sent=%lu dropped=%lu free=%u\n", (unsigned long)last, app.subscribed(),
                  app.scanning(), (unsigned long)app.sent(), (unsigned long)app.dropped(), (unsigned)ESP.getFreeHeap());
  }
}
