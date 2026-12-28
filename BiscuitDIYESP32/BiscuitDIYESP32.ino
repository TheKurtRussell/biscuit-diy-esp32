// Makes an original ESP32 (D0WD, WROOM-32/32U) work with the Biscuit Manager
// app like a DIY Biscuit, for scanning and wardriving. 2.4 GHz WiFi and BLE.
// Listens only: attack and update commands are refused. MIT License.
//
// Unofficial. Not made or endorsed by Biscuit Shop.
#include <Arduino.h>
#include <WiFi.h>
#include <esp_wifi.h>
#include <NimBLEDevice.h>
#include "BiscuitLink.h"

// What the app is told. These values are already accepted by the app in the
// open PURE-WARDRIVER firmware; without them it keeps reconnecting.
static const char* INFO_MAKER = "Biscuit Shop";
static const char* INFO_MODEL = "Biscuit DIY";
static const char* INFO_VERSION = "v1.17.0";

static const bool PASSIVE_SCAN = true;     // true = send no WiFi probe requests
static const uint32_t WIFI_DWELL_MS = 130;  // longer than one beacon interval
static const uint32_t BLE_SLICE_MS = 1500;
static const int LED_PIN = 2;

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
      if (WiFi.BSSID(i, mac))
        app.ap(mac, WiFi.SSID(i).c_str(), WiFi.channel(i), WiFi.RSSI(i), authLabel(WiFi.encryptionType(i)));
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
  Serial.println("\n=== DIY Biscuit-compatible scanner for ESP32, build 0.1.0 ===");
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
