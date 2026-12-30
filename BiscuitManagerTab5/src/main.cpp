// A stand-in for the phone app on the M5Stack Tab5: connects to the Biscuit
// bridge over Bluetooth, adds the position from a GPS on Port A, saves WiGLE
// files to the SD card and shows it all live on an offline map.
//
// It never updates the radio chip (ESP32-C6) and never changes a charging
// setting. SquachWatch stays in the first app slot.
//
// Unofficial. Not made or endorsed by Biscuit Shop, M5Stack or SquachWatch.
// MIT License, no warranty. Scan only where you are allowed to.
#include <Arduino.h>
#include <HTTPClient.h>
#include <M5GFX.h>
#include <NetworkClientSecure.h>
#include <NimBLEDevice.h>
#include <Preferences.h>
#include <SD.h>
#include <SPI.h>
#include <WiFi.h>
#include <base64.h>
#include <algorithm>
#include <atomic>
#include <esp32-hal-hosted.h>
#include <esp_cache.h>
#include <esp_ota_ops.h>
#include <lgfx/v1/platforms/esp32p4/Panel_DSI.hpp>
#include <mbedtls/md.h>
#include <miniz.h>
#include <vector>
#include "ManagerCore.h"
#include "Mesh.h"
#include "Recap.h"
#include "Turf.h"
#include "Views.h"

static const char* VERSION = "0.4.0";
static const char* SVC_UUID = "4fafc201-1fb5-459e-8fcc-c5c9c331914b";
static const char* CMD_UUID = "beb5483e-36e1-4688-b7f5-ea07361b26a8";
static const char* RSP_UUID = "beb5483e-36e1-4688-b7f5-ea07361b26a9";
static const char* DIR = "/biscuit";
static const char* MAP = "/biscuit/map.pmtiles";
static const char* TURF = "/biscuit/territory.bin";
static const char* MESH_LOG = "/biscuit/mesh_nodes.csv";
static const char* CONFIG = "/biscuit/config.txt";  // the same file the Cardputer uses
static const uint32_t FILE_MAX = 5000000;  // start a new file here, uploads stay manageable
static const size_t POINTS_MAX = 120000;
static const char* ZONE = "EST5EDT,M3.2.0,M11.1.0";  // files are in UTC, the screen shows Eastern time

// The Tab5's internal I2C bus, opened by M5GFX. Only loop() uses it.
static const int I2C = 1;
static const uint8_t EXP2 = 0x44, EXP_OUT = 0x05, WLAN_POWER = 1, POWER_CHIP = 0x41;

SET_LOOP_TASK_STACK_SIZE(20 * 1024);

static M5GFX lcd;
static M5Canvas mapCanvas(&lcd), sideCanvas(&lcd);
static Preferences prefs;

static char note[64] = "";
static uint32_t noteUntil = 0;
static void say(const std::string& s, uint32_t ms = 4000) { snprintf(note, sizeof(note), "%s", s.c_str()); noteUntil = millis() + ms; }

// ------------------------------------------------------------- Bluetooth ----
struct Line { uint8_t len; char s[240]; };
struct Found { uint64_t addr; uint8_t type; int rssi; uint32_t at; };
static QueueHandle_t lines;
static portMUX_TYPE foundLock = portMUX_INITIALIZER_UNLOCKED;
static Found found[8] = {};
static std::atomic<uint64_t> target{0};
static std::atomic<uint8_t> targetType{0};
static std::atomic<bool> linked{false}, driving{false}, timeAsked{false};
static std::atomic<int> acked{-1}, radio{0};  // acked: 1 scanning, 0 stopped. radio: 1 on, -1 failed
static std::atomic<uint32_t> lastLine{0}, lostLines{0}, linkDrops{0};
static std::atomic<bool> askBoards{false}, oldBridge{false};  // oldBridge: before 0.1.4, has no board numbers
static char timeReply[48] = "";  // guarded by foundLock
static NimBLEClient* client = nullptr;
static NimBLERemoteCharacteristic* cmdChr = nullptr;
static mc::LineBuffer incoming;

class ClientEvents : public NimBLEClientCallbacks {
  void onDisconnect(NimBLEClient*, int reason) override {
    if (linked.exchange(false)) ++linkDrops;
    Serial.printf("Bridge disconnected (%d)\n", reason);
  }
} clientEvents;

static void onNotify(NimBLERemoteCharacteristic*, uint8_t* d, size_t n, bool) {
  incoming.add(d, n, [](const char* s, size_t len) {
    static Line l;  // only the Bluetooth task runs this
    l.len = (uint8_t)len;
    memcpy(l.s, s, len + 1);
    if (xQueueSend(lines, &l, 0) != pdTRUE) ++lostLines;
  });
}

// The MeshCore node, a second connection beside the bridge. It serves one app
// at a time, so this one is on only while the user wants it.
static const char *MESH_SVC = "6e400001-b5a3-f393-e0a9-e50e24dcca9e", *MESH_RX = "6e400002-b5a3-f393-e0a9-e50e24dcca9e", *MESH_TX = "6e400003-b5a3-f393-e0a9-e50e24dcca9e";
struct Packet { uint8_t len; uint8_t d[180]; };
struct MeshFound { uint64_t addr; uint8_t type; int rssi; uint32_t at; char name[32]; };
static QueueHandle_t meshIn, meshOut;
static MeshFound meshFound[6] = {};  // guarded by foundLock
static std::atomic<bool> meshOn{false}, meshLooking{false}, meshLinked{false};
static std::atomic<uint64_t> meshTarget{0};
static std::atomic<uint8_t> meshType{0};
static std::atomic<uint32_t> meshPin{0}, meshEpoch{0};
enum { MESH_OK, MESH_BAD_PIN, MESH_ODD };
static std::atomic<int> meshState{MESH_OK};  // anything but OK: stop trying until it is paired again
static NimBLEClient* meshClient = nullptr;
static NimBLERemoteCharacteristic* meshRx = nullptr;

class MeshEvents : public NimBLEClientCallbacks {
  void onDisconnect(NimBLEClient*, int reason) override { meshLinked = false; Serial.printf("Mesh node disconnected (%d)\n", reason); }
  void onPassKeyEntry(NimBLEConnInfo& c) override { NimBLEDevice::injectPassKey(c, meshPin); }
} meshEvents;

static void onMesh(NimBLERemoteCharacteristic*, uint8_t* d, size_t n, bool) {
  static Packet k;  // only the Bluetooth task runs this
  if (!n || n > sizeof(k.d)) return;
  k.len = (uint8_t)n;
  memcpy(k.d, d, n);
  xQueueSend(meshIn, &k, 0);
}

static bool meshInRange() {
  bool yes = false;
  const uint32_t t = millis();
  portENTER_CRITICAL(&foundLock);
  for (const MeshFound& f : meshFound) yes |= f.addr && f.addr == meshTarget && t - f.at < 4000;
  portEXIT_CRITICAL(&foundLock);
  return yes;
}

static void connectMesh() {
  if (!meshClient) {
    meshClient = NimBLEDevice::createClient();
    meshClient->setClientCallbacks(&meshEvents, false);
    meshClient->setConnectionParams(24, 40, 0, 400);
    meshClient->setConnectTimeout(5000);
  }
  if (!meshClient->connect(NimBLEAddress(meshTarget.load(), meshType.load()))) { Serial.printf("Mesh connect failed (%d)\n", meshClient->getLastError()); return; }
  if (!meshClient->secureConnection()) {
    // Still connected or cut off by the node: it did not like the PIN. Out of range looks different.
    const int e = meshClient->getLastError();
    Serial.printf("Mesh pairing failed (%d)\n", e);
    if (e != BLE_HS_ENOTCONN && e != BLE_HS_HCI_ERR(BLE_ERR_CONN_SPVN_TMO) && e != BLE_HS_ETIMEOUT) meshState = MESH_BAD_PIN;
    meshClient->disconnect();
    return;
  }
  NimBLERemoteService* svc = meshClient->getService(MESH_SVC);
  NimBLERemoteCharacteristic* tx = svc ? svc->getCharacteristic(MESH_TX) : nullptr;
  meshRx = svc ? svc->getCharacteristic(MESH_RX) : nullptr;
  if (!tx || !meshRx || !tx->subscribe(true, onMesh)) {
    if (meshClient->isConnected()) { meshState = MESH_ODD; meshClient->disconnect(); }
    return;
  }
  xQueueReset(meshOut);
  meshLinked = true;
  ++meshEpoch;
  Serial.printf("Mesh node connected, packet size %u\n", meshClient->getMTU());
}

// One step of looking after the mesh link. Runs in the bridge task, so that
// there is never more than one scan or connection attempt at a time.
static void scanForBridges();
static void meshStep(bool mayScan) {
  static uint64_t on = 0;
  static uint32_t tried = 0;
  if (meshClient && meshClient->isConnected() && (!meshOn || on != meshTarget)) { meshLinked = false; meshClient->disconnect(); delay(200); return; }
  if (meshLinked) {
    Packet k;
    if (xQueueReceive(meshOut, &k, 0) == pdTRUE && meshRx && !meshRx->writeValue(k.d, k.len, true)) Serial.println("Mesh write failed");
    return;
  }
  const bool want = meshOn && meshTarget && meshState == MESH_OK;
  // With the bridge connected, a look around takes radio time from it, so not too often.
  if (mayScan && (meshLooking || (want && millis() - tried > 20000))) { tried = millis(); scanForBridges(); }
  if (want && meshInRange()) { on = meshTarget; connectMesh(); }
}

static void scanForBridges() {
  NimBLEScan* scan = NimBLEDevice::getScan();
  scan->setActiveScan(meshLooking);  // names come only when asked for
  NimBLEScanResults r = scan->getResults(1500, false);
  const NimBLEUUID svc(SVC_UUID), meshSvc(MESH_SVC);
  for (int i = 0; i < r.getCount(); ++i) {
    const NimBLEAdvertisedDevice* d = r.getDevice(i);
    if (!d->isAdvertisingService(meshSvc)) continue;
    MeshFound f = {(uint64_t)d->getAddress(), d->getAddress().getType(), d->getRSSI(), millis(), ""};
    const std::string name = d->getName();
    snprintf(f.name, sizeof(f.name), "%s", mp::plain(name.data(), name.size()).c_str());
    portENTER_CRITICAL(&foundLock);
    int spot = 0;
    for (int k = 0; k < 6; ++k) {
      if (meshFound[k].addr == f.addr) { spot = k; break; }
      if (meshFound[k].at < meshFound[spot].at) spot = k;
    }
    if (meshFound[spot].addr == f.addr && !f.name[0]) memcpy(f.name, meshFound[spot].name, sizeof(f.name));
    meshFound[spot] = f;
    portEXIT_CRITICAL(&foundLock);
  }
  for (int i = 0; i < r.getCount(); ++i) {
    const NimBLEAdvertisedDevice* d = r.getDevice(i);
    if (!d->isAdvertisingService(svc)) continue;
    const uint64_t a = (uint64_t)d->getAddress();
    const Found f = {a, d->getAddress().getType(), d->getRSSI(), millis()};
    portENTER_CRITICAL(&foundLock);
    int spot = 0;
    for (int k = 0; k < 8; ++k) {
      if (found[k].addr == a) { spot = k; break; }
      if (found[k].at < found[spot].at) spot = k;
    }
    found[spot] = f;
    portEXIT_CRITICAL(&foundLock);
  }
  scan->clearResults();
}

static bool targetInRange() {
  bool yes = false;
  const uint32_t t = millis();
  portENTER_CRITICAL(&foundLock);
  for (const Found& f : found) yes |= f.addr && f.addr == target && t - f.at < 3000;
  portEXIT_CRITICAL(&foundLock);
  return yes;
}

static bool connectBridge() {
  if (!client) {
    client = NimBLEDevice::createClient();
    client->setClientCallbacks(&clientEvents, false);
    client->setConnectionParams(24, 40, 0, 400);
    client->setConnectTimeout(5000);
  }
  incoming.clear();
  acked = -1;
  if (!client->connect(NimBLEAddress(target.load(), targetType.load()))) {
    Serial.printf("Connect failed (%d)\n", client->getLastError());
    return false;
  }
  NimBLERemoteService* svc = client->getService(SVC_UUID);
  NimBLERemoteCharacteristic* rsp = svc ? svc->getCharacteristic(RSP_UUID) : nullptr;
  cmdChr = svc ? svc->getCharacteristic(CMD_UUID) : nullptr;
  if (!rsp || !cmdChr || !rsp->subscribe(true, onNotify)) {
    Serial.println("Connected, but it did not answer like a Biscuit");
    client->disconnect();
    return false;
  }
  lastLine = millis();
  oldBridge = false;
  linked = true;
  Serial.printf("Bridge connected, packet size %u\n", client->getMTU());
  return true;
}

static void send(const char* s) {
  // Without a reply, so a dying link cannot hang this task. Repeated until confirmed.
  if (linked && cmdChr) cmdChr->writeValue((const uint8_t*)s, strlen(s), false);
}

static void bleTask(void*) {
  if (!hostedInitBLE() && (delay(3000), !hostedInitBLE())) {  // the link can need a second try
    radio = -1;
    Serial.println("The radio chip did not start Bluetooth");
    vTaskDelete(nullptr);
  }
  NimBLEDevice::init("");
  NimBLEDevice::setMTU(517);
  NimBLEDevice::setSecurityAuth(true, true, true);  // only the mesh node asks for pairing, with a PIN typed here
  NimBLEDevice::setSecurityIOCap(BLE_HS_IO_KEYBOARD_ONLY);
  NimBLEScan* scan = NimBLEDevice::getScan();
  scan->setActiveScan(false);
  scan->setInterval(100);
  scan->setWindow(80);
  scan->setMaxResults(100);
  radio = 1;
  uint32_t sentAt = 0;
  uint64_t on = 0;  // the address now connected
  for (;;) {
    if (!linked) {
      if (client && client->isConnected()) client->disconnect();
      scanForBridges();
      if (target && targetInRange()) {
        on = target;
        if (connectBridge()) sentAt = 0;
        else delay(500);
      }
      meshStep(false);
      continue;
    }
    if (!client->isConnected()) { linked = false; continue; }
    if (on != target) { client->disconnect(); delay(300); linked = false; continue; }
    const uint32_t t = millis();
    const int want = driving ? 1 : 0;
    if (driving && t - lastLine > 60000) { lastLine = t; acked = -1; }  // silent for a minute: ask again
    if (acked != want && (!sentAt || t - sentAt > 2500)) {
      sentAt = t;
      send(want ? "CMD:wardriveall:\n" : "CMD:stopscan:\n");
    }
    if (acked == want) sentAt = 0;
    if (askBoards.exchange(false)) send("CMD:nodestats:\n");
    if (timeAsked) {
      char reply[48];
      portENTER_CRITICAL(&foundLock);
      memcpy(reply, timeReply, sizeof(reply));
      portEXIT_CRITICAL(&foundLock);
      if (reply[0]) { timeAsked = false; send(reply); }
    }
    meshStep(true);
    delay(50);
  }
}

// --------------------------------------------------------------- SD card ----
// The map task and loop() both use the card: every use takes cardLock.
static SemaphoreHandle_t cardLock;
struct Card { Card() { xSemaphoreTakeRecursive(cardLock, portMAX_DELAY); } ~Card() { xSemaphoreGiveRecursive(cardLock); } };
static std::atomic<bool> sdOk{false}, mapOk{false}, mapTry{false};
static File log_, mapFile;
static uint32_t logBytes = 0, saved = 0;
static std::vector<std::string> driveFiles;  // of the drive now running, or the last one

static bool mountSd() {
  Card lock;
  if (mapFile) mapFile.close();
  mapOk = false;
  SD.end();
  SPI.begin(43, 39, 44, 42);  // clock, data in, data out, select
  sdOk = (SD.begin(42, SPI, 25000000) || SD.begin(42, SPI, 4000000)) && SD.cardType() != CARD_NONE;
  if (!sdOk) return false;
  if (!SD.exists(DIR)) SD.mkdir(DIR);
  mapTry = true;
  return true;
}
static void closeLog() { Card lock; if (log_) { log_.flush(); log_.close(); } }
static void sdFailed() {
  Serial.println("SD card write failed");
  Card lock;
  log_.close();
  sdOk = false;
}
static bool openLog(const mc::Fix& f) {
  char path[48];
  snprintf(path, sizeof(path), "%s/drive_%04d%02d%02d_%02d%02d%02d.csv", DIR, f.year, f.month, f.day, f.hour, f.minute, f.second);
  log_ = SD.open(path, FILE_APPEND);
  if (!log_) return false;
  driveFiles.push_back(path);
  const std::string h = std::string("WigleWifi-1.6,appRelease=") + VERSION + ",model=Tab5,release=" + VERSION +
      ",device=biscuit-manager-tab5,display=1280x720,board=ESP32-P4,brand=M5Stack,star=Sol,body=3,subBody=0\n"
      "MAC,SSID,AuthMode,FirstSeen,Channel,Frequency,RSSI,CurrentLatitude,CurrentLongitude,AltitudeMeters,AccuracyMeters,RCOIs,MfgrId,Type\n";
  logBytes = h.size();
  Serial.printf("Saving to %s\n", path);
  return log_.write((const uint8_t*)h.data(), h.size()) == h.size();
}

// ------------------------------------------------------------ map blocks ----
// The map task draws blocks into a cache; loop() copies them to the screen.
struct Slot { ui::Block b; std::vector<mp::Label> labels; uint16_t* px = nullptr; uint32_t used = 0; bool ready = false; int theme = 0; };
struct Need { int zoom; uint32_t x, y; };
static Slot slots[20];
static int slotCount = 0;
static std::atomic<bool> mapChanged{true};
static SemaphoreHandle_t slotLock;       // guards slots, needs, theme, turf and turfOn
static std::vector<Need> needs;
static int theme = 0;                    // 0 night, 1 day
static bool turfOn = true;
static mp::Turf turf;                    // changed only by the map task
static int turfAge = 0;                  // goes up when the territory changes
static int look() { return theme | (turfOn && !turf.empty() ? 2 | turfAge << 2 : 0); }  // blocks are kept per look

// Newer territory for one area, from the live task to the map task.
struct Fresh { mp::Turf turf; double west, south, east, north; };
static std::atomic<Fresh*> fresh_{nullptr};
static std::atomic<bool> saveTurf{false};

// A drive being read for its recap. loop() asks, the map task works, and
// loop() may only look at the results while the state is READY.
enum { NOTHING, ASKED, WORKING, READY };
static std::atomic<int> recapState{NOTHING}, recapPercent{0};
static std::vector<std::string> recapFiles;
static rc::Recap recap;
static std::string recapTurf;
static std::vector<ui::Point> recapPoints;
static std::vector<mp::World> recapRoute;

static void makeRecap() {
  static char buf[16384];
  recap.clear();
  recapPoints.clear();
  recapRoute.clear();
  std::string line;
  auto read = [&](const std::string& path, bool boards, int from, int to) {
    size_t size = 0, done = 0;
    File f;
    { Card lock; if (!SD.exists(path.c_str())) return; f = SD.open(path.c_str()); if (f) size = f.size(); }
    if (!f) return;
    for (;;) {
      size_t n;
      { Card lock; n = sdOk ? f.read((uint8_t*)buf, sizeof(buf)) : 0; }
      if (!n || n > sizeof(buf)) break;
      for (size_t i = 0; i < n; ++i) {
        if (buf[i] != '\n') { if (line.size() < 400) line += buf[i]; continue; }
        if (boards) recap.addBoard(line); else recap.add(line);
        line.clear();
      }
      done += n;
      if (size) recapPercent = from + (int)((to - from) * (uint64_t)done / size);
      delay(1);
    }
    line.clear();
    Card lock;
    f.close();
  };
  for (size_t i = 0; i < recapFiles.size(); ++i) read(recapFiles[i], false, (int)(100 * i / recapFiles.size()), (int)(100 * (i + 1) / recapFiles.size()));
  if (recapFiles.size()) read(recapFiles[0].substr(0, recapFiles[0].size() - 4) + ".boards", true, 100, 100);
  recap.finish();

  for (const rc::Spot& p : recap.spots) {
    const mp::World w = mp::project(p.lat, p.lon);
    const uint32_t h = (p.entry + 1) * 2654435761u;
    const float a = (h >> 10 & 1023) * (float)(2 * M_PI / 1024), d = 30 + (h >> 20 & 63) * 1.4f;
    recapPoints.push_back({w.x, w.y, recap.entries[p.entry].type, (int8_t)(cosf(a) * d), (int8_t)(sinf(a) * d)});
  }
  for (const auto& p : recap.route) recapRoute.push_back(p.first > 900 ? mp::World() : mp::project(p.first, p.second));

  // Whose ground was it? Only this task changes the territory, so it may read it freely.
  std::vector<int64_t> squares;
  for (const auto& p : recap.route) if (p.first < 900) {
    const int64_t k = (int64_t)floor(p.first / turf.step) * 1000000 + (int64_t)floor(p.second / turf.step);
    if (squares.empty() || squares.back() != k) squares.push_back(k);
  }
  std::sort(squares.begin(), squares.end());
  squares.erase(std::unique(squares.begin(), squares.end()), squares.end());
  int mine = 0, other = 0, open = 0;
  for (const int64_t k : squares) {
    const int32_t lat = (int32_t)floor(k / 1e6 + 0.5), lng = (int32_t)(k - (int64_t)lat * 1000000);
    const mp::Turf::Cell* c = turf.at(lat, lng);
    if (!c) ++open; else if (turf.teams[c->team].id == turf.mine) ++mine; else ++other;
  }
  char t[100];
  if (turf.empty()) snprintf(t, sizeof(t), "No territory data on the card");
  else if (turf.mine) snprintf(t, sizeof(t), "%u squares: %d yours, %d other teams, %d free", (unsigned)squares.size(), mine, other, open);
  else snprintf(t, sizeof(t), "%u squares: %d held, %d free", (unsigned)squares.size(), other, open);
  recapTurf = t;
  Serial.printf("Recap: %lu rows, %lu found, %u kB fast memory free\n", (unsigned long)recap.rows, (unsigned long)recap.total(), (unsigned)(ESP.getFreeHeap() / 1024));
}

// Puts live territory in place. Runs in the map task.
static void takeFresh() {
  if (Fresh* n = fresh_.load()) {
    mp::Turf next = turf;
    const uint32_t mine = turf.mine;
    const bool changed = next.merge(n->turf, n->west, n->south, n->east, n->north);
    next.mine = mine;
    xSemaphoreTake(slotLock, portMAX_DELAY);
    std::swap(turf, next);
    if (changed) ++turfAge;
    xSemaphoreGive(slotLock);
    if (changed) mapChanged = true;
    delete n;
    fresh_ = nullptr;
  }
  if (saveTurf.exchange(false) && !turf.empty()) {
    const std::string bytes = turf.save();
    Card lock;
    static const char* TEMP = "/biscuit/territory.tmp";
    File f = sdOk ? SD.open(TEMP, FILE_WRITE) : File();
    const bool ok = f && f.write((const uint8_t*)bytes.data(), bytes.size()) == bytes.size();
    if (f) f.close();
    if (ok) { SD.remove(TURF); SD.rename(TEMP, TURF); }
  }
}
static uint32_t useClock = 0;

static bool readMap(void*, uint32_t at, void* d, uint32_t n) {
  Card lock;
  return mapFile && mapFile.seek(at) && mapFile.read((uint8_t*)d, n) == n;
}
static size_t unpack(void* d, size_t dn, const void* s, size_t sn) {
  static tinfl_decompressor z;  // 11 kB, and only the map task comes here
  tinfl_init(&z);
  size_t in = sn, out = dn;
  const tinfl_status r = tinfl_decompress(&z, (const mz_uint8*)s, &in, (mz_uint8*)d, (mz_uint8*)d, &out, TINFL_FLAG_USING_NON_WRAPPING_OUTPUT_BUF);
  return r == TINFL_STATUS_DONE ? out : 0;
}

static void mapTask(void*) {
  static mp::File file;
  static mp::Painter painter;
  std::vector<mp::Label> labels;
  file.read = readMap;
  file.inflate = unpack;
  int failures = 0;
  for (;;) {
    if (mapTry.exchange(false)) {
      { Card lock; if (mapFile) mapFile.close(); mapFile = SD.open(MAP); }
      mapOk = file.open();
      std::vector<uint8_t> raw;
      {
        Card lock;
        File f = SD.open(TURF);
        if (f && f.size() < 12000000) { raw.resize(f.size()); if (f.read(raw.data(), raw.size()) != raw.size()) raw.clear(); }
        if (f) f.close();
      }
      mp::Turf fresh;
      if (raw.size() && !fresh.load(raw.data(), raw.size())) Serial.println("The territory file is damaged");
      xSemaphoreTake(slotLock, portMAX_DELAY);
      std::swap(turf, fresh);
      for (int i = 0; i < slotCount; ++i) slots[i].ready = false;
      xSemaphoreGive(slotLock);
      Serial.printf("Territory: %u squares, %u teams, %s\n", (unsigned)turf.cells.size(), (unsigned)turf.teams.size(), turf.through);
      failures = 0;
      if (mapOk) Serial.printf("Map covers %.2f %.2f to %.2f %.2f, detail %d\n", file.west, file.south, file.east, file.north, file.maxZoom);
      else Serial.println("No usable map file on the card");
      mapChanged = true;
    }
    takeFresh();
    if (recapState == ASKED) { recapState = WORKING; makeRecap(); recapState = READY; mapChanged = true; }
    Need todo = {-1, 0, 0};
    int into = -1, colors = 0;
    if (mapOk) {
      xSemaphoreTake(slotLock, portMAX_DELAY);
      colors = look();
      auto have = [&](const Need& n) {
        for (int i = 0; i < slotCount; ++i)
          if (slots[i].ready && slots[i].theme == colors && slots[i].b.zoom == n.zoom && slots[i].b.x == n.x && slots[i].b.y == n.y) return true;
        return false;
      };
      for (const Need& n : needs) if (!have(n)) { todo = n; break; }
      if (todo.zoom >= 0) {
        uint32_t oldest = UINT32_MAX;
        for (int i = 0; i < slotCount; ++i) {
          const uint32_t u = slots[i].ready ? slots[i].used : 0;
          if (u < oldest) { oldest = u; into = i; }
        }
        slots[into].ready = false;  // loop() no longer looks at it
      }
      xSemaphoreGive(slotLock);
    }
    if (todo.zoom < 0) { delay(30); continue; }
    const uint32_t from = millis();
    const bool ok = painter.block(file, todo.zoom, todo.x, todo.y, (colors & 1) ? mp::DAY : mp::NIGHT, slots[into].px, labels, [&]() {
      if (colors & 2) turf.paint(todo.zoom, todo.x, todo.y, slots[into].px, labels);
    });
    if (!ok) {
      if (++failures > 5) { mapOk = false; mapChanged = true; Serial.println("Map file cannot be read"); }
      delay(200);
      continue;
    }
    failures = 0;
    xSemaphoreTake(slotLock, portMAX_DELAY);
    Slot& s = slots[into];
    s.labels.swap(labels);
    s.b.zoom = todo.zoom; s.b.x = todo.x; s.b.y = todo.y; s.b.px = s.px; s.b.labels = &s.labels;
    s.theme = colors;
    s.used = ++useClock;
    s.ready = true;
    xSemaphoreGive(slotLock);
    mapChanged = true;
    static uint32_t drawn = 0;
    if (++drawn <= 12 || drawn % 100 == 0) Serial.printf("Map block z%d took %lu ms\n", todo.zoom, (unsigned long)(millis() - from));
    delay(1);
  }
}

// ------------------------------------------------------------------- GPS ----
// Listens only, so trying both wires of Port A cannot hurt anything.
static mc::Nmea gps;
static bool gpsTalking = false;
static float course = -1;
static void readGps() {
  static const struct { int8_t rx; uint32_t baud; } ways[] = {{54, 115200}, {53, 115200}, {54, 9600}, {53, 9600}};
  static int way = -1;
  static uint32_t since = 0, good = 0, talked = 0, at = 0;
  const uint32_t t = millis();
  auto open = [&]() {
    Serial1.end();
    Serial1.setRxBufferSize(8192);
    Serial1.begin(ways[way].baud, SERIAL_8N1, ways[way].rx, -1);
    since = t;
  };
  if (way < 0) { way = prefs.getInt("gps", 0) & 3; open(); }
  while (Serial1.available()) gps.feed((char)Serial1.read(), t);
  if (gps.sentences != good) {
    if (!good) { if (prefs.getInt("gps", 0) != way) prefs.putInt("gps", way); Serial.printf("GPS on pin %d at %u\n", ways[way].rx, (unsigned)ways[way].baud); }
    good = gps.sentences;
    talked = t;
  }
  gpsTalking = good && t - talked < 3000;
  if (!gpsTalking && t - since > 2500 && (!good || t - talked > 8000)) { way = (way + 1) & 3; open(); }
  if (t - at < 1000) return;
  at = t;
  char s[48] = "";
  const mc::Fix& f = gps.fix;
  if (gps.usable(t)) snprintf(s, sizeof(s), "TIME:SYNC:%04d-%02d-%02dT%02d:%02d:%02d+00:00:\n", f.year, f.month, f.day, f.hour, f.minute, f.second);
  portENTER_CRITICAL(&foundLock);
  memcpy(timeReply, s, sizeof(s));
  portEXIT_CRITICAL(&foundLock);
}

// ----------------------------------------------------------------- drive ----
static mc::Seen seen;
static uint32_t count_[3] = {}, driveStart = 0, driveEnd = 0, confirmUntil = 0;
static bool autoStart = false;
static std::vector<mp::World> route;
static ui::Point* points = nullptr;
static size_t pointCount = 0;
static mp::World me;
static bool haveMe = false;
static char feed[6][34] = {};
static uint8_t feedType[6] = {};
enum Page { MAP_PAGE, MENU_PAGE, PAIR_PAGE, DRIVES_PAGE, RECAP_PAGE, MESH_PAGE, MESH_PAIR_PAGE, PIN_PAGE };
static Page page = MAP_PAGE;

struct Tally { std::string role; rc::Counter heard, kept, drops; };
static std::vector<Tally> tally;     // what each board did on this drive
static ui::RecapView recapView;

static void openRecap(const std::vector<std::string>& files, const std::string& title) {
  if (recapState == ASKED || recapState == WORKING) return;
  recapFiles = files;
  recapView = ui::RecapView();
  recapView.title = title;
  recapPercent = 0;
  recapState = ASKED;
  page = RECAP_PAGE;
}
// "/biscuit/drive_20261229_190501.csv" in UTC becomes "Tue Dec 29, 2:05 PM".
static std::string driveTitle(const std::string& path) {
  int y, mo, d, h, mi, s;
  const size_t at = path.rfind("drive_");
  if (at == std::string::npos || sscanf(path.c_str() + at, "drive_%4d%2d%2d_%2d%2d%2d", &y, &mo, &d, &h, &mi, &s) != 6) return path;
  const time_t t = (time_t)rc::seconds(y, mo, d, h, mi, s);
  struct tm l;
  localtime_r(&t, &l);
  char b[40], c[12];
  strftime(b, sizeof(b), "%a %b ", &l);
  snprintf(c, sizeof(c), "%d, %d", l.tm_mday, (l.tm_hour + 11) % 12 + 1);
  char e[12];
  strftime(e, sizeof(e), ":%M %p", &l);
  return std::string(b) + c + e;
}

static void savePlace() {
  if (!gps.fix.at) return;
  prefs.putDouble("lat", gps.fix.lat);
  prefs.putDouble("lon", gps.fix.lon);
}
static void startDrive() {
  if (!sdOk) { say("Put in an SD card first"); return; }
  if (!target) { page = PAIR_PAGE; return; }
  seen.clear();
  driveFiles.clear();
  tally.clear();
  linkDrops = 0;
  count_[0] = count_[1] = count_[2] = saved = 0;
  route.clear();
  pointCount = 0;
  memset(feed, 0, sizeof(feed));
  driveStart = driveEnd = millis();
  acked = -1;
  driving = true;
  mapChanged = true;
}
static void stopDrive() {
  driving = false;
  closeLog();
  savePlace();
  saveTurf = true;
  if (driveFiles.empty()) { say("Nothing saved: there was no GPS position"); return; }
  {
    Card lock;
    File f = SD.open((driveFiles[0].substr(0, driveFiles[0].size() - 4) + ".boards").c_str(), FILE_WRITE);
    if (f) {
      f.printf("link,%lu\n", (unsigned long)linkDrops);
      for (const Tally& b : tally) f.printf("board,%s,%lu,%lu,%lu\n", b.role.c_str(), (unsigned long)b.heard.sum, (unsigned long)b.kept.sum, (unsigned long)b.drops.sum);
      f.close();
    }
  }
  openRecap(driveFiles, "Recap: " + driveTitle(driveFiles[0]));
}

static void addFeed(const mc::Record& r, uint8_t type) {
  std::string s = mp::plain(r.name.data(), r.name.size());
  if (s.empty()) s = r.wifi ? "(hidden)" : "Bluetooth device";
  if (!strncmp(feed[0], s.c_str(), sizeof(feed[0]) - 1)) return;
  memmove(feed[1], feed[0], sizeof(feed[0]) * 5);
  memmove(feedType + 1, feedType, 5);
  snprintf(feed[0], sizeof(feed[0]), "%s", s.c_str());
  feedType[0] = type;
}

static void onRecord(const mc::Record& r) {
  const uint32_t t = millis();
  if (!driving) return;
  const uint8_t type = !r.wifi ? 2 : r.channel > 14 ? 1 : 0;
  // Without a position it is only shown. It is saved when it is met again.
  if (!sdOk || !gps.usable(t)) { addFeed(r, type); return; }
  const mc::Seen::Result k = seen.check(r.mac, r.wifi, r.rssi);
  if (k == mc::Seen::SAME) return;
  if (k == mc::Seen::NEW) {
    ++count_[type];
    addFeed(r, type);
    if (points && pointCount < POINTS_MAX) {
      const mp::World w = mp::project(gps.fix.lat, gps.fix.lon);
      uint32_t h = 2166136261u;
      for (uint8_t b : r.mac) h = (h ^ b) * 16777619u;
      const float a = (h & 1023) * (float)(2 * M_PI / 1024), d = 30 + (h >> 10 & 63) * 1.4f;
      points[pointCount++] = {w.x, w.y, type, (int8_t)(cosf(a) * d), (int8_t)(sinf(a) * d)};
      mapChanged = true;
    }
  }
  Card lock;
  if (log_ && logBytes > FILE_MAX) closeLog();
  if (!log_ && !openLog(gps.fix)) { sdFailed(); return; }
  const std::string row = mc::csvRow(r, gps.fix);
  if (log_.write((const uint8_t*)row.data(), row.size()) != row.size()) { sdFailed(); return; }
  logBytes += row.size();
  ++saved;
}

static void readBridge() {
  static Line l;
  mc::Record r;
  for (int i = 0; i < 60 && xQueueReceive(lines, &l, 0) == pdTRUE; ++i) {
    lastLine = millis();
    const std::string s(l.s, l.len);
    if (mc::parseRecord(s, r)) onRecord(r);
    else if (s == "RSP:wardriveall:OK") acked = 1;
    else if (s == "RSP:stopscan:OK") acked = 0;
    else if (s.compare(0, 13, "TIME:REQUEST:") == 0) timeAsked = true;
    else if (s.compare(0, 20, "RSP:nodestats:ERROR:") == 0) oldBridge = true;
    else if (driving && s.compare(0, 6, "NODES:") == 0) {
      std::vector<rc::Board> b;
      if (!rc::parseNodes(s, b)) continue;
      if (tally.size() < b.size()) tally.resize(b.size());
      for (size_t k = 0; k < b.size(); ++k) {
        tally[k].heard.see(b[k].heard); tally[k].kept.see(b[k].kept); tally[k].drops.see(b[k].drops);
        const bool busy = b[k].role.find("away") == std::string::npos && b[k].role.find("idle") == std::string::npos;
        if (busy || tally[k].role.empty()) tally[k].role = b[k].role;  // its last real job
      }
    }
  }
  static uint32_t askedAt = 0;
  if (driving && linked && !oldBridge && acked == 1 && millis() - askedAt > (tally.empty() ? 5000u : 15000u)) { askedAt = millis(); askBoards = true; }
}

// Follows the position and draws the route behind it.
static void track() {
  static uint32_t last = 0;
  static double lat = 0, lon = 0;
  static bool gap = true;
  const uint32_t t = millis();
  if (!gps.usable(t)) { if (gps.fix.at && t - gps.fix.at > 10000) gap = true; return; }
  if (gps.fix.at == last) return;
  last = gps.fix.at;
  me = mp::project(gps.fix.lat, gps.fix.lon);
  haveMe = true;
  mapChanged = true;
  const double north = (gps.fix.lat - lat) * 111320, east = (gps.fix.lon - lon) * 111320 * cos(gps.fix.lat * M_PI / 180);
  if (!gap && north * north + east * east < 64) return;  // moved less than 8 meters
  if (!gap && gps.fix.kmh > 5) { course = (float)(atan2(east, north) * 180 / M_PI); if (course < 0) course += 360; }
  if (driving && route.size() < 60000) { if (gap && !route.empty()) route.push_back({0, 0}); route.push_back(me); }
  lat = gps.fix.lat;
  lon = gps.fix.lon;
  gap = false;
}

// ---------------------------------------------------------------- screen ----
static ui::View view;
static bool follow = true;
static uint32_t touchedAt = 0;
static int battery = -1;
static bool charging = false;
static const uint8_t LEVELS[] = {255, 150, 70, 20};
static const char* LEVEL_NAMES[] = {"Full", "High", "Medium", "Low"};
static int level = 1;
static std::vector<Found> choices;
static mp::World picked;             // a tapped spot on the map
static uint32_t pickedUntil = 0;

// Copies a sprite onto the panel, which is wired upright: a quarter turn, in
// small squares so that both sides stay in the processor's cache.
static uint16_t* panel = nullptr;
static void show(M5Canvas& c, int atX) {
  const uint16_t* src = (const uint16_t*)c.getBuffer();
  const int w = c.width(), h = c.height();
  if (!panel) { c.pushSprite(atX, 0); return; }
  static const int N = 16, LINE = 720;
  for (int bx = 0; bx < w; bx += N)
    for (int by = 0; by < h; by += N)
      for (int x = bx; x < std::min(w, bx + N); ++x) {
        uint16_t* d = panel + (size_t)(atX + x) * LINE + (LINE - 1 - by);
        const uint16_t* s = src + (size_t)by * w + x;
        for (int y = by; y < std::min(h, by + N); ++y, s += w) *d-- = *s;
      }
  esp_cache_msync(panel + (size_t)atX * LINE, (size_t)w * LINE * 2,
                  ESP_CACHE_MSYNC_FLAG_DIR_C2M | ESP_CACHE_MSYNC_FLAG_TYPE_DATA | ESP_CACHE_MSYNC_FLAG_UNALIGNED);
}

// Which blocks the map should have ready: those in view, middle first.
static void updateNeeds() {
  const int64_t x0 = ui::left(view), y0 = ui::top(view);
  struct Far { Need n; int64_t d; };
  std::vector<Far> v;
  const int64_t limit = 1ll << (view.zoom - 1);
  for (int64_t y = y0 >> 9; y <= (y0 + ui::H - 1) >> 9; ++y)
    for (int64_t x = x0 >> 9; x <= (x0 + ui::MAP_W - 1) >> 9; ++x) {
      if (x < 0 || y < 0 || x >= limit || y >= limit) continue;
      const int64_t dx = x * 512 + 256 - x0 - ui::MAP_W / 2, dy = y * 512 + 256 - y0 - ui::H / 2;
      v.push_back({{view.zoom, (uint32_t)x, (uint32_t)y}, dx * dx + dy * dy});
    }
  std::sort(v.begin(), v.end(), [](const Far& a, const Far& b) { return a.d < b.d; });
  needs.clear();
  for (const Far& f : v) needs.push_back(f.n);
}

static std::atomic<bool> liveOn{false};
static std::string liveText();
// ------------------------------------------------------------------ mesh ----
// Which nodes the user's MeshCore node knows and hears. Only loop() uses it.
static mesh::Book book;
static bool meshShow = true;
static std::vector<ui::MeshMark> meshMarks;
struct MeshLogged { uint8_t key[8]; uint32_t at; double lat, lon; };
static std::vector<MeshLogged> meshLogged;

static void logMesh(mesh::Node& k, uint32_t t) {
  if (!k.fresh || !k.details || !sdOk || !gps.usable(t)) return;  // without the time there is nothing to save yet
  k.fresh = false;
  MeshLogged* o = nullptr;
  for (MeshLogged& m : meshLogged) if (!memcmp(m.key, k.key, 8)) o = &m;
  if (o && t - o->at < 600000 && o->lat == k.lat && o->lon == k.lon) return;
  if (!o) { meshLogged.push_back({}); o = &meshLogged.back(); memcpy(o->key, k.key, 8); }
  o->at = t; o->lat = k.lat; o->lon = k.lon;
  const mc::Fix& f = gps.fix;
  const time_t when = (time_t)(rc::seconds(f.year, f.month, f.day, f.hour, f.minute, f.second) - (t - k.heardAt) / 1000);
  struct tm g;
  gmtime_r(&when, &g);
  char utc[24];
  strftime(utc, sizeof(utc), "%Y-%m-%d %H:%M:%S", &g);
  Card lock;
  const bool isNew = !SD.exists(MESH_LOG);
  File file = SD.open(MESH_LOG, FILE_APPEND);
  if (!file) return;
  if (isNew) file.print(mesh::HEADER);
  file.print(mesh::row(k, utc, f.lat, f.lon).c_str());
  file.close();
}

static void runMesh() {
  static uint32_t epoch = 0, sweep = 0;
  static bool timed = false, was = false;
  static int problem = MESH_OK;
  const uint32_t t = millis();
  const bool now = gps.usable(t);
  auto unixTime = [&]() { const mc::Fix& f = gps.fix; return (uint32_t)rc::seconds(f.year, f.month, f.day, f.hour, f.minute, f.second); };
  if (epoch != meshEpoch) { epoch = meshEpoch; book.connected(now ? unixTime() : 0); timed = now; say("MeshCore node connected"); was = true; }
  if (was && !meshLinked) { was = false; if (meshOn) say("MeshCore node lost"); }
  if (problem != meshState) { problem = meshState; if (problem) say(problem == MESH_BAD_PIN ? "The node refused the PIN. Pair it again" : "That node does not answer like MeshCore"); }
  if (meshLinked && !timed && now) { timed = true; book.setTime(unixTime()); }
  Packet k;
  bool changed = false;
  while (xQueueReceive(meshIn, &k, 0) == pdTRUE) {
    if (mesh::Node* n = book.frame(k.d, k.len, t)) {
      say(std::string("Mesh: heard ") + (n->name.empty() ? n->id() : mp::plain(n->name.data(), n->name.size())));
      logMesh(*n, t);
    }
    changed = true;
  }
  while (meshLinked && !book.ask.empty() && uxQueueSpacesAvailable(meshOut)) {
    const std::vector<uint8_t>& c = book.ask.front();
    k.len = (uint8_t)std::min(c.size(), sizeof(k.d));
    memcpy(k.d, c.data(), k.len);
    xQueueSend(meshOut, &k, 0);
    book.ask.erase(book.ask.begin());
  }
  if (t - sweep > 5000) { sweep = t; for (mesh::Node& n : book.nodes) logMesh(n, t); }  // heard before the GPS was ready
  if (!changed) return;
  meshMarks.clear();
  for (const mesh::Node& n : book.nodes) if (n.placed()) {
    const mp::World w = mp::project(n.lat, n.lon);
    meshMarks.push_back({w.x, w.y, n.type, n.heard > 0, mp::plain(n.name.data(), n.name.size())});
  }
  mapChanged = true;
}

static std::string meshText() {
  if (!meshTarget) return "Not paired";
  if (meshLinked) return "Connected" + (book.self.empty() ? std::string() : ": " + mp::plain(book.self.data(), book.self.size()));
  if (!meshOn) return "Off. Your phone can have the node";
  return meshState == MESH_BAD_PIN ? "PIN refused, pair again" : meshState == MESH_ODD ? "Not a MeshCore node" : "Looking. Is the phone holding it?";
}

static ui::State state() {
  const uint32_t t = millis();
  ui::State s;
  s.gpsTalking = gpsTalking;
  s.fix = gps.usable(t);
  s.sats = gps.fix.sats;
  s.linked = linked;
  s.open = page != MAP_PAGE;
  s.sd = sdOk;
  s.driving = driving;
  s.confirmStop = driving && t < confirmUntil;
  s.follow = follow;
  s.mapFile = mapOk;
  s.battery = battery;
  s.charging = charging;
  s.mph = s.fix ? (int)(gps.fix.kmh * 0.6214f + 0.5f) : 0;
  s.wifi24 = count_[0]; s.wifi5 = count_[1]; s.ble = count_[2];
  s.saved = saved;
  s.seconds = (driveEnd - driveStart) / 1000;
  memcpy(s.feed, feed, sizeof(feed));
  memcpy(s.feedType, feedType, sizeof(feedType));
  const bool asked = t < pickedUntil;
  if (page == MAP_PAGE && (asked || s.fix)) {
    const double lat = asked ? mp::latitude(picked.y) : gps.fix.lat, lon = asked ? mp::longitude(picked.x) : gps.fix.lon;
    xSemaphoreTake(slotLock, portMAX_DELAY);
    if (turfOn && !turf.empty()) {
      const mp::Turf::Cell* c = turf.find(lat, lon);
      char n[16];
      if (c) snprintf(s.turf, sizeof(s.turf), "%s: %s found", turf.teams[c->team].name, ui::count(n, c->count));
      else snprintf(s.turf, sizeof(s.turf), "Nobody holds this square");
      s.turfColor = c ? turf.teams[c->team].color : 0x59636E;
    }
    xSemaphoreGive(slotLock);
  }
  if (liveOn) snprintf(s.live, sizeof(s.live), "live: %s", liveText().c_str());
  if (t < noteUntil) snprintf(s.note, sizeof(s.note), "%s", note);
  else if (radio < 0) snprintf(s.note, sizeof(s.note), "Radio chip did not start. Turn the Tab5 off and on");
  else if (driving && !s.sd) snprintf(s.note, sizeof(s.note), "SD card problem: not saving");
  else if (driving && !s.gpsTalking) snprintf(s.note, sizeof(s.note), "No GPS found: showing networks, not saving");
  else if (driving && !s.fix) snprintf(s.note, sizeof(s.note), "Waiting for GPS: not saving yet");
  else if (driving && !s.linked) snprintf(s.note, sizeof(s.note), "Looking for the bridge");
  return s;
}

static void drawMap(const ui::State& s) {
  static const std::vector<ui::MeshMark> noMarks;
  const mp::Pixels p = {(uint16_t*)mapCanvas.getBuffer(), ui::MAP_W, ui::H, ui::MAP_W};
  xSemaphoreTake(slotLock, portMAX_DELAY);
  updateNeeds();
  const int colors = look();
  auto find = [&](int z, uint32_t x, uint32_t y) -> const ui::Block* {
    Slot* old = nullptr;
    for (int i = 0; i < slotCount; ++i) {
      Slot& k = slots[i];
      if (k.ready && k.b.zoom == z && k.b.x == x && k.b.y == y) {
        if (k.theme == colors) { k.used = ++useClock; return &k.b; }
        old = &k;
      }
    }
    if (old) old->used = ++useClock;  // an older look until the new one is drawn
    return old ? &old->b : nullptr;
  };
  ui::map(mapCanvas, p, view, (colors & 1) ? mp::DAY : mp::NIGHT, find, route, points, pointCount, meshShow ? meshMarks : noMarks, haveMe, me, course, s);
  xSemaphoreGive(slotLock);
}

static const esp_partition_t* otherApp() {
  const esp_partition_t* p = esp_partition_find_first(ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_APP_OTA_0, nullptr);
  esp_app_desc_t d;
  return p && p != esp_ota_get_running_partition() && esp_ota_get_partition_description(p, &d) == ESP_OK ? p : nullptr;
}

static void setZoom(int z) {
  view.zoom = std::max(mp::MIN_ZOOM, std::min(mp::MAX_ZOOM, z));
  prefs.putInt("zoom", view.zoom);
  mapChanged = true;
}

static void keepBridge() {  // leaving the list without picking: the old one stays
  targetType = prefs.getUChar("type", 0);
  target = prefs.getULong64("bridge", 0);
}

// ---------------------------------------------------------------- online ----
// Fetching territory runs by itself after a restart, with Bluetooth and the map
// off, so that Wi-Fi never shares the radio chip with a drive.
extern const uint8_t caStart[] asm("_binary_x509_crt_bundle_start");
extern const uint8_t caEnd[] asm("_binary_x509_crt_bundle_end");
static std::vector<std::string> report;

enum Job { NO_JOB, GET_TURF, UPLOAD };
static const char* JOB_NAMES[] = {"", "Team territory", "Upload drives"};
static int job = NO_JOB;
static void goOnline(Job j) {
  prefs.putInt("job", j);
  savePlace();
  { Card lock; if (mapFile) mapFile.close(); SD.end(); }
  ESP.restart();
}

struct Settings { std::string ssid, pass, spotSsid, spotPass, key, wigleName, wigleToken; bool file = false; };
static Settings readSettings() {
  Settings c;
  Card lock;
  if (!sdOk || !SD.exists(CONFIG)) return c;
  File f = SD.open(CONFIG);
  c.file = f;
  while (f && f.available()) {
    String l = f.readStringUntil('\n');
    l.trim();
    std::string k, v;
    if (!mc::setting(std::string(l.c_str()), k, v)) continue;
    if (k == "ssid") c.ssid = v; else if (k == "pass") c.pass = v; else if (k == "wdg_key") c.key = v;
    else if (k == "hotspot_ssid") c.spotSsid = v; else if (k == "hotspot_pass") c.spotPass = v;
    else if (k == "wigle_name") c.wigleName = v; else if (k == "wigle_token") c.wigleToken = v;
  }
  if (f) f.close();
  return c;
}
static void tell(const std::string& s, bool same = false) {  // same: replaces the last line
  if (same && report.size()) report.back() = s;
  else { report.push_back(s); Serial.println(s.c_str()); }
  if (report.size() > 9) report.erase(report.begin());
  ui::online(mapCanvas, JOB_NAMES[job], report, false);
  show(mapCanvas, 0);
}
static bool buttonTapped() {
  static bool down = true;  // the tap that started this does not count
  lgfx::touch_point_t p;
  const bool now = lcd.getTouch(&p, 1) > 0, hit = now && !down && ui::row(7).has(p.x, p.y);
  down = now;
  return hit;
}

class Sink : public Stream {  // collects an answer in memory
 public:
  std::vector<char> data;
  std::function<bool(size_t)> progress;  // returns false to stop
  uint32_t shown = 0;
  bool stop = false;
  size_t write(uint8_t b) override { return write(&b, 1); }
  size_t write(const uint8_t* d, size_t n) override {
    if (stop || data.size() + n > 12000000) return 0;
    data.insert(data.end(), (const char*)d, (const char*)d + n);
    if (progress && millis() - shown > 500) { shown = millis(); stop = !progress(data.size()); }
    return n;
  }
  int available() override { return 0; }
  int read() override { return -1; }
  int peek() override { return -1; }
};

static int get(const std::string& path, const std::string& key, Sink& to) {
  NetworkClientSecure net;
  net.setCACertBundle(caStart, caEnd - caStart);  // checks it is really that site before sending the key
  HTTPClient http;
  http.setConnectTimeout(15000);
  http.setTimeout(30000);
  http.setReuse(false);
  http.setUserAgent(String("BiscuitManagerTab5/") + VERSION);
  if (!http.begin(net, (std::string("https://wdgwars.pl") + path).c_str())) return 0;
  http.addHeader("X-API-Key", key.c_str());
  http.addHeader("Accept", "application/json");
  int code = http.GET();
  if (code == 200 && http.writeToStream(&to) < 0) code = -99;
  http.end();
  return code;
}

// Joins Wi-Fi for a job: home first, then the hotspot. Tells what went wrong.
static bool goJoin(const Settings& c) {
  std::vector<std::pair<std::string, std::string>> nets;
  if (!c.ssid.empty()) nets.push_back({c.ssid, c.pass});
  if (!c.spotSsid.empty()) nets.push_back({c.spotSsid, c.spotPass});
  WiFi.mode(WIFI_STA);
  bool on = false;
  for (const auto& n : nets) {
    tell("Joining " + mp::plain(n.first.data(), n.first.size()));
    WiFi.begin(n.first.c_str(), n.second.c_str());
    for (const uint32_t t = millis(); !(on = WiFi.status() == WL_CONNECTED) && millis() - t < 25000; delay(50))
      if (buttonTapped()) { tell("Cancelled"); return false; }
    if (on) break;
    WiFi.disconnect();
    delay(300);
  }
  if (!on) { tell("Could not join. Check the name and password,"); tell("and that it is a 2.4 GHz network."); return false; }
  configTzTime(ZONE, "pool.ntp.org", "time.google.com");  // certificates need the date
  for (const uint32_t t = millis(); time(nullptr) < 1700000000; delay(50)) {
    if (buttonTapped()) { tell("Cancelled"); return false; }
    if (millis() - t > 20000) { tell("Joined, but could not get the time"); return false; }
  }
  return true;
}
// Says exactly which lines of config.txt are missing.
static bool complete(const Settings& c, bool wigleWillDo) {
  std::string need;
  if (c.ssid.empty() && c.spotSsid.empty()) need += " ssid";
  if (c.key.empty() && !(wigleWillDo && !c.wigleName.empty() && !c.wigleToken.empty())) need += " wdg_key";
  if (need.empty()) return true;
  if (!c.file) {
    File f = SD.open(CONFIG, FILE_WRITE);
    if (f) {
      f.print("# Anyone holding this card can read these, so keep it safe.\n"
              "# Home Wi-Fi, 2.4 GHz.\nssid=\npass=\n"
              "# Phone hotspot, for live territory while driving. 2.4 GHz.\nhotspot_ssid=\nhotspot_pass=\n"
              "# From your profile page on wdgwars.pl\nwdg_key=\n"
              "# From wigle.net/account: API Name and API Token\nwigle_name=\nwigle_token=\n");
      f.close();
    }
    tell("There was no config.txt, so I made an empty one");
    tell("in the card's biscuit folder.");
  } else tell("config.txt was found, but something is missing.");
  tell("Fill in:" + need);
  return false;
}

static void fetchTurf() {
  if (!sdOk) { tell("No SD card"); return; }
  const Settings conf = readSettings();
  if (!complete(conf, false)) return;
  const std::string& key = conf.key;
  File f;
  // The area the map covers, at most 8 by 8 degrees.
  double box[4] = {-87.7, 24.35, -79.9, 31.1};
  mapFile = SD.open(MAP);
  mp::File m;
  m.read = readMap;
  m.inflate = unpack;
  if (mapFile && m.open() && m.east - m.west <= 8 && m.north - m.south <= 8) { box[0] = m.west; box[1] = m.south; box[2] = m.east; box[3] = m.north; }
  if (mapFile) mapFile.close();

  if (!goJoin(conf)) return;
  tell("Asking WDGWars");
  Sink all;
  all.progress = [](size_t n) { tell("Downloading: " + std::to_string(n / 1024) + " KB", true); return !buttonTapped(); };
  char path[140];
  snprintf(path, sizeof(path), "/api/member-territories?compact=1&slim=1&zoom=8&bbox=%.2f,%.2f,%.2f,%.2f", box[0], box[1], box[2], box[3]);
  const int code = get(path, key, all);
  Serial.printf("WDGWars answered %d, %u bytes\n", code, (unsigned)all.data.size());
  if (all.stop) { tell("Cancelled"); return; }
  if (code != 200) {
    tell(code == 401 || code == 403 ? std::string("WDGWars refused the key") : code == 429 ? std::string("WDGWars says wait. Try again later")
         : code <= 0 ? std::string("No full answer from WDGWars. Try again") : "WDGWars answered with error " + std::to_string(code));
    return;
  }
  static mp::Turf t;
  if (const char* wrong = t.parse(all.data.data(), all.data.size())) { tell(wrong); return; }
  if (t.empty()) { tell("No team holds anything here. Kept the old data."); return; }
  Sink me;  // which team is yours? Not knowing is fine.
  if (get("/api/me", key, me) == 200) {
    mp::Json j(me.data.data(), me.data.size());
    j.object([&](const std::string& k) { if (k == "gang_id") t.mine = (uint32_t)std::max(0.0, j.number()); else j.skip(); });
  }
  static const char* TEMP = "/biscuit/territory.tmp";
  const std::string bytes = t.save();
  f = SD.open(TEMP, FILE_WRITE);
  bool ok = f && f.write((const uint8_t*)bytes.data(), bytes.size()) == bytes.size();
  if (f) f.close();
  if (ok) { SD.remove(TURF); ok = SD.rename(TEMP, TURF); }
  if (!ok) { tell("Could not save it on the card"); return; }
  char n[16];
  tell(std::string("Saved ") + ui::count(n, t.cells.size()) + " squares held by " + std::to_string(t.teams.size()) + " teams");
  if (t.mine) {
    size_t own = 0;
    for (const auto& c : t.cells) own += t.teams[c.team].id == t.mine;
    tell(std::string("Your team holds ") + ui::count(n, own) + " of them");
  }
  prefs.putBool("turf", true);
}

// Sends one file as a form. Returns the HTTP status, 0 for no answer, -1 if cancelled.
static int post(const char* host, const char* path, const std::string& auth, const std::string& file, const std::string& label, std::string& body) {
  File f = SD.open(file.c_str());
  if (!f) return 0;
  const size_t size = f.size();
  const std::string name = file.substr(file.rfind('/') + 1), mark = "----BiscuitManagerTab5c41a";
  const std::string head = "--" + mark + "\r\nContent-Disposition: form-data; name=\"file\"; filename=\"" + name + "\"\r\nContent-Type: text/csv\r\n\r\n";
  const std::string tail = "\r\n--" + mark + "--\r\n";
  NetworkClientSecure net;
  net.setCACertBundle(caStart, caEnd - caStart);
  net.setTimeout(20000);
  if (!net.connect(host, 443)) { f.close(); return 0; }
  const std::string req = std::string("POST ") + path + " HTTP/1.1\r\nHost: " + host + "\r\nUser-Agent: BiscuitManagerTab5/" + VERSION +
                          "\r\nAccept: application/json\r\n" + auth + "\r\nContent-Type: multipart/form-data; boundary=" + mark +
                          "\r\nContent-Length: " + std::to_string(head.size() + size + tail.size()) + "\r\nConnection: close\r\n\r\n";
  auto put = [&](const uint8_t* d, size_t n) {
    const uint32_t from = millis();
    while (n) {
      const size_t w = net.write(d, n);
      d += w;
      n -= w;
      if (!w) { if (!net.connected() || millis() - from > 20000) return false; delay(10); }
    }
    return true;
  };
  bool ok = put((const uint8_t*)req.data(), req.size()) && put((const uint8_t*)head.data(), head.size());
  static uint8_t buf[4096];
  uint32_t shown = 0;
  for (size_t sent = 0; ok && sent < size;) {
    const size_t n = f.read(buf, std::min(sizeof(buf), size - sent));
    if (!n || !put(buf, n)) { ok = false; break; }
    sent += n;
    if (millis() - shown > 400) { shown = millis(); tell(label + ": " + std::to_string(sent * 100ull / size) + "%", true); }
    if (buttonTapped()) { f.close(); net.stop(); return -1; }
  }
  f.close();
  if (ok) ok = put((const uint8_t*)tail.data(), tail.size());
  tell(label + ": waiting for the answer", true);
  std::string r;
  for (const uint32_t from = millis(); millis() - from < 60000 && r.size() < 3000;) {
    if (net.available()) r += (char)net.read();
    else if (!net.connected()) break;
    else delay(10);
  }
  net.stop();
  const size_t cut = r.find("\r\n\r\n");
  body = cut == std::string::npos ? "" : r.substr(cut + 4);
  return mc::httpStatus(r);
}

struct DriveFile { std::string name; uint32_t size; };
static std::vector<DriveFile> listDrives() {  // newest first
  std::vector<DriveFile> v;
  Card lock;
  File dir = sdOk ? SD.open(DIR) : File();
  while (File f = dir ? dir.openNextFile() : File()) {
    const std::string n = f.name(), base = n.substr(n.rfind('/') + 1);  // npos + 1 is 0
    if (base.compare(0, 6, "drive_") == 0 && base.size() > 4 && base.compare(base.size() - 4, 4, ".csv") == 0 && f.size() > 400) v.push_back({base, (uint32_t)f.size()});
    f.close();
  }
  std::sort(v.begin(), v.end(), [](const DriveFile& a, const DriveFile& b) { return a.name > b.name; });
  return v;
}

// Mesh nodes go in a signed envelope, as the other MeshCore tools send them.
static std::string hmacHex(const std::string& key, const std::string& text) {
  uint8_t h[32];
  if (mbedtls_md_hmac(mbedtls_md_info_from_type(MBEDTLS_MD_SHA256), (const uint8_t*)key.data(), key.size(), (const uint8_t*)text.data(), text.size(), h)) return "";
  char b[3];
  std::string s;
  for (uint8_t x : h) { snprintf(b, sizeof(b), "%02x", x); s += b; }
  return s;
}
static uint32_t meshWaiting() {  // bytes of the log not sent yet
  Card lock;
  File f = sdOk && SD.exists(MESH_LOG) ? SD.open(MESH_LOG) : File();
  const uint32_t size = f ? f.size() : 0, sent = prefs.getUInt("meshsent", 0);
  if (f) f.close();
  return size > sent ? size - sent : size < sent ? size : 0;
}
static void uploadMesh(const std::string& key) {
  File f = SD.open(MESH_LOG);
  if (!f) return;
  const uint32_t size = f.size(), sent = prefs.getUInt("meshsent", 0);
  if (sent <= size) f.seek(sent);
  mesh::Upload up;
  std::string line;
  std::vector<std::string> parts;
  while (f.available()) {
    const char c = (char)f.read();
    if (c != '\n') { if (line.size() < 400) line += c; continue; }
    rc::split(line, parts);
    up.add(parts);
    line.clear();
  }
  f.close();
  if (!up.size()) { prefs.putUInt("meshsent", size); tell("Mesh nodes: none of the new ones share a position"); return; }
  int added = 0, known = 0, refused = 0;
  for (size_t from = 0; from < up.size(); from += 200) {
    tell("WDGWars, mesh nodes: sending " + std::to_string(up.size()), from > 0);
    const std::string json = up.json(from, 200), data = base64::encode((const uint8_t*)json.data(), json.size()).c_str();
    char nonce[17];
    snprintf(nonce, sizeof(nonce), "%08lx%08lx", (unsigned long)esp_random(), (unsigned long)esp_random());
    const std::string body = "{\"data\":\"" + data + "\",\"nonce\":\"" + nonce + "\",\"sig\":\"" + hmacHex(key, nonce + data) + "\"}";
    NetworkClientSecure net;
    net.setCACertBundle(caStart, caEnd - caStart);
    HTTPClient http;
    http.setTimeout(30000);
    http.setUserAgent((std::string("BiscuitManagerTab5/") + VERSION).c_str());
    int code = 0;
    std::string answer;
    if (http.begin(net, "https://wdgwars.pl/api/upload/")) {
      http.addHeader("Content-Type", "application/json");
      http.addHeader("Accept", "application/json");
      http.addHeader("X-API-Key", key.c_str());
      code = http.POST((uint8_t*)body.data(), body.size());
      if (code > 0) answer = http.getString().c_str();
      http.end();
    }
    Serial.printf("Mesh upload answered %d: %.300s\n", code, answer.c_str());
    if (code < 200 || code > 299) {
      tell(code == 401 || code == 403 ? "WDGWars refused the key for mesh nodes" : code == 429 ? "WDGWars says wait. Try again later"
           : code <= 0 ? "WDGWars did not answer" : "Mesh nodes: WDGWars answered with error " + std::to_string(code), true);
      return;  // kept, and sent again next time
    }
    auto number = [&](const char* name) { const size_t at = answer.find(name); return at == std::string::npos ? 0 : atoi(answer.c_str() + at + strlen(name)); };
    added += number("\"meshcore_imported\":");
    known += number("\"meshcore_already_seen\":");
    refused += number("\"meshcore_rejected\":");
  }
  prefs.putUInt("meshsent", size);
  tell("Mesh nodes: " + std::to_string(added) + " new, " + std::to_string(known) + " already known" + (refused ? ", " + std::to_string(refused) + " refused" : ""), true);
}

static void uploadAll() {
  static const char* SENT = "/biscuit/uploaded.txt";  // the same list the Cardputer keeps
  if (!sdOk) { tell("No SD card"); return; }
  const Settings conf = readSettings();
  if (!complete(conf, true)) return;
  std::vector<DriveFile> files = listDrives();
  std::reverse(files.begin(), files.end());
  std::vector<std::string> done;
  if (SD.exists(SENT)) {
    File f = SD.open(SENT);
    while (f && f.available()) { String l = f.readStringUntil('\n'); l.trim(); done.emplace_back(l.c_str()); }
    if (f) f.close();
  }
  auto isNew = [&](const char* id, const DriveFile& f) { return std::find(done.begin(), done.end(), std::string(id) + " " + f.name) == done.end(); };
  const bool wdg = !conf.key.empty(), wigle = !conf.wigleName.empty() && !conf.wigleToken.empty();
  size_t todo = 0;
  for (const DriveFile& f : files) todo += (wdg && isNew("wdg", f)) + (wigle && isNew("wigle", f));
  const bool nodes = wdg && meshWaiting() > 0;
  if (!todo && nodes) { if (goJoin(conf)) uploadMesh(conf.key); return; }
  if (!todo) { tell(files.empty() ? "No drives on this card" : "Everything is uploaded already"); return; }
  if (!goJoin(conf)) return;
  int sent = 0;
  bool failed = false;
  auto service = [&](const char* id, const char* label, const char* host, const char* path, const std::string& auth) {
    for (const DriveFile& f : files) {
      if (!isNew(id, f)) continue;
      const std::string what = std::string(label) + ", " + driveTitle(f.name);
      tell(what + ": 0%");
      std::string body;
      const int code = post(host, path, auth, std::string(DIR) + "/" + f.name, what, body);
      Serial.printf("%s answered %d: %.200s\n", label, code, body.c_str());
      if (code == -1) return false;
      const bool ok = !strcmp(id, "wdg") ? code == 200 || code == 201 || code == 202 || code == 409
                                         : code == 200 && body.find("\"success\":true") != std::string::npos;
      if (ok) {
        ++sent;
        tell(what + ": sent", true);
        File m = SD.open(SENT, FILE_APPEND);
        if (m) { m.println((std::string(id) + " " + f.name).c_str()); m.close(); }
        continue;
      }
      failed = true;
      tell(std::string(label) + (code == 401 || code == 403 ? " refused the key" : code == 429 ? " says wait. Try again later"
                                 : code == 0 ? " did not answer" : " answered with error " + std::to_string(code)), true);
      break;  // the rest would most likely fail the same way
    }
    return true;
  };
  bool go = true;
  if (wdg) go = service("wdg", "WDGWars", "wdgwars.pl", "/api/v2/upload-csv", "X-API-Key: " + conf.key);
  if (go && wigle) go = service("wigle", "WiGLE", "api.wigle.net", "/api/v2/file/upload",
                                std::string("Authorization: Basic ") + base64::encode(String((conf.wigleName + ":" + conf.wigleToken).c_str())).c_str());
  if (go && nodes) uploadMesh(conf.key);
  tell(!go ? std::string("Cancelled") : std::to_string(sent) + (sent == 1 ? " upload done" : " uploads done") + (failed ? ", the rest did not go" : ""));
}

// ------------------------------------------------------- live territory -----
// Over a phone hotspot: asks for the ground around you every five minutes.
enum { LIVE_OFF, LIVE_JOINING, LIVE_GOOD, LIVE_NO_WIFI, LIVE_NO_ANSWER, LIVE_BAD_KEY, LIVE_NO_SETTINGS };
static std::atomic<int> liveState{LIVE_OFF};
static std::atomic<uint32_t> liveAt{0};
static double livePlace[2] = {0, 0};  // guarded by foundLock

static void liveTask(void*) {
  static const uint32_t EVERY = 300000;
  bool started = false, clock = false;
  double from[2] = {999, 999};
  for (;;) {
    delay(1000);
    if (!liveOn) {
      if (started) { WiFi.disconnect(); started = false; }  // the link to the radio chip stays up for Bluetooth
      liveState = LIVE_OFF;
      from[0] = 999;
      continue;
    }
    double at[2];
    portENTER_CRITICAL(&foundLock);
    memcpy(at, livePlace, sizeof(at));
    portEXIT_CRITICAL(&foundLock);
    if (radio != 1 || !sdOk || !at[0] || fresh_.load()) continue;
    const bool moved = fabs(at[0] - from[0]) > 0.25 || fabs(at[1] - from[1]) > 0.25;
    if (!moved && millis() - liveAt < EVERY) continue;
    const Settings c = readSettings();
    if (c.key.empty() || (c.spotSsid.empty() && c.ssid.empty())) { liveState = LIVE_NO_SETTINGS; delay(20000); continue; }
    if (WiFi.status() != WL_CONNECTED) {
      if (liveState != LIVE_GOOD) liveState = LIVE_JOINING;
      WiFi.mode(WIFI_STA);
      WiFi.setAutoReconnect(false);  // a lost hotspot must not keep the radio busy
      started = true;
      const std::pair<std::string, std::string> nets[2] = {{c.spotSsid, c.spotPass}, {c.ssid, c.pass}};
      for (const auto& n : nets) {
        if (n.first.empty() || WiFi.status() == WL_CONNECTED) continue;
        WiFi.begin(n.first.c_str(), n.second.c_str());
        for (int i = 0; i < 150 && liveOn && WiFi.status() != WL_CONNECTED; ++i) delay(100);
        if (WiFi.status() != WL_CONNECTED) { WiFi.disconnect(); delay(300); }
      }
      if (WiFi.status() != WL_CONNECTED) { liveState = LIVE_NO_WIFI; for (int i = 0; i < 45 && liveOn; ++i) delay(1000); continue; }
    }
    if (!clock) {
      configTzTime(ZONE, "pool.ntp.org", "time.google.com");
      for (int i = 0; i < 100 && time(nullptr) < 1700000000; ++i) delay(100);
      clock = time(nullptr) > 1700000000;
      if (!clock) { liveState = LIVE_NO_ANSWER; continue; }
    }
    Fresh* n = new Fresh();
    n->west = at[1] - 0.6; n->east = at[1] + 0.6; n->south = at[0] - 0.5; n->north = at[0] + 0.5;
    char path[140];
    snprintf(path, sizeof(path), "/api/member-territories?compact=1&slim=1&zoom=8&bbox=%.2f,%.2f,%.2f,%.2f", n->west, n->south, n->east, n->north);
    Sink all;
    const int code = get(path, c.key, all);
    const char* wrong = code == 200 ? n->turf.parse(all.data.data(), all.data.size()) : "no answer";
    Serial.printf("Live territory: %d, %u bytes, %s\n", code, (unsigned)all.data.size(), wrong ? wrong : "good");
    if (wrong) {
      delete n;
      liveState = code == 401 || code == 403 ? LIVE_BAD_KEY : LIVE_NO_ANSWER;
      for (int i = 0; i < (code == 401 || code == 403 || code == 429 ? 600 : 60) && liveOn; ++i) delay(1000);
      continue;
    }
    from[0] = at[0]; from[1] = at[1];
    liveAt = millis();
    liveState = LIVE_GOOD;
    fresh_ = n;  // the map task takes it from here
  }
}
static std::string liveText() {
  switch (liveState.load()) {
    case LIVE_JOINING: return "joining";
    case LIVE_GOOD: { const uint32_t m = (millis() - liveAt) / 60000; return m ? std::to_string(m) + " min ago" : std::string("just now"); }
    case LIVE_NO_WIFI: return "no hotspot";
    case LIVE_NO_ANSWER: return "no answer";
    case LIVE_BAD_KEY: return "key refused";
    case LIVE_NO_SETTINGS: return "fill in config.txt";
    default: return "starting";
  }
}

static std::vector<DriveFile> drives;
static size_t drivesTop = 0;

static void filterRecap() {
  recapView.shown.clear();
  recapView.top = 0;
  for (uint32_t i = 0; i < recap.entries.size(); ++i) if (ui::passes(recap.entries[i], recapView.filter)) recapView.shown.push_back(i);
}
static bool inside(const ui::Rect& r, int x, int y) { return x >= r.x && y >= r.y && x < r.x + r.w && y < r.y + r.h; }

static void tapDrives(int x, int y) {
  static const size_t N = 7;
  for (int i = 0; i < (int)N; ++i)
    if (inside(ui::row(i), x, y) && drivesTop + i < drives.size()) {
      const DriveFile& d = drives[drivesTop + i];
      openRecap({std::string(DIR) + "/" + d.name}, driveTitle(d.name));
      return;
    }
  for (int i = 0; i < 3; ++i) if (inside(ui::foot(i, 3), x, y)) {
    if (i == 0) drivesTop = drivesTop > N ? drivesTop - N : 0;
    else if (i == 1) { if (drivesTop + N < drives.size()) drivesTop += N; }
    else page = MAP_PAGE;
  }
}
static void tapRecap(int x, int y) {
  int hit = -1;
  for (int i = 0; i < 5; ++i) if (inside(ui::foot(i, 5), x, y)) hit = i;
  if (hit == 4) { page = MAP_PAGE; return; }
  if (recapState != READY) return;
  if (hit >= 0 && hit < 3) { recapView.tab = hit; if (hit == 2 && recapView.shown.empty()) filterRecap(); return; }
  if (hit == 3) {
    if (driving || recapPoints.empty()) return;
    pointCount = std::min(recapPoints.size(), POINTS_MAX);
    if (points) memcpy(points, recapPoints.data(), pointCount * sizeof(ui::Point)); else pointCount = 0;
    route = recapRoute;
    // Fit the whole drive on the screen.
    uint32_t x0 = UINT32_MAX, y0 = UINT32_MAX, x1 = 0, y1 = 0;
    for (const ui::Point& p : recapPoints) { x0 = std::min(x0, p.x); x1 = std::max(x1, p.x); y0 = std::min(y0, p.y); y1 = std::max(y1, p.y); }
    view.at.x = x0 + (x1 - x0) / 2;
    view.at.y = y0 + (y1 - y0) / 2;
    view.zoom = 16;
    while (view.zoom > mp::MIN_ZOOM && ((x1 - x0) >> mp::shift(view.zoom) > 860 || (y1 - y0) >> mp::shift(view.zoom) > 620)) --view.zoom;
    follow = false;
    page = MAP_PAGE;
    say("Showing " + (recapView.title.compare(0, 7, "Recap: ") ? recapView.title : recapView.title.substr(7)));
    return;
  }
  if (recapView.tab != 2) return;
  if (inside(ui::FILTER, x, y)) { recapView.filter = (recapView.filter + 1) % 5; filterRecap(); }
  else if (inside(ui::UP, x, y)) recapView.top = recapView.top > ui::LIST_ROWS ? recapView.top - ui::LIST_ROWS : 0;
  else if (inside(ui::DOWN, x, y) && recapView.top + ui::LIST_ROWS < recapView.shown.size()) recapView.top += ui::LIST_ROWS;
}

static std::vector<MeshFound> meshChoices;
static std::string pin;
static void openMeshPair() {
  meshOn = false;  // let go of a connected node, so it can be found
  meshLooking = true;
  page = MESH_PAIR_PAGE;
}
static void setMesh(bool on) { meshOn = on; prefs.putBool("mesh", on); }
static void leaveMeshPages() { meshLooking = false; if (page == MESH_PAIR_PAGE || page == PIN_PAGE) meshOn = prefs.getBool("mesh", false); }
static void tapMesh(int x, int y) {
  if (page == PIN_PAGE) {
    for (int i = 0; i < 12; ++i) if (inside(ui::key(i), x, y)) {
      if (i == 9) { if (pin.size()) pin.pop_back(); }
      else if (i == 11) {
        if (pin.size() != 6) return;
        meshPin = (uint32_t)atoi(pin.c_str());
        const NimBLEAddress a(meshTarget.load(), meshType.load());
        if (radio > 0 && NimBLEDevice::isBonded(a)) NimBLEDevice::deleteBond(a);  // start over with this PIN
        prefs.putULong64("meshnode", meshTarget);
        prefs.putUChar("meshtype", meshType);
        meshState = MESH_OK;
        setMesh(true);
        page = MESH_PAGE;
      } else if (pin.size() < 6) pin += (char)('0' + (i == 10 ? 0 : i + 1));
    }
    return;
  }
  int hit = -1;
  for (int i = 0; i < 8; ++i) if (inside(ui::row(i), x, y)) hit = i;
  if (page == MESH_PAIR_PAGE) {
    if (hit >= 0 && hit < (int)meshChoices.size()) {
      meshTarget = meshChoices[hit].addr;
      meshType = meshChoices[hit].type;
      meshLooking = false;
      pin.clear();
      page = PIN_PAGE;
    } else if (hit == (int)std::max<size_t>(meshChoices.size(), 1)) { leaveMeshPages(); page = MESH_PAGE; }
    return;
  }
  if (hit == 0) { if (meshTarget) { if (!meshOn) meshState = MESH_OK; setMesh(!meshOn); } else openMeshPair(); }
  else if (hit == 1) openMeshPair();
  else if (hit == 2) { meshShow = !meshShow; prefs.putBool("meshshow", meshShow); }
  else if (hit == 7) page = MAP_PAGE;
}
static void drawMesh() {
  std::vector<std::pair<std::string, std::string>> rows;
  if (page == PIN_PAGE) { ui::pinPad(mapCanvas, pin); return; }
  if (page == MESH_PAIR_PAGE) {
    meshChoices.clear();
    portENTER_CRITICAL(&foundLock);
    MeshFound f[6];
    memcpy(f, meshFound, sizeof(f));
    portEXIT_CRITICAL(&foundLock);
    for (const MeshFound& x : f) if (x.addr && millis() - x.at < 8000) meshChoices.push_back(x);
    std::sort(meshChoices.begin(), meshChoices.end(), [](const MeshFound& a, const MeshFound& b) { return a.addr < b.addr; });
    if (meshChoices.size() > 5) meshChoices.resize(5);
    for (const MeshFound& x : meshChoices) rows.push_back({x.name[0] ? x.name : NimBLEAddress(x.addr, x.type).toString(), std::to_string(x.rssi) + " dBm"});
    if (meshChoices.empty()) rows.push_back({"Looking for MeshCore nodes...", ""});
    rows.push_back({"Cancel", ""});
    ui::page(mapCanvas, "Pick your MeshCore node", rows, "Not in the list? Your phone has it. Turn the phone's Bluetooth off for a moment.");
    return;
  }
  rows = {{"Connection", meshText()}, {"Pair a node", meshTarget ? NimBLEAddress(meshTarget.load(), meshType.load()).toString() : "None"}, {"Show on the map", meshShow ? "On" : "Off"},
          {"Nodes", std::to_string(book.nodes.size()) + " known, " + std::to_string(meshMarks.size()) + " with a place, " + std::to_string(book.heardCount()) + " heard"}};
  std::vector<const mesh::Node*> last;
  for (const mesh::Node& n : book.nodes) if (n.heard) last.push_back(&n);
  std::sort(last.begin(), last.end(), [](const mesh::Node* a, const mesh::Node* b) { return a->heardAt > b->heardAt; });
  for (size_t i = 0; i < 3; ++i) {
    if (i >= last.size()) { rows.push_back({i || !last.empty() ? "" : "Nothing heard yet", ""}); continue; }
    const mesh::Node& n = *last[i];
    const uint32_t min = (millis() - n.heardAt) / 60000;
    std::string name = n.name.empty() ? n.id() : mp::plain(n.name.data(), n.name.size());
    if (name.size() > 24) name.resize(24);
    rows.push_back({name, (n.rssi ? std::to_string(n.rssi) + " dBm, " : std::string()) + (min ? std::to_string(min) + " min ago" : "just now")});
  }
  rows.push_back({"Close", ""});
  ui::page(mapCanvas, "MeshCore", rows, "Heard nodes that share a place go to WDGWars with Upload drives.");
}

static void tapPage(int x, int y) {
  if (page == MESH_PAGE || page == MESH_PAIR_PAGE || page == PIN_PAGE) { tapMesh(x, y); return; }
  if (page == DRIVES_PAGE) { tapDrives(x, y); return; }
  if (page == RECAP_PAGE) { tapRecap(x, y); return; }

  int hit = -1;
  if (page == PAIR_PAGE) { for (int i = 0; i < 8; ++i) if (inside(ui::row(i), x, y)) hit = i; }
  else for (int i = 0; i < 12; ++i) if (inside(ui::cell(i), x, y)) hit = i;
  if (hit < 0) return;
  if (page == PAIR_PAGE) {
    if (hit < (int)choices.size()) {
      const Found f = choices[hit];
      targetType = f.type;
      target = f.addr;
      prefs.putULong64("bridge", f.addr);
      prefs.putUChar("type", f.type);
      say("Paired. Connecting...");
      page = MAP_PAGE;
    } else if (hit == (int)std::max<size_t>(choices.size(), 1)) {
      keepBridge();
      page = MAP_PAGE;
    }
    return;
  }
  if (hit == 0 && !driving) { target = 0; page = PAIR_PAGE; }  // lets go of the bridge, so it can be found again
  else if (hit == 1) { autoStart = !autoStart; prefs.putBool("auto", autoStart); }
  else if (hit == 2) { level = (level + 1) % 4; prefs.putInt("light", level); lcd.setBrightness(LEVELS[level]); }
  else if (hit == 3) {
    xSemaphoreTake(slotLock, portMAX_DELAY);
    theme = !theme;
    xSemaphoreGive(slotLock);
    prefs.putInt("theme", theme);
  } else if (hit == 4) {
    xSemaphoreTake(slotLock, portMAX_DELAY);
    turfOn = !turfOn;
    xSemaphoreGive(slotLock);
    prefs.putBool("turf", turfOn);
  } else if (hit == 5) {
    liveOn = !liveOn;
    prefs.putBool("live", liveOn);
  } else if (hit == 6 && !driving) goOnline(GET_TURF);
  else if (hit == 7 && !driving) goOnline(UPLOAD);
  else if (hit == 8) { drives = listDrives(); drivesTop = 0; page = DRIVES_PAGE; }
  else if (hit == 9) { if (recapState != NOTHING) page = RECAP_PAGE; }
  else if (hit == 10 && !driving) {
    const esp_partition_t* p = otherApp();
    if (p && esp_ota_set_boot_partition(p) == ESP_OK) {  // checks the whole app first
      savePlace();
      { Card lock; if (mapFile) mapFile.close(); SD.end(); }
      ESP.restart();
    }
    say("SquachWatch was not found");
    page = MAP_PAGE;
  } else if (hit == 11) page = MESH_PAGE;
}

static void drawPage() {
  if (page == MESH_PAGE || page == MESH_PAIR_PAGE || page == PIN_PAGE) { drawMesh(); return; }
  std::vector<std::pair<std::string, std::string>> rows;
  if (page == MENU_PAGE) {
    const uint64_t a = target;
    rows = {{"Pair bridge", a ? NimBLEAddress(a, targetType.load()).toString() : "None"},
            {"Start by itself", autoStart ? "On" : "Off"},
            {"Brightness", LEVEL_NAMES[level]},
            {"Map colors", theme ? "Day" : "Night"},
            {"Team territory", turf.empty() ? "None yet" : turfOn ? "On" : "Off"},
            {"Live territory", liveOn ? "On: " + liveText() : "Off. Uses the hotspot in config.txt"},
            {"Get new territory", driving ? "Stop the drive first" : turf.empty() ? "Needs Wi-Fi" : std::string("Have ") + std::string(turf.through).substr(0, 16)},
            {"Upload drives", driving ? "Stop the drive first" : "Also mesh nodes. To WDGWars and WiGLE"},
            {"Saved drives", "Recaps and maps"},
            {"Last recap", recapState == NOTHING ? "None yet" : recapView.title},
            {"Back to SquachWatch", driving ? "Stop the drive first" : otherApp() ? "" : "Not found"},
            {"MeshCore", meshText()}};
    ui::menu(mapCanvas, rows, (std::string("Biscuit Manager for Tab5 ") + VERSION + ". Unofficial.").c_str());
    return;
  }
  if (page == DRIVES_PAGE) {
    char t[32];
    for (size_t i = drivesTop; i < drives.size() && i < drivesTop + 7; ++i) {
      snprintf(t, sizeof(t), "%.1f MB", drives[i].size / 1e6);
      rows.push_back({driveTitle(drives[i].name), t});
    }
    ui::page(mapCanvas, drives.empty() ? "No saved drives" : "Saved drives", rows, "");
    ui::feet(mapCanvas, {"NEWER", "OLDER", "CLOSE"});
    return;
  }
  if (page == RECAP_PAGE) {
    if (recapState == READY) {
      recapView.turf = recapTurf;
      recapView.canMap = !driving;
      ui::recap(mapCanvas, recap, recapView);
    } else {
      ui::page(mapCanvas, recapView.title.c_str(), {{"Reading the drive", std::to_string(recapPercent.load()) + "%"}}, "");
      ui::feet(mapCanvas, {"", "", "", "", "CLOSE"});
    }
    return;
  }
  Found f[8];
  portENTER_CRITICAL(&foundLock);
  memcpy(f, found, sizeof(f));
  portEXIT_CRITICAL(&foundLock);
  choices.clear();
  for (const Found& x : f) if (x.addr && millis() - x.at < 6000) choices.push_back(x);
  std::sort(choices.begin(), choices.end(), [](const Found& a, const Found& b) { return a.addr < b.addr; });  // rows stay put
  if (choices.size() > 5) choices.resize(5);
  for (const Found& x : choices) rows.push_back({NimBLEAddress(x.addr, x.type).toString(), std::to_string(x.rssi) + " dBm"});
  if (choices.empty()) rows.push_back({"Looking for bridges...", ""});
  rows.push_back({"Cancel", ""});
  ui::page(mapCanvas, "Pick your bridge", rows, "Nodes show up too. The bridge has the address you used before. Close the phone app first.");
}

static void tap(int x, int y) {
  const uint32_t t = millis();
  if (ui::START.has(x, y)) {
    if (!driving) { page = MAP_PAGE; startDrive(); }
    else if (t < confirmUntil) { confirmUntil = 0; stopDrive(); }
    else confirmUntil = t + 3000;
  } else if (ui::MENU.has(x, y)) {
    if (page == PAIR_PAGE) keepBridge();
    if (page == PIN_PAGE) { meshTarget = prefs.getULong64("meshnode", 0); meshType = prefs.getUChar("meshtype", 0); }
    leaveMeshPages();
    page = page == MAP_PAGE ? MENU_PAGE : MAP_PAGE;
  }
  else if (x >= ui::MAP_W) return;
  else if (page != MAP_PAGE) tapPage(x, y);
  else if (ui::ZOOM_IN.has(x, y)) setZoom(view.zoom + 1);
  else if (ui::ZOOM_OUT.has(x, y)) setZoom(view.zoom - 1);
  else if (!follow && ui::CENTER.has(x, y)) follow = true;
  else {  // who holds the ground under the finger?
    picked.x = view.at.x + (uint32_t)((int32_t)(x - ui::MAP_W / 2) * (1 << mp::shift(view.zoom)));
    picked.y = view.at.y + (uint32_t)((int32_t)(y - ui::H / 2) * (1 << mp::shift(view.zoom)));
    pickedUntil = t + 8000;
  }
  mapChanged = true;
}

static void readTouch() {
  static bool down = false, moved = false;
  static int x0 = 0, y0 = 0, lx = 0, ly = 0;
  lgfx::touch_point_t p;
  const bool now = lcd.getTouch(&p, 1) > 0;
  const uint32_t t = millis();
  if (now) {
    touchedAt = t;
    if (!down) { x0 = lx = p.x; y0 = ly = p.y; moved = false; }
    else if (page == MAP_PAGE && x0 < ui::MAP_W && !ui::ZOOM_IN.has(x0, y0) && !ui::ZOOM_OUT.has(x0, y0)) {
      if (abs(p.x - x0) + abs(p.y - y0) > 24) moved = true;
      if (moved) {
        follow = false;
        view.at.x -= (int32_t)(p.x - lx) * (1 << mp::shift(view.zoom));
        view.at.y -= (int32_t)(p.y - ly) * (1 << mp::shift(view.zoom));
        lx = p.x; ly = p.y;
        mapChanged = true;
      }
    }
  } else if (down && !moved) tap(x0, y0);
  down = now;
  if (!follow && driving && !now && t - touchedAt > 45000) { follow = true; mapChanged = true; }
}

static void readBattery() {
  uint8_t v[2], i[2];
  if (!lgfx::i2c::readRegister(I2C, POWER_CHIP, 0x02, v, 2, 400000).has_value() ||
      !lgfx::i2c::readRegister(I2C, POWER_CHIP, 0x01, i, 2, 400000).has_value()) { battery = -1; return; }
  static float mv = 0, ma = 0;
  const float nv = (uint16_t)(v[0] << 8 | v[1]) * 1.25f, na = (int16_t)(i[0] << 8 | i[1]) * -0.5f;  // plus is charging
  mv = mv ? mv + (nv - mv) * 0.1f : nv;
  ma = ma ? ma + (na - ma) * 0.1f : na;
  if (mv < 5000) { battery = -1; charging = false; return; }
  charging = ma > 30;
  // Two cells in a row. The voltage sags under load, so take that off first.
  const float cell = (mv - ma * 0.15f) / 2;
  static const struct { int mv, pct; } curve[] = {{3300, 0}, {3500, 6}, {3600, 13}, {3700, 30}, {3750, 42}, {3800, 53}, {3900, 69}, {4000, 81}, {4100, 92}, {4170, 100}};
  battery = cell >= 4170 ? 100 : 0;
  for (int k = 1; k < 10; ++k)
    if (cell >= curve[k - 1].mv && cell < curve[k].mv)
      battery = curve[k - 1].pct + (int)((cell - curve[k - 1].mv) * (curve[k].pct - curve[k - 1].pct) / (curve[k].mv - curve[k - 1].mv));
}

// ------------------------------------------------------------------ main ----
void setup() {
  Serial.begin(115200);
  Serial.setTxTimeoutMs(0);  // never wait for a computer that is not reading
  Serial.printf("\n=== Biscuit Manager for Tab5 %s ===\n", VERSION);
  lcd.init();  // also sets the board's power switches, with the charger on
  lcd.setRotation(1);
  lcd.fillScreen((uint32_t)ui::BACK);
  prefs.begin("bmanager");
  level = prefs.getInt("light", 1) & 3;
  lcd.setBrightness(LEVELS[level]);
  if (lcd.getBoard() == lgfx::board_t::board_M5Tab5) panel = (uint16_t*)static_cast<lgfx::Panel_DSI*>(lcd.getPanel())->config_detail().buffer;

  for (M5Canvas* c : {&mapCanvas, &sideCanvas}) { c->setPsram(true); c->setColorDepth(lgfx::rgb565_nonswapped); }
  if (!mapCanvas.createSprite(ui::MAP_W, ui::H) || !sideCanvas.createSprite(ui::SIDE_W, ui::H)) {
    lcd.setFont(&fonts::FreeSans18pt7b);
    lcd.drawString("Not enough memory", 60, 60);
    for (;;) delay(1000);
  }
  // Switch the radio chip off and on, as SquachWatch does, so it starts fresh.
  lgfx::i2c::bitOff(I2C, EXP2, EXP_OUT, WLAN_POWER, 100000);

  cardLock = xSemaphoreCreateRecursiveMutex();
  slotLock = xSemaphoreCreateMutex();
  lines = xQueueCreate(200, sizeof(Line));
  meshIn = xQueueCreate(64, sizeof(Packet));
  meshOut = xQueueCreate(8, sizeof(Packet));
  points = (ui::Point*)ps_malloc(POINTS_MAX * sizeof(ui::Point));
  seen.begin(262144);
  for (Slot& s : slots) if ((s.px = (uint16_t*)ps_malloc(mp::BLOCK * mp::BLOCK * 2))) ++slotCount; else break;

  autoStart = prefs.getBool("auto", false);
  turfOn = prefs.getBool("turf", true);
  theme = prefs.getInt("theme", 0) & 1;
  target = prefs.getULong64("bridge", 0);
  targetType = prefs.getUChar("type", 0);
  meshTarget = prefs.getULong64("meshnode", 0);
  meshType = prefs.getUChar("meshtype", 0);
  meshOn = prefs.getBool("mesh", false);
  meshShow = prefs.getBool("meshshow", true);
  view.zoom = std::max(mp::MIN_ZOOM, std::min(mp::MAX_ZOOM, (int)prefs.getInt("zoom", 15)));
  view.at = mp::project(prefs.getDouble("lat", 28.538), prefs.getDouble("lon", -81.379));  // the last place, or Orlando
  if (!target) page = PAIR_PAGE;

  lgfx::i2c::bitOn(I2C, EXP2, EXP_OUT, WLAN_POWER, 100000);
  const uint32_t powered = millis();
  mountSd();
  setenv("TZ", ZONE, 1);
  tzset();
  if ((job = prefs.getInt("job", NO_JOB)) != NO_JOB) {
    prefs.putInt("job", NO_JOB);  // once only, whatever happens
    while (millis() - powered < 1500) delay(10);
    if (job == UPLOAD) uploadAll(); else { job = GET_TURF; fetchTurf(); }
    WiFi.disconnect(true);
    ui::online(mapCanvas, JOB_NAMES[job], report, true);
    show(mapCanvas, 0);
    while (!buttonTapped()) delay(20);
    SD.end();
    ESP.restart();
  }
  liveOn = prefs.getBool("live", false);
  livePlace[0] = mp::latitude(view.at.y);  // the last known place until the GPS has one
  livePlace[1] = mp::longitude(view.at.x);
  ui::side(sideCanvas, state());
  show(sideCanvas, ui::MAP_W);
  while (millis() - powered < 1500) delay(10);
  xTaskCreatePinnedToCore(bleTask, "bridge", 12288, nullptr, 2, nullptr, 0);
  xTaskCreatePinnedToCore(liveTask, "live", 16384, nullptr, 1, nullptr, 0);
  xTaskCreatePinnedToCore(mapTask, "map", 16384, nullptr, 1, nullptr, 0);
  Serial.printf("Ready: %d map blocks, %lu devices, %u kB free, %u kB of it fast\n", slotCount, (unsigned long)seen.slots(),
                (unsigned)(ESP.getFreePsram() / 1024), (unsigned)(ESP.getFreeHeap() / 1024));
}

void loop() {
  readTouch();
  readGps();
  readBridge();
  runMesh();
  track();
  const uint32_t t = millis();

  static uint32_t flushAt = 0, mountAt = 0, sideAt = 0, mapAt = 0, logAt = 0, batteryAt = 0, placeAt = 0, frameMs = 0;
  static bool autoDone = false;
  if (log_ && t - flushAt > 5000) { flushAt = t; Card lock; log_.flush(); }  // at most 5 seconds are lost if power goes
  if (!sdOk && t - mountAt > 5000) { mountAt = t; if (mountSd()) mapChanged = true; }
  if (driving) driveEnd = t;
  if (autoStart && !autoDone && !driving && linked && sdOk && gps.usable(t)) { autoDone = true; page = MAP_PAGE; startDrive(); }
  if (driving && t - placeAt > 600000) { placeAt = t; if (gps.usable(t)) savePlace(); }
  if (t - batteryAt > 500) { batteryAt = t; readBattery(); }
  if (follow && haveMe) view.at = me;
  if (gps.usable(t)) {
    portENTER_CRITICAL(&foundLock);
    livePlace[0] = gps.fix.lat; livePlace[1] = gps.fix.lon;
    portEXIT_CRITICAL(&foundLock);
  }

  static char lastNote[64] = "", lastTurf[64] = "";
  static bool lastFix = false;
  if (t - sideAt > 250) {
    sideAt = t;
    const ui::State s = state();
    if (strcmp(lastNote, s.note) || strcmp(lastTurf, s.turf) || lastFix != s.fix) { memcpy(lastNote, s.note, sizeof(lastNote)); memcpy(lastTurf, s.turf, sizeof(lastTurf)); lastFix = s.fix; mapChanged = true; }
    if (page != MAP_PAGE) mapChanged = true;  // lists change by themselves
    ui::side(sideCanvas, s);
    show(sideCanvas, ui::MAP_W);
  }
  // While a finger drags the map it is drawn as fast as it can be.
  if (mapChanged && t - mapAt > (t - touchedAt < 300 ? 20u : 200u)) {
    mapAt = t;
    mapChanged = false;
    if (page == MAP_PAGE) drawMap(state());
    else drawPage();
    show(mapCanvas, 0);
    frameMs = millis() - t;
  }
  if (t - logAt > 10000) {
    logAt = t;
    Serial.printf("[%lu] bridge=%d ack=%d drive=%d gps=%lu fix=%d sats=%d sd=%d map=%d wifi=%lu+%lu ble=%lu rows=%lu lost=%lu dots=%u frame=%lums heap=%u\n",
                  (unsigned long)(t / 1000), (int)linked, (int)acked, (int)driving, (unsigned long)gps.sentences, gps.usable(t), gps.fix.sats, (int)sdOk, (int)mapOk,
                  (unsigned long)count_[0], (unsigned long)count_[1], (unsigned long)count_[2], (unsigned long)saved, (unsigned long)lostLines,
                  (unsigned)pointCount, (unsigned long)frameMs, (unsigned)ESP.getFreeHeap());
  }
  delay(2);
}
