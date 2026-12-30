// Bridge for the Seeed XIAO ESP32-C5: joins up to two Biscuit-compatible
// boards into one, so the Biscuit Manager app sees a single device.
//
//   phone  <--Bluetooth-->  this bridge  <--Bluetooth-->  node 1, node 2
//
// The nodes keep their own firmware. Node 1 covers 2.4 GHz WiFi, node 2 BLE and
// the bridge 5 GHz. If one node drops out the other does both; with no node the
// bridge scans everything itself.
// Listens only: attack and update commands are refused. MIT License.
//
// Unofficial. Not made or endorsed by Biscuit Shop.
#include <Arduino.h>
#include <WiFi.h>
#include <esp_wifi.h>
#include <Preferences.h>
#include <NimBLEDevice.h>
#include <atomic>
#include <esp_system.h>
#include "BridgeLink.h"

struct Node;  // the Arduino builder lists functions before the struct appears

static const char* INFO_MAKER = "Biscuit Shop";
static const char* INFO_MODEL = "Biscuit DIY";
static const char* INFO_VERSION = "v1.17.0";

static const int NODES = 2;           // the Bluetooth library allows 3 links: phone + 2 nodes
static const int PAIR_RSSI = -65;     // only boards this close can be added
static const uint32_t PAIR_MS = 120000;
static const bool PASSIVE_SCAN = true;
static const uint32_t DWELL_MS = 150;
static const int LED_PIN = 27;        // yellow user LED, on when LOW
static const int PAIR_PIN = 28;       // hold 3 s to forget the nodes and pair again

#define SVC_UUID "4fafc201-1fb5-459e-8fcc-c5c9c331914b"
#define CMD_UUID "beb5483e-36e1-4688-b7f5-ea07361b26a8"
#define RSP_UUID "beb5483e-36e1-4688-b7f5-ea07361b26a9"
#define STA_UUID "beb5483e-36e1-4688-b7f5-ea07361b26aa"
#define SET_UUID "beb5483e-36e1-4688-b7f5-ea07361b26ab"

// ---------------------------------------------------------------- shared ----
// Bluetooth callbacks and the node task only queue events; loop() handles them.
enum EventType : uint8_t { EV_SUBSCRIBE, EV_DISCONNECT, EV_WRITE, EV_NODE_LINE, EV_BLE_SEEN };
struct Event { EventType type; uint16_t len; int8_t rssi; uint8_t mac[6]; char data[256]; };
static QueueHandle_t phoneQ, dataQ;  // the phone's queue is never blocked by scan data
static std::atomic<uint32_t> lost{0};

static std::atomic<const char*> wanted[NODES];       // command each node should be running
static std::atomic<bool> bridgeBle{false};           // bridge scans BLE itself (no nodes)
static std::atomic<int> nodesUp{0};
static std::atomic<bool> repair{false};
static std::atomic<bool> pairing{false};
static portMUX_TYPE timeLock = portMUX_INITIALIZER_UNLOCKED;
static char timeSync[64] = "";

static void queueTo(QueueHandle_t q, EventType type, const void* d, size_t n, uint8_t from = 0) {
  Event e;
  e.type = type;
  e.mac[0] = from;  // which node, for its lines
  e.len = (uint16_t)(n > sizeof(e.data) ? sizeof(e.data) : n);
  if (e.len) memcpy(e.data, d, e.len);
  if (xQueueSend(q, &e, 0) != pdTRUE) ++lost;
}

// ------------------------------------------------------------- phone side ----
static NimBLEServer* server;
static NimBLECharacteristic *rspChr, *staChr;
static std::atomic<uint16_t> phone{0xFFFF};

struct EspPort : bl::Port {
  uint32_t now() override { return millis(); }
  size_t room() override {
    const uint16_t mtu = phone == 0xFFFF ? 23 : server->getPeerMTU(phone);
    return mtu > 23 ? mtu - 3 : 20;
  }
  bool notify(const uint8_t* d, size_t n) override { return phone != 0xFFFF && rspChr->notify(d, n, phone); }
  std::string nodeStats() override;
  void log(const char* s) override { Serial.printf("[%lu] %s\n", (unsigned long)millis(), s); }
};
static EspPort port;
static bl::Link app(port);

class ServerEvents : public NimBLEServerCallbacks {
  void onConnect(NimBLEServer* s, NimBLEConnInfo& info) override {
    phone = info.getConnHandle();
    s->updateConnParams(info.getConnHandle(), 24, 48, 0, 800);
  }
  void onDisconnect(NimBLEServer*, NimBLEConnInfo& info, int) override {
    if (info.getConnHandle() != phone) return;
    phone = 0xFFFF;
    queueTo(phoneQ, EV_DISCONNECT, nullptr, 0);
  }
} serverEvents;

class ChrEvents : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic* c, NimBLEConnInfo&) override {
    const NimBLEAttValue v = c->getValue();
    queueTo(phoneQ, EV_WRITE, v.data(), v.size());
  }
  void onSubscribe(NimBLECharacteristic*, NimBLEConnInfo&, uint16_t value) override {
    if (value) queueTo(phoneQ, EV_SUBSCRIBE, nullptr, 0);
  }
} chrEvents;

// -------------------------------------------------------------- node side ----
struct Node {
  uint64_t addr = 0;  // 0 = free slot
  uint8_t type = 0;
  NimBLEClient* client = nullptr;
  NimBLERemoteCharacteristic* cmd = nullptr;
  bl::LineBuffer in;
  std::atomic<bool> up{false};
  std::atomic<bool> askTime{false};
  char acked[24] = "";    // last command the node answered; written by the Bluetooth task
  uint32_t sentAt = 0, retryAt = 0;
  std::atomic<uint32_t> records{0}, kept{0}, drops{0};
};
static Node nodes[NODES];
static Preferences prefs;

// The last few pairing events, repeated in the log so they are never missed.
static char notes[5][110];
static std::atomic<uint32_t> noteCount{0};
static void note(const char* fmt, ...) {
  char* b = notes[noteCount % 5];
  int k = snprintf(b, sizeof(notes[0]), "[%lu s] ", (unsigned long)(millis() / 1000));
  va_list a;
  va_start(a, fmt);
  vsnprintf(b + k, sizeof(notes[0]) - k, fmt, a);
  va_end(a);
  ++noteCount;
  Serial.println(b);
}

// Boards that failed while pairing wait a while, so others get their turn.
struct Skip { uint64_t addr; uint32_t until; };
static Skip skips[8];
static uint8_t nextSkip = 0;
static bool skipped(uint64_t a) {
  for (const Skip& k : skips) if (k.addr == a && (int32_t)(k.until - millis()) > 0) return true;
  return false;
}
static void skipFor(uint64_t a, uint32_t ms) {
  for (Skip& k : skips) if (k.addr == a) { k.until = millis() + ms; return; }
  skips[nextSkip++ % 8] = {a, (uint32_t)(millis() + ms)};
}

static void saveNodes() {
  for (int i = 0; i < NODES; ++i) {
    char k[4] = {'a', (char)('0' + i), 0};
    prefs.putULong64(k, nodes[i].addr);
    k[0] = 't';
    prefs.putUChar(k, nodes[i].type);
  }
}

static void nodeLine(Node& n, const char* s, size_t len) {
  if (len > 4 && !memcmp(s, "RSP:", 4)) {
    size_t e = 4;
    while (e < len && s[e] != ':') ++e;
    const size_t c = e - 4 < sizeof(n.acked) - 1 ? e - 4 : sizeof(n.acked) - 1;
    memcpy(n.acked, s + 4, c);
    n.acked[c] = '\0';
  } else if (len >= 12 && !memcmp(s, "TIME:REQUEST", 12)) {
    n.askTime = true;
  } else if (len > 5 && !memcmp(s, "DATA:", 5)) {
    ++n.records;
    queueTo(dataQ, EV_NODE_LINE, s, len, (uint8_t)(&n - nodes));
  }
}

// What each board did since the bridge started, for the Tab5 manager.
static uint32_t ownHeard = 0, ownKept = 0;  // only loop() uses these
std::string EspPort::nodeStats() {
  std::string s;
  char b[64];
  for (int i = 0; i < NODES; ++i) {
    const Node& n = nodes[i];
    if (!n.addr) continue;
    const char* doing = !n.up ? "away" : !strcmp(n.acked, "wardrive") ? "2.4 GHz" : !strcmp(n.acked, "btwardrive") ? "Bluetooth"
                      : !strcmp(n.acked, "wardriveall") ? "2.4 GHz + BT" : "idle";
    snprintf(b, sizeof(b), "Node %d %s,%lu,%lu,%lu;", i + 1, doing, (unsigned long)n.records, (unsigned long)n.kept, (unsigned long)n.drops);
    s += b;
  }
  snprintf(b, sizeof(b), "Bridge %s,%lu,%lu,0", app.wifi5() ? "5 GHz" : "idle", (unsigned long)ownHeard, (unsigned long)ownKept);
  return s + b;
}

static bool nodeWrite(Node& n, const char* text) {
  return n.cmd->writeValue((const uint8_t*)text, strlen(text), true);
}

static void nodeDrop(Node& n) {
  if (n.up.exchange(false)) {
    --nodesUp;
    ++n.drops;
    note("Node %d disconnected", (int)(&n - nodes) + 1);
  }
  if (n.client && n.client->isConnected()) n.client->disconnect();
}

static bool nodeConnect(Node& n) {
  const int id = (int)(&n - nodes) + 1;
  if (!n.client) {
    n.client = NimBLEDevice::createClient();
    if (!n.client) return false;
    n.client->setConnectTimeout(5000);
    n.client->setConnectionParams(24, 48, 0, 600);
  }
  n.cmd = nullptr;
  n.in.clear();
  n.acked[0] = '\0';
  n.askTime = false;
  const NimBLEAddress addr(n.addr, n.type);
  const std::string who = addr.toString();
  bool ok = n.client->connect(addr);
  if (!ok) {  // once more without asking for bigger packets
    const int first = n.client->getLastError();
    if (n.client->isConnected()) n.client->disconnect();
    delay(300);
    ok = n.client->connect(addr, true, false, false);
    if (!ok) {
      note("%s: no connection (error %d, then %d)", who.c_str(), first, n.client->getLastError());
      return false;
    }
  }
  NimBLERemoteService* svc = n.client->getService(SVC_UUID);
  if (!svc && n.client->isConnected() && n.client->discoverAttributes()) svc = n.client->getService(SVC_UUID);
  NimBLERemoteCharacteristic* rsp = svc ? svc->getCharacteristic(RSP_UUID) : nullptr;
  n.cmd = svc ? svc->getCharacteristic(CMD_UUID) : nullptr;
  Node* self = &n;
  const char* problem = !svc ? "service not found" : !n.cmd ? "command channel not found" : !rsp ? "reply channel not found" : nullptr;
  if (!problem && !rsp->subscribe(true, [self](NimBLERemoteCharacteristic*, uint8_t* d, size_t len, bool) {
        self->in.add(d, len, [self](const char* s, size_t k) { nodeLine(*self, s, k); });
      })) problem = "could not subscribe";
  if (problem) {
    note("%s: %s (error %d, link %s)", who.c_str(), problem, n.client->getLastError(),
         n.client->isConnected() ? "up" : "lost");
    n.cmd = nullptr;
    n.client->disconnect();
    return false;
  }
  n.sentAt = millis() - 2500;
  n.up = true;
  ++nodesUp;
  note("Node %d connected: %s, packet size %u", id, who.c_str(), n.client->getMTU());
  return true;
}

static std::atomic<int> seenDevices{0}, seenBoards{0}, seenRssi{-128};

// Scans BLE to find nodes. Also reports devices when the bridge does BLE itself.
static void bleScan(uint32_t ms, uint32_t pairUntil) {
  NimBLEScan* s = NimBLEDevice::getScan();
  const NimBLEUUID uuid(SVC_UUID);
  NimBLEScanResults r = s->getResults(ms, false);
  const NimBLEAdvertisedDevice* best = nullptr;
  int candidates = 0, strongest = -128;
  for (int i = 0; i < r.getCount(); ++i) {
    const NimBLEAdvertisedDevice* d = r.getDevice(i);
    const uint64_t a = (uint64_t)d->getAddress();
    bool known = false;
    for (Node& n : nodes) {
      if (n.addr != a) continue;
      known = true;
      if (!n.up) n.retryAt = 0;  // it is here: connect now
    }
    if (!known && d->isAdvertisingService(uuid)) {
      ++candidates;
      if (d->getRSSI() > strongest) strongest = d->getRSSI();
      if (d->getRSSI() >= PAIR_RSSI && !skipped(a) && (!best || d->getRSSI() > best->getRSSI())) best = d;
    }
    if (bridgeBle && !known) {
      Event e;
      e.type = EV_BLE_SEEN;
      e.rssi = d->getRSSI();
      const uint8_t* v = d->getAddress().getVal();
      for (int k = 0; k < 6; ++k) e.mac[k] = v[5 - k];
      const std::string name = d->getName();
      e.len = (uint16_t)(name.size() > 32 ? 32 : name.size());
      memcpy(e.data, name.data(), e.len);
      e.data[e.len] = '\0';
      if (xQueueSend(dataQ, &e, 0) != pdTRUE) ++lost;
    }
  }
  seenDevices = r.getCount();
  seenBoards = candidates;
  seenRssi = strongest;
  uint64_t found = 0;
  uint8_t foundType = 0;
  if (best && (int32_t)(pairUntil - millis()) > 0) {
    found = (uint64_t)best->getAddress();
    foundType = best->getAddress().getType();
    note("Trying %s, signal %d", best->getAddress().toString().c_str(), best->getRSSI());
  }
  s->clearResults();  // "best" is gone from here on
  if (!found) return;
  for (Node& n : nodes) {
    if (n.addr) continue;
    n.addr = found;
    n.type = foundType;
    if (nodeConnect(n)) {
      saveNodes();  // only boards that really work are remembered
    } else {
      n.addr = 0;
      skipFor(found, 10000);
    }
    break;
  }
}

static void nodeTask(void*) {
  uint32_t pairUntil = millis() + PAIR_MS, lastScan = 0;  // a free slot can also be filled after each start
  for (;;) {
    if (repair.exchange(false)) {
      note("Nodes forgotten, pairing again");
      memset(skips, 0, sizeof(skips));
      for (Node& n : nodes) { nodeDrop(n); n.addr = 0; }
      saveNodes();
      pairUntil = millis() + PAIR_MS;
    }
    bool freeSlot = false, missing = false, none = true;
    for (Node& n : nodes) {
      if (n.up && !n.client->isConnected()) { nodeDrop(n); n.retryAt = 0; }
      if (!n.addr) { freeSlot = true; continue; }
      none = false;
      if (!n.up) { missing = true; continue; }

      if (n.askTime) {
        char t[64];
        portENTER_CRITICAL(&timeLock);
        memcpy(t, timeSync, sizeof(t));
        portEXIT_CRITICAL(&timeLock);
        if (t[0]) { n.askTime = false; nodeWrite(n, t); }
      }
      const char* want = wanted[&n - nodes];
      if (strcmp(n.acked, want) != 0 && millis() - n.sentAt > 3000) {
        n.sentAt = millis();
        char line[40];
        snprintf(line, sizeof(line), "CMD:%s:", want);
        nodeWrite(n, line);
      }
    }
    if (none) pairUntil = millis() + PAIR_MS;  // nothing paired yet: keep looking
    pairing = freeSlot && (int32_t)(pairUntil - millis()) > 0;

    const uint32_t gap = pairing || bridgeBle ? 0 : 8000;
    if ((pairing || missing || bridgeBle) && millis() - lastScan >= gap) {
      bleScan(1500, pairUntil);
      lastScan = millis();
      for (Node& n : nodes)
        if (n.addr && !n.up && !n.retryAt && !nodeConnect(n)) n.retryAt = 1;  // wait until seen again
    }
    delay(20);
  }
}

// ------------------------------------------------------------------- loop ----
static void led() {
  const uint32_t t = millis();
  const int up = nodesUp;
  bool on;
  if (pairing && up == 0) on = (t / 150) % 2;      // fast blink: looking for nodes
  else if (up == 0) on = t % 2000 < 100;           // short blip: no node connected
  else if (up == 1) on = (t / 700) % 2;            // slow blink: one node
  else on = true;                                  // solid: two nodes
  digitalWrite(LED_PIN, on ? LOW : HIGH);
}

static void button() {
  static uint32_t since = 0;
  if (digitalRead(PAIR_PIN) == HIGH) since = 0;
  else if (!since) since = millis() | 1;
  else if (millis() - since > 3000) { repair = true; since = millis() | 1; }
}

static void pump() {
  static Event e;
  while (xQueueReceive(phoneQ, &e, 0) == pdTRUE) {
    if (e.type == EV_SUBSCRIBE) { app.onSubscribe(); port.log("App connected"); }
    else if (e.type == EV_DISCONNECT) { app.onDisconnect(); port.log("App disconnected"); }
    else {
      app.onWrite(e.data, e.len);
      const std::string t = app.timeSync();
      portENTER_CRITICAL(&timeLock);
      strncpy(timeSync, t.c_str(), sizeof(timeSync) - 1);
      portEXIT_CRITICAL(&timeLock);
    }
    staChr->setValue(app.status());
  }
  const int up = nodesUp;  // roles change by themselves when a node comes or goes
  for (int i = 0; i < NODES; ++i) wanted[i] = app.nodeCommand(i, up);
  bridgeBle = app.ble() && up == 0;
  for (int i = 0; i < 20 && xQueueReceive(dataQ, &e, 0) == pdTRUE; ++i) {
    if (e.type == EV_NODE_LINE) {
      const uint32_t before = app.sent();
      app.fromNode(std::string(e.data, e.len));
      nodes[e.mac[0] % NODES].kept += app.sent() - before;
    }
    else app.bt(e.mac, e.data, e.rssi);
  }
  app.tick();
  led();
  button();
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
    case WIFI_AUTH_OWE:             return "[OWE]";
    default:                        return "[UNDEFINED]";
  }
}

static void scanChannel(uint8_t ch) {
  if (WiFi.scanNetworks(true, true, PASSIVE_SCAN, DWELL_MS, ch) == WIFI_SCAN_FAILED) { delay(5); pump(); return; }
  int found;
  while ((found = WiFi.scanComplete()) == WIFI_SCAN_RUNNING) { pump(); delay(5); }
  const uint32_t before = app.sent();
  if (found > 0) ownHeard += found;
  for (int i = 0; i < found; ++i) {
    uint8_t mac[6];
    if (WiFi.BSSID(i, mac))
      app.ap(mac, WiFi.SSID(i).c_str(), WiFi.channel(i), WiFi.RSSI(i), authLabel(WiFi.encryptionType(i)));
  }
  ownKept += app.sent() - before;
  WiFi.scanDelete();
  pump();
}

static void scanWifi() {
  static const uint8_t low[] = {1, 6, 11, 2, 7, 3, 8, 4, 9, 5, 10};
  static const uint8_t common[] = {36, 149, 44, 157, 40, 153, 48, 161, 165};
  static const uint8_t radar[] = {52, 100, 56, 104, 60, 108, 64, 112, 116, 120, 124, 128, 132, 136, 140, 144};
  static uint8_t next = 0;
  if (app.wifi5()) {
    for (uint8_t ch : common) { if (!app.wifi5()) return; scanChannel(ch); }
    for (int i = 0; i < 4 && app.wifi5(); ++i) scanChannel(radar[next++ % sizeof(radar)]);  // rarer: take turns
  }
  if (app.wifi24() && nodesUp == 0)
    for (uint8_t ch : low) { if (!app.wifi24() || nodesUp) return; scanChannel(ch); }
}

static void readOnly(NimBLEService* s, uint16_t uuid, const char* text) {
  s->createCharacteristic(NimBLEUUID(uuid), NIMBLE_PROPERTY::READ)->setValue(text);
}

void setup() {
  Serial.begin(115200);
  Serial.setTxTimeoutMs(0);  // never wait for a computer that is not there
  delay(300);
  Serial.println("\n=== Biscuit-compatible bridge for XIAO ESP32-C5, build 0.1.4 ===");
  pinMode(LED_PIN, OUTPUT);
  pinMode(PAIR_PIN, INPUT_PULLUP);
  for (auto& w : wanted) w = "stopscan";
  phoneQ = xQueueCreate(10, sizeof(Event));
  dataQ = xQueueCreate(60, sizeof(Event));

  prefs.begin("bridge2");  // new name: 0.1.0 could save boards that never connected
  for (int i = 0; i < NODES; ++i) {
    char k[4] = {'a', (char)('0' + i), 0};
    nodes[i].addr = prefs.getULong64(k, 0);
    k[0] = 't';
    nodes[i].type = prefs.getUChar(k, 0);
  }

  WiFi.persistent(false);
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(false);
  WiFi.setBandMode(WIFI_BAND_MODE_AUTO);
  esp_wifi_set_ps(WIFI_PS_MIN_MODEM);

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
  server->start();

  NimBLEScan* s = NimBLEDevice::getScan();
  s->setActiveScan(false);
  s->setInterval(100);
  s->setWindow(60);
  s->setMaxResults(80);

  NimBLEAdvertising* adv = NimBLEDevice::getAdvertising();
  NimBLEAdvertisementData ad, sr;
  ad.setFlags(0x06);
  ad.addServiceUUID(SVC_UUID);
  sr.setName("Biscuit");
  adv->setAdvertisementData(ad);
  adv->setScanResponseData(sr);
  Serial.println(adv->start() ? "Ready" : "Bluetooth advertising failed");

  note("Started (reset reason %d)", (int)esp_reset_reason());
  xTaskCreate(nodeTask, "nodes", 10240, nullptr, 1, nullptr);
}

void loop() {
  pump();
  if (app.wifi()) scanWifi();
  delay(5);

  static uint32_t last = 0;
  if (millis() - last > 10000) {
    last = millis();
    Serial.printf("[%lu] app=%d nodes=%d node1=%lu (%s) node2=%lu (%s) sent=%lu dropped=%lu lost=%lu free=%u\n",
                  (unsigned long)last, app.subscribed(), (int)nodesUp,
                  (unsigned long)nodes[0].records, nodes[0].up ? nodes[0].acked : "away",
                  (unsigned long)nodes[1].records, nodes[1].up ? nodes[1].acked : "away", (unsigned long)app.sent(),
                  (unsigned long)app.dropped(), (unsigned long)lost, (unsigned)ESP.getFreeHeap());
    Serial.printf("  last BLE scan: %d devices, %d unpaired boards, strongest %d; saved nodes: %d\n", (int)seenDevices,
                  (int)seenBoards, (int)seenRssi, (nodes[0].addr != 0) + (nodes[1].addr != 0));
    const uint32_t c = noteCount;
    for (uint32_t i = c > 5 ? c - 5 : 0; i < c; ++i) Serial.printf("  %s\n", notes[i % 5]);
  }
}
