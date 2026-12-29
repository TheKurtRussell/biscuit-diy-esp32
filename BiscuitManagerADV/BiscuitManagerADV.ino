// A stand-in for the phone app: connects to the Biscuit bridge over Bluetooth,
// adds the position from the Cap LoRa-1262's GPS and saves WiGLE files to the
// SD card. Later it can send them to WDGWars and WiGLE over WiFi.
// Board: M5Stack Cardputer ADV. Listens only: it never transmits on LoRa.
//
// Unofficial. Not made or endorsed by Biscuit Shop or M5Stack.
// MIT License, no warranty. Scan only where you are allowed to.
#include <M5Cardputer.h>
#include <NetworkClientSecure.h>
#include <NimBLEDevice.h>
#include <Preferences.h>
#include <SD.h>
#include <SPI.h>
#include <WiFi.h>
#include <algorithm>
#include <atomic>
#include <time.h>
#include <vector>
#include "ManagerCore.h"
#include "Screens.h"

static const char* VERSION = "0.1.1";
static const char* SVC_UUID = "4fafc201-1fb5-459e-8fcc-c5c9c331914b";
static const char* CMD_UUID = "beb5483e-36e1-4688-b7f5-ea07361b26a8";
static const char* RSP_UUID = "beb5483e-36e1-4688-b7f5-ea07361b26a9";
static const int SD_SCK = 40, SD_MISO = 39, SD_MOSI = 14, SD_CS = 12;
static const int LORA_CS = 5;  // shares the SD card's wires: keep it switched off
static const int GPS_RX = 15, GPS_TX = 13;
static const char* DIR = "/biscuit";
static const char* CONFIG = "/biscuit/config.txt";
static const char* SENT = "/biscuit/uploaded.txt";
static const uint32_t FILE_MAX = 5000000;  // start a new file here, uploads stay manageable

static Preferences prefs;
static M5Canvas canvas(&M5Cardputer.Display);

// ------------------------------------------------------------- Bluetooth ----
struct Line { uint8_t len; char s[240]; };
struct Found { uint64_t addr; uint8_t type; int rssi; uint32_t at; };
static QueueHandle_t lines;
static portMUX_TYPE foundLock = portMUX_INITIALIZER_UNLOCKED;
static Found found[8] = {};
static std::atomic<uint64_t> target{0};
static std::atomic<uint8_t> targetType{0};
static std::atomic<bool> linked{false}, driving{false}, timeAsked{false};
static std::atomic<int> acked{-1};  // what the bridge last confirmed: 1 scanning, 0 stopped
static std::atomic<uint32_t> lastLine{0}, lostLines{0};
static char timeReply[48] = "";     // guarded by foundLock
static NimBLEClient* client = nullptr;
static NimBLERemoteCharacteristic* cmdChr = nullptr;
static mc::LineBuffer incoming;

class ClientEvents : public NimBLEClientCallbacks {
  void onDisconnect(NimBLEClient*, int reason) override {
    linked = false;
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

static void scanForBridges() {
  NimBLEScan* scan = NimBLEDevice::getScan();
  NimBLEScanResults r = scan->getResults(1500, false);
  const NimBLEUUID svc(SVC_UUID);
  for (int i = 0; i < r.getCount(); ++i) {
    const NimBLEAdvertisedDevice* d = r.getDevice(i);
    if (!d->isAdvertisingService(svc)) continue;
    const uint64_t a = (uint64_t)d->getAddress();
    portENTER_CRITICAL(&foundLock);
    int spot = 0;
    for (int k = 0; k < 8; ++k) {
      if (found[k].addr == a) { spot = k; break; }
      if (found[k].at < found[spot].at) spot = k;
    }
    found[spot] = {a, d->getAddress().getType(), d->getRSSI(), millis()};
    portEXIT_CRITICAL(&foundLock);
  }
  scan->clearResults();
}

static bool targetInRange() {
  bool yes = false;
  portENTER_CRITICAL(&foundLock);
  for (const Found& f : found) yes |= f.addr && f.addr == target && millis() - f.at < 3000;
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
  linked = true;
  Serial.printf("Bridge connected, packet size %u\n", client->getMTU());
  return true;
}

static void send(const char* s) {
  // Without a reply, so a dying link cannot hang this task. Repeated until confirmed.
  if (linked && cmdChr) cmdChr->writeValue((const uint8_t*)s, strlen(s), false);
}

static void bleTask(void*) {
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
    if (timeAsked) {
      char reply[48];
      portENTER_CRITICAL(&foundLock);
      memcpy(reply, timeReply, sizeof(reply));
      portEXIT_CRITICAL(&foundLock);
      if (reply[0]) { timeAsked = false; send(reply); }
    }
    delay(50);
  }
}

// --------------------------------------------------------------- SD card ----
static bool sdOk = false;
static File log_;
static uint32_t logBytes = 0, saved = 0;

static bool mountSd() {
  pinMode(LORA_CS, OUTPUT);
  digitalWrite(LORA_CS, HIGH);
  SD.end();
  SPI.begin(SD_SCK, SD_MISO, SD_MOSI, SD_CS);
  sdOk = (SD.begin(SD_CS, SPI, 20000000) || SD.begin(SD_CS, SPI, 4000000)) && SD.cardType() != CARD_NONE;
  if (!sdOk) return false;
  if (!SD.exists(DIR)) SD.mkdir(DIR);
  if (!SD.exists(CONFIG)) {
    File f = SD.open(CONFIG, FILE_WRITE);
    if (f) {
      f.print("# Biscuit Manager ADV: only needed for uploads.\n"
              "# Fill in what you use and leave the rest empty.\n"
              "# Anyone holding this card can read these, so keep it safe.\n"
              "ssid=\npass=\n"
              "# From your profile page on wdgwars.pl\nwdg_key=\n"
              "# From wigle.net/account: API Name and API Token\nwigle_name=\nwigle_token=\n");
      f.close();
    }
  }
  return true;
}

static void closeLog() { if (log_) { log_.flush(); log_.close(); } }

static void sdFailed() {
  Serial.println("SD card write failed");
  log_.close();
  sdOk = false;
}

static bool openLog(const mc::Fix& f) {
  char path[48];
  snprintf(path, sizeof(path), "%s/drive_%04d%02d%02d_%02d%02d%02d.csv", DIR, f.year, f.month, f.day, f.hour, f.minute, f.second);
  log_ = SD.open(path, FILE_APPEND);
  if (!log_) return false;
  const std::string h = mc::csvHeader(VERSION);
  logBytes = h.size();
  Serial.printf("Saving to %s\n", path);
  return log_.write((const uint8_t*)h.data(), h.size()) == h.size();
}

// ----------------------------------------------------------------- drive ----
static mc::Nmea gps;
static mc::Seen seen;
static uint32_t wifiCount = 0, bleCount = 0, driveStart = 0, driveEnd = 0, noteUntil = 0, confirmUntil = 0;
static bool picking = false, autoStart = false;
static char note[48] = "";

static void say(const char* s, uint32_t ms = 4000) { snprintf(note, sizeof(note), "%s", s); noteUntil = millis() + ms; }

static void startDrive() {
  if (!sdOk) { say("Put in an SD card first"); return; }
  if (!target) { picking = true; return; }
  seen.clear();
  wifiCount = bleCount = saved = 0;
  driveStart = driveEnd = millis();
  acked = -1;
  driving = true;
}
static void stopDrive() {
  driving = false;
  closeLog();
  char t[48];
  snprintf(t, sizeof(t), "Saved %lu rows", (unsigned long)saved);
  say(t);
}

static void onRecord(const mc::Record& r) {
  const uint32_t t = millis();
  if (!driving || !sdOk || !gps.usable(t)) return;  // left for later: it is saved when met again
  const mc::Seen::Result k = seen.check(r.mac, r.wifi, r.rssi);
  if (k == mc::Seen::SAME) return;
  if (k == mc::Seen::NEW) ++(r.wifi ? wifiCount : bleCount);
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
  for (int i = 0; i < 40 && xQueueReceive(lines, &l, 0) == pdTRUE; ++i) {
    lastLine = millis();
    const std::string s(l.s, l.len);
    if (mc::parseRecord(s, r)) onRecord(r);
    else if (s == "RSP:wardriveall:OK") acked = 1;
    else if (s == "RSP:stopscan:OK") acked = 0;
    else if (s.compare(0, 13, "TIME:REQUEST:") == 0) timeAsked = true;
  }
}

static void readGps() {
  while (Serial1.available()) gps.feed((char)Serial1.read(), millis());
  static uint32_t at = 0;
  if (millis() - at < 1000) return;
  at = millis();
  char t[48] = "";
  const mc::Fix& f = gps.fix;
  if (gps.usable(at))
    snprintf(t, sizeof(t), "TIME:SYNC:%04d-%02d-%02dT%02d:%02d:%02d+00:00:\n", f.year, f.month, f.day, f.hour, f.minute, f.second);
  portENTER_CRITICAL(&foundLock);
  memcpy(timeReply, t, sizeof(t));
  portEXIT_CRITICAL(&foundLock);
}

// ------------------------------------------------------------------ keys ----
static std::vector<ui::Choice> choices;
static std::vector<Found> choiceAddrs;

static void refreshChoices() {
  Found f[8];
  portENTER_CRITICAL(&foundLock);
  memcpy(f, found, sizeof(f));
  portEXIT_CRITICAL(&foundLock);
  choices.clear();
  choiceAddrs.clear();
  for (const Found& x : f) if (x.addr && millis() - x.at < 6000) choiceAddrs.push_back(x);
  std::sort(choiceAddrs.begin(), choiceAddrs.end(), [](const Found& a, const Found& b) { return a.addr < b.addr; });  // rows stay put
  for (const Found& x : choiceAddrs) {
    ui::Choice c;
    snprintf(c.mac, sizeof(c.mac), "%s", NimBLEAddress(x.addr, x.type).toString().c_str());
    c.rssi = x.rssi;
    choices.push_back(c);
  }
}

static void pair(const Found& f) {
  targetType = f.type;
  target = f.addr;
  prefs.putULong64("bridge", f.addr);
  prefs.putUChar("type", f.type);
  picking = false;
  say("Paired. Connecting...");
}

static void onKey(char c, bool enter) {
  static const uint8_t levels[] = {110, 40, 8, 0};
  static uint8_t level = 0;
  const uint32_t t = millis();
  if (level == 3) { level = 0; M5Cardputer.Display.setBrightness(levels[0]); return; }  // any key wakes a dark screen
  if (c == 'b') { level = (uint8_t)((level + 1) % 4); M5Cardputer.Display.setBrightness(levels[level]); return; }
  if (picking) {
    if (c >= '1' && c <= '3' && (size_t)(c - '1') < choiceAddrs.size()) pair(choiceAddrs[c - '1']);
    else if (c == 'p') { target = prefs.getULong64("bridge", 0); picking = !target; }  // keep the old one
    return;
  }
  if (enter) {
    if (!driving) startDrive();
    else if (t < confirmUntil) { confirmUntil = 0; stopDrive(); }
    else confirmUntil = t + 3000;
    return;
  }
  if (driving) return;
  if (c == 'p') {
    target = 0;  // lets go of the bridge, so it can be found again
    picking = true;
  } else if (c == 'a') {
    autoStart = !autoStart;
    prefs.putBool("auto", autoStart);
    say(autoStart ? "Will start by itself when ready" : "Will wait for ENTER");
  } else if (c == 'u') {
    if (!sdOk) { say("Put in an SD card first"); return; }
    prefs.putBool("upload", true);  // restarts without Bluetooth, to leave memory for WiFi
    closeLog();
    delay(100);
    ESP.restart();
  }
}

static void readKeys() {
  M5Cardputer.update();
  if (!M5Cardputer.Keyboard.isChange() || !M5Cardputer.Keyboard.isPressed()) return;
  const Keyboard_Class::KeysState& k = M5Cardputer.Keyboard.keysState();
  onKey(k.word.empty() ? 0 : (char)tolower(k.word[0]), k.enter);
}

// --------------------------------------------------------------- uploads ----
static std::vector<std::string> report;

static void show(int percent, bool done = false) {
  const char* l[4];
  const int n = (int)std::min<size_t>(report.size(), 4);
  for (int i = 0; i < n; ++i) l[i] = report[report.size() - n + i].c_str();
  ui::upload(canvas, "Upload", l, n, percent, done);
  canvas.pushSprite(0, 0);
}
static void tell(const std::string& s, int percent = -1) { Serial.println(s.c_str()); report.push_back(s.substr(0, 38)); show(percent); }

static bool cancelled() {
  static uint32_t since = 0;
  M5Cardputer.update();
  if (!M5Cardputer.Keyboard.keysState().enter || !M5Cardputer.Keyboard.isPressed()) { since = 0; return false; }
  if (!since) since = millis() | 1;
  return millis() - since > 1000;
}

extern const uint8_t caStart[] asm("_binary_x509_crt_bundle_start");
extern const uint8_t caEnd[] asm("_binary_x509_crt_bundle_end");

// Sends one file as a form. Returns the HTTP status, 0 for no answer, -1 if cancelled.
static int post(const char* host, const char* path, const std::string& auth, const std::string& file, std::string& body) {
  File f = SD.open(file.c_str());
  if (!f) return 0;
  const size_t size = f.size();
  const std::string name = file.substr(file.rfind('/') + 1), mark = "----BiscuitManagerADV7d2f";
  const std::string head = "--" + mark + "\r\nContent-Disposition: form-data; name=\"file\"; filename=\"" + name +
                           "\"\r\nContent-Type: text/csv\r\n\r\n";
  const std::string tail = "\r\n--" + mark + "--\r\n";
  NetworkClientSecure net;
  net.setCACertBundle(caStart, caEnd - caStart);  // checks it is really that site before sending a key
  net.setTimeout(20000);
  if (!net.connect(host, 443)) { f.close(); return 0; }
  const std::string req = std::string("POST ") + path + " HTTP/1.1\r\nHost: " + host + "\r\nUser-Agent: BiscuitManagerADV/" + VERSION +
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
  size_t sent = 0;
  while (ok && sent < size) {
    const size_t n = f.read(buf, std::min(sizeof(buf), size - sent));
    if (!n) { ok = false; break; }
    ok = put(buf, n);
    sent += n;
    show((int)(sent * 100ull / size));
    if (cancelled()) { f.close(); net.stop(); return -1; }
  }
  f.close();
  if (ok) ok = put((const uint8_t*)tail.data(), tail.size());
  std::string r;
  const uint32_t from = millis();
  while (millis() - from < 45000 && r.size() < 3000) {
    if (net.available()) r += (char)net.read();
    else if (!net.connected()) break;
    else delay(10);
  }
  net.stop();
  const size_t split = r.find("\r\n\r\n");
  body = split == std::string::npos ? "" : r.substr(split + 4);
  return mc::httpStatus(r);
}

static std::string base64(const std::string& s) {
  static const char* t = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
  std::string r;
  for (size_t i = 0; i < s.size(); i += 3) {
    uint32_t v = 0;
    for (size_t k = 0; k < 3; ++k) v = v << 8 | (i + k < s.size() ? (uint8_t)s[i + k] : 0);
    for (size_t k = 0; k < 4; ++k) r += k <= s.size() - i ? t[v >> (18 - 6 * k) & 63] : '=';
  }
  return r;
}

static std::vector<std::string> readLines(const char* path) {
  std::vector<std::string> v;
  File f = SD.open(path);
  while (f && f.available()) { String s = f.readStringUntil('\n'); s.trim(); v.emplace_back(s.c_str()); }
  if (f) f.close();
  return v;
}

static void uploadAll() {
  if (!mountSd()) { tell("No SD card"); return; }
  std::string ssid, pass, wdg, name, token;
  for (const std::string& l : readLines(CONFIG)) {
    std::string k, v;
    if (!mc::setting(l, k, v)) continue;
    if (k == "ssid") ssid = v; else if (k == "pass") pass = v; else if (k == "wdg_key") wdg = v;
    else if (k == "wigle_name") name = v; else if (k == "wigle_token") token = v;
  }
  if (ssid.empty() || (wdg.empty() && (name.empty() || token.empty()))) {
    tell("Fill in biscuit/config.txt on the card:");
    tell("WiFi name, password and a WDGWars key");
    return;
  }
  std::vector<std::string> files;
  File dir = SD.open(DIR);
  while (File f = dir ? dir.openNextFile() : File()) {
    const std::string n = f.name();
    const std::string base = n.substr(n.rfind('/') + 1);  // npos + 1 is 0
    if (base.compare(0, 6, "drive_") == 0 && base.size() > 4 && base.compare(base.size() - 4, 4, ".csv") == 0 && f.size() > 400) files.push_back(base);
    f.close();
  }
  std::sort(files.begin(), files.end());
  const std::vector<std::string> done = readLines(SENT);
  tell("Joining " + ssid);
  WiFi.mode(WIFI_STA);
  WiFi.begin(ssid.c_str(), pass.c_str());
  for (uint32_t t = millis(); WiFi.status() != WL_CONNECTED;) {
    if (cancelled()) return;
    if (millis() - t > 25000) { tell("Could not join. Check name and password"); return; }
    delay(100);
  }
  configTime(0, 0, "pool.ntp.org", "time.google.com");  // certificates need the date
  for (uint32_t t = millis(); time(nullptr) < 1700000000;) {
    if (cancelled()) return;
    if (millis() - t > 20000) { tell("Could not get the time"); return; }
    delay(100);
  }
  int sent = 0, failed = 0;
  auto service = [&](const char* id, const char* label, const char* host, const char* path, const std::string& auth) {
    for (const std::string& f : files) {
      const std::string key = std::string(id) + " " + f;
      if (std::find(done.begin(), done.end(), key) != done.end()) continue;
      tell(std::string(label) + ": " + f.substr(6, 13), 0);
      std::string body;
      const int code = post(host, path, auth, std::string(DIR) + "/" + f, body);
      Serial.printf("%s answered %d: %.200s\n", label, code, body.c_str());
      if (code == -1) return false;
      const bool ok = !strcmp(id, "wdg") ? code == 200 || code == 201 || code == 202 || code == 409
                                         : code == 200 && body.find("\"success\":true") != std::string::npos;
      if (ok) {
        ++sent;
        File m = SD.open(SENT, FILE_APPEND);
        if (m) { m.println(key.c_str()); m.close(); }
        continue;
      }
      ++failed;
      tell(std::string(label) + (code == 401 || code == 403 ? " refused the key" : code == 429 ? " says wait, try later"
                                 : code == 0 ? " did not answer" : " error " + std::to_string(code)));
      break;  // the rest would most likely fail the same way
    }
    return true;
  };
  bool go = true;
  if (!wdg.empty()) go = service("wdg", "WDGWars", "wdgwars.pl", "/api/v2/upload-csv", "X-API-Key: " + wdg);
  if (go && !name.empty() && !token.empty())
    go = service("wigle", "WiGLE", "api.wigle.net", "/api/v2/file/upload", "Authorization: Basic " + base64(name + ":" + token));
  WiFi.disconnect(true);
  if (!go) tell("Cancelled");
  else if (!sent && !failed) tell("Nothing new to upload");
  else tell("Uploads done: " + std::to_string(sent) + (failed ? ", some failed" : ""));
}

// ------------------------------------------------------------------ main ----
void setup() {
  auto cfg = M5.config();
  M5Cardputer.begin(cfg, true);
  Serial.begin(115200);
  Serial.printf("\n=== Biscuit Manager for Cardputer ADV %s ===\n", VERSION);
  M5Cardputer.Display.setRotation(0);  // upright since M5GFX 0.3.0; older versions used 1
  M5Cardputer.Display.setBrightness(110);
  canvas.setColorDepth(8);
  if (!canvas.createSprite(240, 135)) Serial.println("No memory for the screen");
  prefs.begin("bmanager");

  if (prefs.getBool("upload", false)) {
    prefs.putBool("upload", false);  // first, so a failure cannot repeat for ever
    uploadAll();
    show(-1, true);
    delay(300);
    for (;;) {
      M5Cardputer.update();
      if (M5Cardputer.Keyboard.isChange() && M5Cardputer.Keyboard.isPressed()) ESP.restart();
      delay(20);
    }
  }

  autoStart = prefs.getBool("auto", false);
  target = prefs.getULong64("bridge", 0);
  targetType = prefs.getUChar("type", 0);
  picking = !target;
  mountSd();
  Serial1.setRxBufferSize(4096);
  Serial1.begin(115200, SERIAL_8N1, GPS_RX, GPS_TX);

  lines = xQueueCreate(48, sizeof(Line));
  NimBLEDevice::init("");
  NimBLEDevice::setMTU(517);
  NimBLEScan* scan = NimBLEDevice::getScan();
  scan->setActiveScan(false);
  scan->setInterval(100);
  scan->setWindow(80);
  scan->setMaxResults(100);
  // Last, so it takes what is left but keeps 60 kB for connections and files.
  for (uint32_t n = 32768; n >= 2048; n -= 2048)
    if (ESP.getFreeHeap() > n * 4 + 60000 && ESP.getMaxAllocHeap() > n * 4 && seen.begin(n)) break;
  Serial.printf("Remembers %lu devices\n", (unsigned long)seen.slots());
  xTaskCreatePinnedToCore(bleTask, "bridge", 8192, nullptr, 1, nullptr, 0);
  Serial.printf("Ready, %u bytes free\n", ESP.getFreeHeap());
}

void loop() {
  readKeys();
  readGps();
  readBridge();
  const uint32_t t = millis();

  static uint32_t flushAt = 0, mountAt = 0, drawAt = 0, logAt = 0, sentences = 0, talkAt = 0;
  static bool autoDone = false;
  if (log_ && t - flushAt > 5000) { flushAt = t; log_.flush(); }  // at most 5 seconds are lost if power goes
  if (!sdOk && t - mountAt > 5000) { mountAt = t; mountSd(); }
  if (driving) driveEnd = t;
  if (autoStart && !autoDone && !driving && linked && sdOk && gps.usable(t)) { autoDone = true; startDrive(); }
  if (gps.sentences != sentences) { sentences = gps.sentences; talkAt = t; }

  if (t - drawAt > 250) {
    drawAt = t;
    static int battery = -1;
    static uint32_t batteryAt = 0;
    if (!batteryAt || t - batteryAt > 10000) { batteryAt = t | 1; battery = M5Cardputer.Power.getBatteryLevel(); }
    ui::State s;
    s.gpsTalking = sentences && t - talkAt < 3000;
    s.fix = gps.usable(t);
    s.sats = gps.fix.sats;
    s.linked = linked;
    s.sd = sdOk;
    s.driving = driving;
    s.confirmStop = driving && t < confirmUntil;
    s.autoStart = autoStart;
    s.battery = battery;
    s.mph = (int)(gps.fix.kmh * 0.6214f + 0.5f);
    s.wifi = wifiCount;
    s.ble = bleCount;
    s.saved = saved;
    s.seconds = (driveEnd - driveStart) / 1000;
    if (t < noteUntil) snprintf(s.note, sizeof(s.note), "%s", note);
    else if (driving && !sdOk) snprintf(s.note, sizeof(s.note), "SD card problem: not saving");
    else if (driving && !s.fix) snprintf(s.note, sizeof(s.note), "Waiting for GPS: not saving yet");
    else if (driving && !s.linked) snprintf(s.note, sizeof(s.note), "Looking for the bridge");
    if (picking) { refreshChoices(); ui::pick(canvas, s, choices.data(), (int)choices.size()); }
    else ui::home(canvas, s);
    canvas.pushSprite(0, 0);
  }
  if (t - logAt > 10000) {
    logAt = t;
    Serial.printf("[%lu] bridge=%d ack=%d drive=%d gps=%lu fix=%d sats=%d sd=%d wifi=%lu ble=%lu rows=%lu lost=%lu free=%u\n",
                  (unsigned long)(t / 1000), (int)linked, (int)acked, (int)driving, (unsigned long)gps.sentences, gps.usable(t), gps.fix.sats, sdOk,
                  (unsigned long)wifiCount, (unsigned long)bleCount, (unsigned long)saved, (unsigned long)lostLines, ESP.getFreeHeap());
  }
  delay(2);
}
