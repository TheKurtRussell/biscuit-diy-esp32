// A stand-in for the phone app: connects to the Biscuit bridge over Bluetooth,
// adds the position from the Cap LoRa-1262's GPS and saves WiGLE files to the
// SD card. At home it sends them to WDGWars and WiGLE over WiFi by itself.
// Board: M5Stack Cardputer ADV. Listens only: it never transmits on LoRa.
//
// Unofficial. Not made or endorsed by Biscuit Shop or M5Stack.
// MIT License, no warranty. Scan only where you are allowed to.
#include <DNSServer.h>
#include <M5Cardputer.h>
#include <NetworkClientSecure.h>
#include <NimBLEDevice.h>
#include <Preferences.h>
#include <SD.h>
#include <SPI.h>
#include <WebServer.h>
#include <WiFi.h>
#include <algorithm>
#include <atomic>
#include <time.h>
#include <vector>
#include "ManagerCore.h"
#include "Screens.h"

static const char* VERSION = "0.2.0";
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

// Uploads and setup run after a restart, without Bluetooth, to leave memory for WiFi.
enum Mode : uint8_t { DRIVE, UPLOAD, UPLOAD_AUTO, SETUP };
static const double HOME_METRES = 200;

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

static const char* const KEYS[] = {"ssid", "pass", "wdg_key", "wigle_name", "wigle_token"};
static std::string saved_(const char* key) { return prefs.isKey(key) ? std::string(prefs.getString(key).c_str()) : std::string(); }
static bool wantsWdg() { return !saved_("wdg_key").empty(); }
static bool wantsWigle() { return !saved_("wigle_name").empty() && !saved_("wigle_token").empty(); }
static bool uploadReady() { return !saved_("ssid").empty() && (wantsWdg() || wantsWigle()); }

static std::vector<std::string> readLines(const char* path) {
  std::vector<std::string> v;
  if (!SD.exists(path)) return v;
  File f = SD.open(path);
  while (f && f.available()) { String s = f.readStringUntil('\n'); s.trim(); v.emplace_back(s.c_str()); }
  if (f) f.close();
  return v;
}

// Moves anything filled in on the card into the Cardputer's own memory.
static void importConfig() {
  bool any = false;
  for (const std::string& l : readLines(CONFIG)) {
    std::string k, v;
    if (!mc::setting(l, k, v)) continue;
    for (const char* key : KEYS) if (k == key && prefs.putString(key, v.c_str())) any = true;
  }
  if (any) { SD.remove(CONFIG); Serial.println("Settings moved off the card"); }  // an empty one is made at the next mount
}

// Finished drives that at least one service has not had yet.
static std::vector<std::string> unsentFiles(const char* id) {
  std::vector<std::string> v;
  const std::vector<std::string> done = readLines(SENT);
  File dir = SD.open(DIR);
  while (File f = dir ? dir.openNextFile() : File()) {
    const std::string n = f.name(), base = n.substr(n.rfind('/') + 1);  // npos + 1 is 0
    const bool drive = base.compare(0, 6, "drive_") == 0 && base.size() > 4 && base.compare(base.size() - 4, 4, ".csv") == 0 && f.size() > 400;
    f.close();
    if (drive && std::find(done.begin(), done.end(), std::string(id) + " " + base) == done.end()) v.push_back(base);
  }
  std::sort(v.begin(), v.end());
  return v;
}
static int countUnsent() {
  const size_t a = wantsWdg() ? unsentFiles("wdg").size() : 0, b = wantsWigle() ? unsentFiles("wigle").size() : 0;
  return (int)std::max(a, b);
}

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
              "# Easier: press S on the Cardputer and use your phone.\n"
              "# Or fill in what you use here. It is moved into the Cardputer\n"
              "# the next time it starts, and removed from this card.\n"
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
static uint32_t bridgeAt = 0, busyAt = 0;  // last time with the bridge, last time anything was pressed or stopped
static double homeLat = 0, homeLon = 0;
static bool homeKnown = false, uploadSet = false, holdUpload = false, holdStart = false;
static int toSend = 0;
static bool picking = false, autoStart = false;
static char note[48] = "";

static void say(const char* s, uint32_t ms = 4000) { snprintf(note, sizeof(note), "%s", s); noteUntil = millis() + ms; }

static bool atHome() {
  return homeKnown && gps.fix.at && mc::metres(gps.fix.lat, gps.fix.lon, homeLat, homeLon) < HOME_METRES;
}

static void restartInto(Mode m) {
  closeLog();
  prefs.putUChar("mode", m);
  // Where we are now becomes "home" if the WiFi can be joined from here.
  if (gps.fix.at && millis() - gps.fix.at < 180000) { prefs.putDouble("nearLat", gps.fix.lat); prefs.putDouble("nearLon", gps.fix.lon); }
  else { prefs.remove("nearLat"); prefs.remove("nearLon"); }
  delay(100);
  ESP.restart();
}

static void startDrive() {
  if (!sdOk) { say("Put in an SD card first"); return; }
  if (!target) { picking = true; return; }
  seen.clear();
  wifiCount = bleCount = saved = 0;
  driveStart = driveEnd = millis();
  acked = -1;
  bridgeAt = millis();
  driving = true;
}
static void stopDrive() {
  driving = false;
  closeLog();
  char t[48];
  snprintf(t, sizeof(t), "Saved %lu rows", (unsigned long)saved);
  say(t);
  busyAt = millis();
  if (sdOk) toSend = countUnsent();
  holdUpload = false;  // a new drive earns new tries
  prefs.putUChar("fails", 0);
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
  const bool counting = !driving && !holdUpload && uploadSet && toSend && atHome();
  busyAt = t;
  if (level == 3) { level = 0; M5Cardputer.Display.setBrightness(levels[0]); return; }  // any key wakes a dark screen
  if (counting && !picking && !enter) { holdUpload = true; say("Cancelled. Press U to send later"); return; }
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
    if (!uploadSet) { say("Press S to set up uploads first"); return; }
    restartInto(UPLOAD);
  } else if (c == 's') {
    restartInto(SETUP);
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

// True when nothing went wrong, also when there was nothing to send.
// learnHome: only when asked for by hand, so home cannot drift.
static bool uploadAll(bool learnHome) {
  if (!mountSd()) { tell("No SD card"); return false; }
  importConfig();
  const std::string ssid = saved_("ssid"), pass = saved_("pass"), wdg = saved_("wdg_key"), name = saved_("wigle_name"), token = saved_("wigle_token");
  if (!uploadReady()) { tell("Press S to set up uploads first"); return false; }
  tell("Joining " + ssid);
  WiFi.mode(WIFI_STA);
  WiFi.begin(ssid.c_str(), pass.c_str());
  for (uint32_t t = millis(); WiFi.status() != WL_CONNECTED;) {
    if (cancelled()) return false;
    if (millis() - t > 25000) { tell("Could not join. S sets it up again"); return false; }
    delay(100);
  }
  if (learnHome && prefs.isKey("nearLat")) {
    prefs.putDouble("homeLat", prefs.getDouble("nearLat"));
    prefs.putDouble("homeLon", prefs.getDouble("nearLon"));
    tell("Joined. This is now home");
  } else if (!prefs.isKey("homeLat")) {
    tell("Joined, but no GPS: home not saved");
  }
  configTime(0, 0, "pool.ntp.org", "time.google.com");  // certificates need the date
  for (uint32_t t = millis(); time(nullptr) < 1700000000;) {
    if (cancelled()) return false;
    if (millis() - t > 20000) { tell("Could not get the time"); return false; }
    delay(100);
  }
  int sent = 0, failed = 0;
  auto service = [&](const char* id, const char* label, const char* host, const char* path, const std::string& auth) {
    for (const std::string& f : unsentFiles(id)) {
      const std::string key = std::string(id) + " " + f;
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
  else if (!sent && !failed) tell("WiFi works. Nothing new to send");
  else tell("Uploads done: " + std::to_string(sent) + (failed ? ", some failed" : ""));
  return go && !failed;
}

// ----------------------------------------------------------------- setup ----
// A small web page on the Cardputer's own WiFi, for typing on a phone.
static void setupPage() {
  tell("Looking for WiFi networks...");
  WiFi.mode(WIFI_STA);
  std::vector<std::string> names;
  const int n = WiFi.scanNetworks();
  for (int i = 0; i < n && names.size() < 20; ++i) {
    const std::string s = WiFi.SSID(i).c_str();
    if (!s.empty() && std::find(names.begin(), names.end(), s) == names.end()) names.push_back(s);
  }
  WiFi.scanDelete();
  char ssid[24], pass[12];
  snprintf(ssid, sizeof(ssid), "Biscuit-%04X", (unsigned)(esp_random() & 0xFFFF));
  snprintf(pass, sizeof(pass), "%08lu", (unsigned long)(esp_random() % 100000000));
  WiFi.mode(WIFI_AP);
  WiFi.softAP(ssid, pass, 1, 0, 1);  // one phone at a time
  delay(200);
  static DNSServer dns;
  static WebServer web(80);
  dns.start(53, "*", WiFi.softAPIP());  // makes phones open the page by themselves
  static bool finished = false;
  static std::string page;
  auto have = [](const char* k) { return saved_(k).empty() ? "" : "saved, leave empty to keep"; };
  page = "<!doctype html><meta charset=utf-8><meta name=viewport content='width=device-width,initial-scale=1'><title>Biscuit setup</title>"
         "<style>body{font:17px system-ui;margin:0 auto;max-width:430px;padding:20px;background:#0b1416;color:#eaf4f2}label{display:block;margin:16px 0 5px}"
         "input,select{font:16px system-ui;width:100%;box-sizing:border-box;padding:12px;border-radius:9px;border:1px solid #3b5157;background:#152327;color:#fff}"
         "button{font:600 17px system-ui;width:100%;padding:14px;margin-top:22px;border:0;border-radius:9px;background:#4fe0a0;color:#0b1416}"
         ".x{background:#3b2526;color:#ff9b91}small{color:#9fb3b8}</style><h2>Biscuit manager setup</h2>"
         "<form method=post action=/save><label>Home WiFi <small>(2.4 GHz only)</small></label><select name=ssid><option value=''>";
  page += saved_("ssid").empty() ? "Choose your network" : "Keep " + mc::html(saved_("ssid"));
  page += "</option>";
  for (const std::string& s : names) page += "<option value=\"" + mc::html(s) + "\">" + mc::html(s) + "</option>";
  page += "</select><label>Or type its name</label><input name=other maxlength=32 autocapitalize=off autocorrect=off autocomplete=off>";
  auto input = [&](const char* label, const char* key, int max) {
    page += std::string("<label>") + label + "</label><input type=password autocomplete=off name=" + key + " maxlength=" + std::to_string(max) +
            " placeholder='" + have(key) + "'>";
  };
  input("WiFi password", "pass", 63);
  input("WDGWars API key <small>from your profile page</small>", "wdg_key", 128);
  input("WiGLE API name <small>optional</small>", "wigle_name", 128);
  input("WiGLE API token <small>optional</small>", "wigle_token", 128);
  page += "<button>Save and test</button></form><form method=post action=/forget><button class=x>Forget everything saved</button></form>"
          "<p><small>Kept in the Cardputer's memory, not on the SD card. Not encrypted, so forget it before lending it out.</small></p>";
  web.on("/", HTTP_GET, [] { web.sendHeader("Cache-Control", "no-store"); web.send(200, "text/html", page.c_str()); });
  web.on("/save", HTTP_POST, [] {
    String s = web.arg("other").length() ? web.arg("other") : web.arg("ssid");
    if (s.length()) { prefs.putString("ssid", s); prefs.putString("pass", web.arg("pass")); }  // a new network may have no password
    else if (web.arg("pass").length()) prefs.putString("pass", web.arg("pass"));
    for (const char* k : {"wdg_key", "wigle_name", "wigle_token"}) { String v = web.arg(k); v.trim(); if (v.length()) prefs.putString(k, v); }
    web.send(200, "text/html", "<meta name=viewport content='width=device-width'><body style='font:18px system-ui;padding:20px'><h2>Saved</h2>Look at the Cardputer: it is trying the WiFi now.");
    prefs.putUChar("mode", UPLOAD);
    prefs.putUChar("fails", 0);
    finished = true;
  });
  web.on("/forget", HTTP_POST, [] {
    for (const char* k : KEYS) prefs.remove(k);
    for (const char* k : {"homeLat", "homeLon", "nearLat", "nearLon"}) prefs.remove(k);
    web.send(200, "text/html", "<meta name=viewport content='width=device-width'><body style='font:18px system-ui;padding:20px'><h2>Forgotten</h2>");
    finished = true;
  });
  web.onNotFound([] { web.sendHeader("Location", "http://192.168.4.1/"); web.send(302, "text/plain", ""); });
  web.begin();
  char qr[80];
  snprintf(qr, sizeof(qr), "WIFI:T:WPA;S:%s;P:%s;;", ssid, pass);
  ui::setup(canvas, ssid, pass, qr);
  canvas.pushSprite(0, 0);
  const uint32_t from = millis();
  uint32_t doneAt = 0;
  while (millis() - from < 900000) {
    dns.processNextRequest();
    web.handleClient();
    if (finished && !doneAt) doneAt = millis();
    if (doneAt && millis() - doneAt > 1500) break;  // time for the phone to get the answer
    if (cancelled()) break;
    delay(2);
  }
  WiFi.softAPdisconnect(true);
  ESP.restart();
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

  const uint8_t mode = prefs.getUChar("mode", DRIVE);
  if (mode != DRIVE) prefs.putUChar("mode", DRIVE);  // first, so a failure cannot repeat for ever
  if (mode == SETUP) setupPage();
  if (mode == UPLOAD || mode == UPLOAD_AUTO) {
    const bool ok = uploadAll(mode == UPLOAD);
    const uint8_t fails = prefs.getUChar("fails", 0);
    prefs.putUChar("fails", ok ? 0 : (uint8_t)(fails < 250 ? fails + 1 : fails));
    prefs.putBool("stay", true);  // no auto start until we have left home
    show(-1, true);
    delay(300);
    const uint32_t from = millis();
    for (;;) {
      M5Cardputer.update();
      if (M5Cardputer.Keyboard.isChange() && M5Cardputer.Keyboard.isPressed()) ESP.restart();
      if (mode == UPLOAD_AUTO && millis() - from > 8000) ESP.restart();
      delay(20);
    }
  }
  holdStart = prefs.getBool("stay", false);
  if (holdStart) prefs.putBool("stay", false);

  autoStart = prefs.getBool("auto", false);
  target = prefs.getULong64("bridge", 0);
  targetType = prefs.getUChar("type", 0);
  picking = !target;
  if (mountSd()) importConfig();
  uploadSet = uploadReady();
  homeKnown = prefs.isKey("homeLat");
  if (homeKnown) { homeLat = prefs.getDouble("homeLat"); homeLon = prefs.getDouble("homeLon"); }
  if (sdOk && uploadSet) toSend = countUnsent();
  holdUpload = prefs.getUChar("fails", 0) >= 3;  // stop trying until the next drive
  busyAt = millis();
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
  if (holdStart && homeKnown && gps.usable(t) && !atHome()) holdStart = false;
  if (autoStart && !autoDone && !holdStart && !driving && linked && sdOk && gps.usable(t)) { autoDone = true; startDrive(); }
  if (gps.sentences != sentences) { sentences = gps.sentences; talkAt = t; }

  if (linked) bridgeAt = t;
  static const uint32_t retryMs = prefs.getUChar("fails", 0) ? 600000 : 0;  // after a failure, wait 10 minutes
  mc::AutoState a;
  a.ready = uploadSet && sdOk && !picking && t > retryMs;
  a.home = atHome();
  a.driving = driving;
  a.unsent = toSend > 0;
  a.blocked = holdUpload;
  a.quietMs = t - (driving ? bridgeAt : busyAt);
  const mc::AutoStep step = mc::autoStep(a);
  if (step == mc::AUTO_SEND) {
    if (driving) stopDrive();
    if (toSend) { say("Home: sending your drives"); restartInto(UPLOAD_AUTO); }
  }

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
    s.toSend = uploadSet ? toSend : 0;
    s.page2 = t / 5000 % 2;
    if (step == mc::AUTO_COUNTDOWN) snprintf(s.note, sizeof(s.note), "Sending in %lu s. Any key cancels", (unsigned long)((mc::AUTO_IDLE_MS - a.quietMs) / 1000 + 1));
    else if (t < noteUntil) snprintf(s.note, sizeof(s.note), "%s", note);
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
