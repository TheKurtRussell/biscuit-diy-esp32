// Checks a Tab5 before the manager goes on it: radio chip version, Bluetooth and
// the Biscuit bridge, the GPS on Port A, the SD card and the battery.
//
// It never updates the radio chip (ESP32-C6), never changes a charging setting
// and never starts a scan on the bridge. SquachWatch stays in the first app slot.
//
// Unofficial. Not made or endorsed by Biscuit Shop, M5Stack or SquachWatch.
// MIT License, no warranty.
#include <Arduino.h>
#include <M5GFX.h>
#include <NimBLEDevice.h>
#include <SD.h>
#include <SPI.h>
#include <atomic>
#include <esp32-hal-hosted.h>
#include <esp_ota_ops.h>
#include "ManagerCore.h"

static const char* VERSION = "0.1.0";
static const char* SVC_UUID = "4fafc201-1fb5-459e-8fcc-c5c9c331914b";
static const char* CMD_UUID = "beb5483e-36e1-4688-b7f5-ea07361b26a8";
static const char* RSP_UUID = "beb5483e-36e1-4688-b7f5-ea07361b26a9";

// The Tab5's internal I2C bus, opened by M5GFX. Only the screen task uses it.
static const int I2C = 1;
static const uint8_t EXP2 = 0x44, EXP_OUT = 0x05, WLAN_POWER = 1, CHARGE_ENABLE = 0x80, POWER_CHIP = 0x41;

static M5GFX lcd;

// ------------------------------------------------------------------ rows ----
enum Mark : uint8_t { WAIT, GOOD, BAD };
struct Row { const char* name; Mark mark; char text[96]; };
static Row rows[] = {
    {"Radio chip", WAIT, "Starting..."},
    {"Bluetooth", WAIT, "Waiting for the radio chip"},
    {"Bridge", WAIT, "Waiting for Bluetooth"},
    {"GPS", WAIT, "Nothing heard on Port A yet"},
    {"SD card", WAIT, "Looking for a card"},
    {"Battery", WAIT, "Reading"},
};
enum { RADIO, BT, BRIDGE, GPS, CARD, BATTERY, ROWS };
static portMUX_TYPE rowLock = portMUX_INITIALIZER_UNLOCKED;

static void set(int i, Mark m, const char* fmt, ...) {
  char t[sizeof(rows[0].text)];
  va_list a;
  va_start(a, fmt);
  vsnprintf(t, sizeof(t), fmt, a);
  va_end(a);
  portENTER_CRITICAL(&rowLock);
  const bool changed = rows[i].mark != m || strcmp(rows[i].text, t);
  rows[i].mark = m;
  memcpy(rows[i].text, t, sizeof(t));
  portEXIT_CRITICAL(&rowLock);
  if (changed) Serial.printf("%s: %s\n", rows[i].name, t);
}

// ------------------------------------------------------ radio, Bluetooth ----
static std::atomic<bool> testBridge{false}, bridgeSeen{false}, bridgeTested{false};
static std::atomic<uint32_t> answers{0};

static bool tryBridge(const NimBLEAddress& at) {
  set(BRIDGE, WAIT, "Connecting to %s", at.toString().c_str());
  NimBLEClient* c = NimBLEDevice::createClient();
  if (!c) { set(BRIDGE, BAD, "No memory for a connection"); return false; }
  c->setConnectTimeout(8000);
  const uint32_t from = millis();
  bool ok = false;
  if (!c->connect(at)) {
    set(BRIDGE, BAD, "Found, but connecting failed (%d)", c->getLastError());
  } else {
    NimBLERemoteService* s = c->getService(SVC_UUID);
    NimBLERemoteCharacteristic* rsp = s ? s->getCharacteristic(RSP_UUID) : nullptr;
    NimBLERemoteCharacteristic* cmd = s ? s->getCharacteristic(CMD_UUID) : nullptr;
    answers = 0;
    ok = rsp && cmd && rsp->subscribe(true, [](NimBLERemoteCharacteristic*, uint8_t*, size_t, bool) { ++answers; });
    if (ok) {
      const unsigned ms = millis() - from, size = c->getMTU();
      // "Stop" is harmless when nothing is running, and the bridge confirms it.
      static const char stop[] = "CMD:stopscan:\n";
      ok = cmd->writeValue((const uint8_t*)stop, sizeof(stop) - 1, true);
      for (int i = 0; ok && i < 60 && !answers; ++i) delay(50);
      ok = ok && answers;
      if (ok) set(BRIDGE, GOOD, "Works: connected in %u ms, packet size %u, answered", ms, size);
      else set(BRIDGE, BAD, "Connected, but it did not answer");
    } else {
      set(BRIDGE, BAD, "Connected, but it is not talking like a Biscuit");
    }
  }
  if (c->isConnected()) c->disconnect();
  for (int i = 0; i < 40 && c->isConnected(); ++i) delay(50);
  NimBLEDevice::deleteClient(c);
  return ok;
}

static void radioTask(void*) {
  uint32_t a = 0, b = 0, c = 0, ha, hb, hc;
  hostedGetHostVersion(&ha, &hb, &hc);
  const bool up = hostedInitBLE() || (delay(3000), hostedInitBLE());  // the link can need a second try
  hostedGetSlaveVersion(&a, &b, &c);
  if (!up) {
    if (a) set(RADIO, BAD, "Has %u.%u.%u, but Bluetooth would not switch on", (unsigned)a, (unsigned)b, (unsigned)c);
    else set(RADIO, BAD, "No answer from the radio chip");
    set(BT, BAD, "Not started");
    set(BRIDGE, WAIT, "Needs Bluetooth");
    vTaskDelete(nullptr);
  }
  const bool same = a == ha && b == hb;
  set(RADIO, same ? GOOD : BAD, "Version %u.%u.%u, this app expects %u.%u.%u", (unsigned)a, (unsigned)b, (unsigned)c,
      (unsigned)ha, (unsigned)hb, (unsigned)hc);
  // This waits for the chip for ever if it stays silent, so say so first.
  set(BT, WAIT, "Starting. If this stays here, it is not answering");
  NimBLEDevice::init("");
  NimBLEDevice::setMTU(517);
  NimBLEScan* scan = NimBLEDevice::getScan();
  scan->setActiveScan(false);
  scan->setInterval(100);
  scan->setWindow(80);
  scan->setMaxResults(100);
  set(BRIDGE, WAIT, "Looking. Turn the bridge on, and the Cardputer and phone app off");
  const NimBLEUUID svc(SVC_UUID);
  int best = 0;
  for (;;) {
    NimBLEScanResults r = scan->getResults(2000, false);
    const int n = r.getCount();
    if (n > best) best = n;
    set(BT, best ? GOOD : WAIT, best ? "Works: hears %d devices, %d at most" : "On, but nothing heard yet", n, best);
    NimBLEAddress at;
    int count = 0, rssi = -127;
    for (int i = 0; i < n; ++i) {
      const NimBLEAdvertisedDevice* d = r.getDevice(i);
      if (!d->isAdvertisingService(svc)) continue;
      ++count;
      if (d->getRSSI() > rssi) { rssi = d->getRSSI(); at = d->getAddress(); }
    }
    scan->clearResults();
    bridgeSeen = count > 0;
    if (count && testBridge) {
      testBridge = false;
      bridgeTested = tryBridge(at);
      delay(500);
    } else if (count && !bridgeTested) {
      set(BRIDGE, WAIT, "Found %d, strongest %s (%d dBm). Tap TEST BRIDGE", count, at.toString().c_str(), rssi);
    } else if (!count && testBridge) {
      testBridge = false;
      set(BRIDGE, WAIT, "None in range. Is the Cardputer or phone still connected?");
    }
  }
}

// ------------------------------------------------------------------- GPS ----
// Listens only: with no transmit pin set, trying both wires cannot hurt the GPS.
static void gpsTask(void*) {
  static mc::Nmea gps;
  static const struct { int8_t rx; uint32_t baud; } ways[] = {{54, 115200}, {53, 115200}, {54, 9600}, {53, 9600}};
  int way = 0;
  uint32_t since = 0, bytes = 0, last = 0, good = 0, talked = 0;
  bool open = false;
  for (;;) {
    const uint32_t t = millis();
    if (!open) {
      Serial1.end();
      Serial1.setRxBufferSize(4096);
      Serial1.begin(ways[way].baud, SERIAL_8N1, ways[way].rx, -1);
      open = true;
      since = t;
      bytes = 0;
    }
    while (Serial1.available()) { gps.feed((char)Serial1.read(), t); ++bytes; }
    if (gps.sentences != good) { good = gps.sentences; talked = t; }
    const bool talking = good && t - talked < 3000;
    if (!talking && t - since > 2500 && (!good || t - talked > 6000)) { way = (way + 1) % 4; open = false; }
    if (t - last > 1000) {
      last = t;
      const mc::Fix& f = gps.fix;
      if (!talking) set(GPS, WAIT, good ? "It stopped talking. Check the cable" : "Nothing heard on Port A. Fine until your GPS arrives");
      else if (gps.usable(t)) set(GPS, GOOD, "Position found, %d satellites (pin %d, speed %u)", f.sats, ways[way].rx, (unsigned)ways[way].baud);
      else set(GPS, GOOD, "Talking (pin %d, speed %u). No position yet, try outside", ways[way].rx, (unsigned)ways[way].baud);
    }
    delay(20);
  }
}

// --------------------------------------------------------------- SD card ----
static void cardTask(void*) {
  static const char* FILE_NAME = "/biscuit_tab5_test.bin";
  static uint8_t buf[16384];
  static const uint32_t SIZE = 1024 * 1024;
  for (;;) {
    SPI.begin(43, 39, 44, 42);  // clock, data in, data out, select
    if (!SD.begin(42, SPI, 25000000) && !SD.begin(42, SPI, 4000000)) {
      SD.end();
      set(CARD, WAIT, "No card, or not FAT32");
      delay(4000);
      continue;
    }
    set(CARD, WAIT, "Testing a 1 MB file");
    for (size_t i = 0; i < sizeof(buf); ++i) buf[i] = (uint8_t)(i * 31 + 7);
    uint32_t put = 0, got = 0, from = millis();
    File f = SD.open(FILE_NAME, FILE_WRITE);
    while (f && put < SIZE && f.write(buf, sizeof(buf)) == sizeof(buf)) put += sizeof(buf);
    if (f) f.close();
    const uint32_t writeMs = millis() - from + 1;
    bool same = true;
    from = millis();
    f = SD.open(FILE_NAME);
    for (size_t n; f && (n = f.read(buf, sizeof(buf))) > 0; got += n)
      for (size_t i = 0; i < n && same; ++i) same = buf[i] == (uint8_t)(i * 31 + 7);
    if (f) f.close();
    const uint32_t readMs = millis() - from + 1;
    SD.remove(FILE_NAME);
    const float gb = SD.cardSize() / 1e9f;
    const bool drives = SD.exists("/biscuit");
    SD.end();
    if (put == SIZE && got == SIZE && same) {
      set(CARD, GOOD, "Works: %.0f GB, reads %u KB/s, writes %u KB/s%s", gb, (unsigned)(got / readMs), (unsigned)(put / writeMs),
          drives ? ", has your drives" : "");
      vTaskDelete(nullptr);
    }
    set(CARD, BAD, "The test file came back wrong");
    delay(8000);
  }
}

// --------------------------------------------------------------- battery ----
static void readBattery() {
  static float ma = 0;
  static bool first = true;
  uint8_t v[2], i[2];
  const auto out = lgfx::i2c::readRegister8(I2C, EXP2, EXP_OUT, 100000);
  if (!out.has_value() || !lgfx::i2c::readRegister(I2C, POWER_CHIP, 0x02, v, 2, 400000).has_value() ||
      !lgfx::i2c::readRegister(I2C, POWER_CHIP, 0x01, i, 2, 400000).has_value()) {
    set(BATTERY, BAD, "The power chip did not answer");
    return;
  }
  const float volts = (uint16_t)(v[0] << 8 | v[1]) * 0.00125f;
  const float now = (int16_t)(i[0] << 8 | i[1]) * -0.5f;  // plus is charging
  ma = first ? now : ma + (now - ma) * 0.2f;
  first = false;
  static uint32_t at = 0;
  if (millis() - at < 1000) return;
  at = millis();
  const bool enabled = out.value() & CHARGE_ENABLE;
  const char* state = volts < 5 ? "no battery fitted" : ma > 30 ? "charging" : ma < -30 ? "running on battery" : "full or idle";
  set(BATTERY, enabled ? GOOD : BAD, "%.2f V, %+.0f mA: %s. Charger %s", volts, ma, state, enabled ? "on" : "OFF");
}

// ---------------------------------------------------------------- screen ----
struct Button { int x, w; const char* label; };
static const Button buttons[] = {{40, 560, "TEST BRIDGE"}, {680, 560, "BACK TO SQUACHWATCH"}};
static const int BY = 610, BH = 84;

static void drawButton(int i, const char* label, uint32_t color) {
  const Button& b = buttons[i];
  lcd.fillRoundRect(b.x, BY, b.w, BH, 14, color);
  lcd.setTextColor(TFT_WHITE, color);
  lcd.setTextDatum(middle_center);
  lcd.setFont(&fonts::FreeSansBold18pt7b);
  lcd.drawString(label, b.x + b.w / 2, BY + BH / 2);
}

static void drawRows() {
  static Row shown[ROWS] = {};
  static const uint32_t colors[] = {0xE0A030u, 0x35C46Au, 0xF05050u};
  static const char* words[] = {"...", "OK", "NO"};
  for (int i = 0; i < ROWS; ++i) {
    Row r;
    portENTER_CRITICAL(&rowLock);
    r = rows[i];
    portEXIT_CRITICAL(&rowLock);
    if (shown[i].name && shown[i].mark == r.mark && !strcmp(shown[i].text, r.text)) continue;
    shown[i] = r;
    const int y = 96 + i * 82;
    lcd.fillRoundRect(40, y, 1200, 74, 12, 0x1A2028u);
    lcd.fillRoundRect(54, y + 13, 84, 48, 10, colors[r.mark]);
    lcd.setFont(&fonts::FreeSansBold18pt7b);
    lcd.setTextDatum(middle_center);
    lcd.setTextColor(TFT_BLACK, colors[r.mark]);
    lcd.drawString(words[r.mark], 96, y + 37);
    lcd.setTextDatum(middle_left);
    lcd.setTextColor(TFT_WHITE, 0x1A2028u);
    lcd.drawString(r.name, 160, y + 37);
    lcd.setFont(&fonts::FreeSans18pt7b);
    if (lcd.textWidth(r.text) > 850) lcd.setFont(&fonts::FreeSans12pt7b);
    lcd.drawString(r.text, 372, y + 37);
  }
}

// SquachWatch's slot, or null if there is no whole app in it.
static const esp_partition_t* otherApp() {
  const esp_partition_t* p = esp_partition_find_first(ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_APP_OTA_0, nullptr);
  esp_app_desc_t d;
  return p && p != esp_ota_get_running_partition() && esp_ota_get_partition_description(p, &d) == ESP_OK ? p : nullptr;
}

static void onTap(int x, int y) {
  static uint32_t sure = 0;
  if (y < BY - 10 || y > BY + BH + 10) return;
  if (x < 640) {
    set(BRIDGE, WAIT, "Looking for the bridge");
    bridgeTested = false;
    testBridge = true;
    return;
  }
  if (millis() > sure) {
    sure = millis() + 4000;
    drawButton(1, "TAP AGAIN TO GO BACK", 0xA8541Cu);
    return;
  }
  sure = 0;
  const esp_partition_t* p = otherApp();
  if (p && esp_ota_set_boot_partition(p) == ESP_OK) {  // checks the whole app first
    drawButton(1, "RESTARTING", 0x2F6FB0u);
    delay(500);
    ESP.restart();
  }
  drawButton(1, "NOT FOUND: REINSTALL IT", 0xB03030u);
}

void setup() {
  Serial.begin(115200);
  Serial.setTxTimeoutMs(0);  // never wait for a computer that is not reading
  Serial.printf("\n=== Tab5 check %s ===\n", VERSION);
  lcd.init();  // also sets the board's power switches, with the charger on
  lcd.setRotation(1);
  lcd.setBrightness(140);
  lcd.fillScreen(0x0C1014u);
  lcd.setFont(&fonts::FreeSansBold24pt7b);
  lcd.setTextDatum(middle_left);
  lcd.setTextColor(TFT_WHITE, 0x0C1014u);
  lcd.drawString("Tab5 check", 40, 48);
  lcd.setFont(&fonts::FreeSans18pt7b);
  lcd.setTextDatum(middle_right);
  lcd.setTextColor(0x9AA6B2u, 0x0C1014u);
  lcd.drawString("Changes nothing on the radio chip or charger   0.1.0", 1240, 48);
  drawButton(0, buttons[0].label, 0x2F6FB0u);
  drawButton(1, otherApp() ? buttons[1].label : "SQUACHWATCH NOT FOUND", otherApp() ? 0x3A4552u : 0x5A3030u);
  drawRows();

  // Switch the radio chip off and on, as SquachWatch does, so it starts fresh.
  lgfx::i2c::bitOff(I2C, EXP2, EXP_OUT, WLAN_POWER, 100000);
  delay(300);
  const bool powered = lgfx::i2c::bitOn(I2C, EXP2, EXP_OUT, WLAN_POWER, 100000).has_value();
  delay(1500);
  if (powered) xTaskCreate(radioTask, "radio", 12288, nullptr, 2, nullptr);
  else set(RADIO, BAD, "Could not switch the radio chip on");
  xTaskCreate(gpsTask, "gps", 6144, nullptr, 2, nullptr);
  xTaskCreate(cardTask, "card", 8192, nullptr, 1, nullptr);
}

void loop() {
  static bool down = false;
  static uint32_t batteryAt = 0, resetAt = 0;
  lgfx::touch_point_t p;
  const bool touching = lcd.getTouch(&p, 1) > 0;
  if (touching && !down) { onTap(p.x, p.y); resetAt = millis() + 4500; }
  down = touching;
  if (resetAt && millis() > resetAt) {
    resetAt = 0;
    drawButton(1, otherApp() ? buttons[1].label : "SQUACHWATCH NOT FOUND", otherApp() ? 0x3A4552u : 0x5A3030u);
  }
  if (millis() - batteryAt > 200) { batteryAt = millis(); readBattery(); }
  drawRows();
  delay(15);
}
