// What the 240x135 screen shows. Drawing only, so it can be previewed on a PC.
// MIT License.
#pragma once
#include <stdint.h>
#include <stdio.h>

namespace ui {

struct Choice { char mac[18]; int rssi; };

struct State {
  bool gpsTalking = false, fix = false, linked = false, sd = false, driving = false, confirmStop = false, autoStart = false;
  int toSend = 0;
  bool page2 = false;  // which half of the key hints
  int sats = 0, battery = -1, mph = 0;
  uint32_t wifi = 0, ble = 0, saved = 0, seconds = 0;
  char note[48] = "";
};

static const uint32_t BG = 0x0B1416, DIM = 0x7C9299, INK = 0xEAF4F2, OK = 0x4FE0A0, WARN = 0xFFC145, BAD = 0xFF6B5E, CYAN = 0x58D7F0, LINE = 0x24363B;

inline int chip(LovyanGFX& g, int x, const char* t, uint32_t color) {
  g.setFont(&fonts::Font2);
  g.setTextDatum(textdatum_t::top_left);
  g.fillSmoothCircle(x + 4, 9, 3, color);
  g.setTextColor(color);
  g.drawString(t, x + 11, 1);
  return x + 11 + g.textWidth(t) + 9;
}

inline void bar(LovyanGFX& g, const State& s) {
  char t[24];
  g.fillScreen(BG);
  if (!s.gpsTalking) snprintf(t, sizeof(t), "No GPS");
  else snprintf(t, sizeof(t), s.fix ? "GPS %d" : "GPS wait %d", s.sats);
  int x = chip(g, 2, t, !s.gpsTalking ? BAD : s.fix ? OK : WARN);
  x = chip(g, x, s.linked ? "Bridge" : "No bridge", s.linked ? OK : WARN);
  chip(g, x, s.sd ? "SD" : "No SD", s.sd ? OK : BAD);
  if (s.battery >= 0) {
    snprintf(t, sizeof(t), "%d%%", s.battery);
    g.setTextDatum(textdatum_t::top_right);
    g.setTextColor(s.battery < 20 ? BAD : DIM);
    g.drawString(t, 238, 1);
  }
  g.drawFastHLine(0, 19, 240, LINE);
}

inline void number(LovyanGFX& g, int x, const char* label, uint32_t n, uint32_t color) {
  char t[12];
  snprintf(t, sizeof(t), "%lu", (unsigned long)n);
  g.setTextDatum(textdatum_t::top_center);
  g.setFont(&fonts::Font2);
  g.setTextColor(DIM);
  g.drawString(label, x, 24);
  g.setFont(n < 100000 ? &fonts::FreeSansBold18pt7b : &fonts::FreeSansBold12pt7b);
  g.setTextColor(color);
  g.drawString(t, x, n < 100000 ? 43 : 48);
}

inline void home(LovyanGFX& g, const State& s) {
  char t[48];
  bar(g, s);
  number(g, 60, "WiFi", s.wifi, CYAN);
  number(g, 180, "Bluetooth", s.ble, WARN);
  g.drawFastHLine(0, 78, 240, LINE);

  g.setFont(&fonts::Font4);
  g.setTextDatum(textdatum_t::top_left);
  snprintf(t, sizeof(t), "%lu:%02lu:%02lu", (unsigned long)(s.seconds / 3600), (unsigned long)(s.seconds / 60 % 60), (unsigned long)(s.seconds % 60));
  if (s.driving) g.fillSmoothCircle(9, 94, 5, BAD);
  g.setTextColor(s.driving ? INK : DIM);
  g.drawString(t, s.driving ? 20 : 4, 83);
  g.setFont(&fonts::Font2);
  g.setTextDatum(textdatum_t::top_right);
  g.setTextColor(DIM);
  snprintf(t, sizeof(t), "%lu rows", (unsigned long)s.saved);
  g.drawString(t, 238, 80);
  if (!s.driving && s.toSend) {
    snprintf(t, sizeof(t), "%d to send%s", s.toSend, s.autoStart ? ", auto" : "");
    g.drawString(t, 238, 95);
  } else if (!s.driving && s.autoStart) g.drawString("auto start on", 238, 95);
  else if (s.fix) { snprintf(t, sizeof(t), "%d mph", s.mph); g.drawString(t, 238, 95); }

  g.fillRect(0, 114, 240, 21, s.confirmStop ? BAD : s.note[0] ? WARN : LINE);
  g.setTextDatum(textdatum_t::middle_center);
  g.setTextColor(s.confirmStop || s.note[0] ? BG : INK);
  g.drawString(s.confirmStop ? "Press ENTER again to stop"
               : s.note[0]   ? s.note
               : s.driving   ? "ENTER stop     B dim"
               : s.page2     ? "A auto start   S setup   B dim"
                             : "ENTER go   U send   P pair", 120, 125);
}

inline void pick(LovyanGFX& g, const State& s, const Choice* c, int n) {
  bar(g, s);
  g.setFont(&fonts::Font2);
  g.setTextDatum(textdatum_t::top_left);
  g.setTextColor(INK);
  g.drawString(n ? "Press a number to pair" : "Looking for your bridge...", 4, 23);
  for (int i = 0; i < n && i < 3; ++i) {
    char t[48];
    snprintf(t, sizeof(t), "%d   %s   %d", i + 1, c[i].mac, c[i].rssi);
    g.setTextColor(CYAN);
    g.drawString(t, 10, 43 + i * 17);
  }
  g.setTextColor(DIM);
  g.drawString("Wait for the bridge light to go solid.", 4, 99);
  g.drawString(n > 1 ? "Then only one should be left." : "Close the Biscuit app on your phone.", 4, 116);
}

inline void setup(LovyanGFX& g, const char* ssid, const char* pass, const char* qr) {
  g.fillScreen(BG);
  g.fillRect(4, 14, 107, 107, 0xFFFFFF);
  g.qrcode(qr, 8, 18, 99);
  g.setTextDatum(textdatum_t::top_left);
  g.setFont(&fonts::Font4);
  g.setTextColor(INK);
  g.drawString("Setup", 120, 3);
  g.setFont(&fonts::Font2);
  g.setTextColor(CYAN);
  g.drawString("Scan with camera", 120, 30);
  g.setTextColor(DIM);
  g.drawString("or join WiFi", 120, 47);
  g.setTextColor(INK);
  g.drawString(ssid, 120, 63);
  g.drawString(pass, 120, 79);
  g.setTextColor(DIM);
  g.drawString("then open", 120, 97);
  g.setTextColor(INK);
  g.drawString("192.168.4.1", 120, 113);
}

inline void upload(LovyanGFX& g, const char* title, const char* const* lines, int n, int percent, bool done) {
  g.fillScreen(BG);
  g.setFont(&fonts::Font4);
  g.setTextDatum(textdatum_t::top_left);
  g.setTextColor(INK);
  g.drawString(title, 4, 3);
  g.setFont(&fonts::Font2);
  for (int i = 0; i < n; ++i) { g.setTextColor(i == n - 1 ? CYAN : DIM); g.drawString(lines[i], 4, 31 + i * 16); }
  if (percent >= 0) {
    g.drawRect(4, 98, 232, 10, LINE);
    g.fillRect(6, 100, 228 * percent / 100, 6, OK);
  }
  g.setTextColor(DIM);
  g.drawString(done ? "Any key to go back" : "Hold ENTER to cancel", 4, 117);
}

}  // namespace ui
