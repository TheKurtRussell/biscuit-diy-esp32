// What the 128x64 screen shows. Drawing only, so test/test_screen.cpp can
// render it on a PC. MIT License.
#pragma once
#include <stdint.h>
#include <stdio.h>
#include <string.h>

namespace sv {

struct State {
  bool linked = false, wifi = false, ble = false;
  uint32_t aps = 0, bts = 0, seconds = 0;
};

// Counts different devices with a table of 65536 marks. Two devices can share
// a mark, so long sessions read slightly low (about 4% at 5000 devices).
class Unique {
 public:
  bool add(const uint8_t mac[6], uint8_t kind) {
    uint32_t h = 2166136261u ^ kind;
    for (int i = 0; i < 6; ++i) h = (h ^ mac[i]) * 16777619u;
    h ^= h >> 15; h *= 0x85ebca6bu; h ^= h >> 13;
    uint8_t& b = marks_[(h >> 3) & 0x1FFF];
    const uint8_t bit = (uint8_t)(1u << (h & 7));
    if (b & bit) return false;
    b |= bit;
    return true;
  }
  void clear() { memset(marks_, 0, sizeof(marks_)); }
 private:
  uint8_t marks_[8192] = {};
};

inline void centered(u8g2_t* g, int x, int w, int y, const char* s) {
  u8g2_DrawStr(g, x + (w - (int)u8g2_GetStrWidth(g, s)) / 2, y, s);
}
inline void count(u8g2_t* g, int x, int w, int y, const char* label, uint32_t n, bool big) {
  char b[12];
  snprintf(b, sizeof(b), "%lu", (unsigned long)n);
  u8g2_SetFont(g, u8g2_font_6x12_tr);
  centered(g, x, w, y, label);
  u8g2_SetFont(g, big && n < 10000 ? u8g2_font_logisoso24_tn : u8g2_font_logisoso16_tn);
  centered(g, x, w, y + (big ? 30 : 21), b);
}

// shift moves everything down 0-3 pixels, so the picture does not burn in.
inline void draw(u8g2_t* g, const State& s, int shift) {
  const int W = u8g2_GetDisplayWidth(g), H = u8g2_GetDisplayHeight(g);
  const bool tall = H > W, on = s.wifi || s.ble;
  char t[16];
  snprintf(t, sizeof(t), "%lu:%02lu:%02lu", (unsigned long)(s.seconds / 3600), (unsigned long)(s.seconds / 60 % 60),
           (unsigned long)(s.seconds % 60));
  const char* state = on ? "SCANNING" : s.linked ? "LINKED" : "WAITING";
  // With nothing running, show the totals of the last scan.
  const bool showW = s.wifi || (!on && s.aps), showB = s.ble || (!on && s.bts), any = showW || showB;

  u8g2_ClearBuffer(g);
  u8g2_SetFontPosBaseline(g);
  u8g2_SetDrawColor(g, 1);
  u8g2_SetFont(g, u8g2_font_6x12_tr);
  if (tall) {
    centered(g, 0, W, 10 + shift, state);
    u8g2_DrawHLine(g, 0, 14 + shift, W);
    if (showW && showB) {
      count(g, 0, W, 34 + shift, "WiFi", s.aps, false);
      count(g, 0, W, 74 + shift, "Bluetooth", s.bts, false);
    } else if (any) {
      count(g, 0, W, 46 + shift, showW ? "WiFi" : "Bluetooth", showW ? s.aps : s.bts, true);
    } else {
      centered(g, 0, W, 58 + shift, s.linked ? "Ready" : "No link");
      if (!s.linked) centered(g, 0, W, 72 + shift, "yet");
    }
    if (on || any) {
      u8g2_DrawHLine(g, 0, 107 + shift, W);
      u8g2_SetFont(g, u8g2_font_6x12_tr);
      centered(g, 0, W, 121 + shift, t);
    }
  } else {
    u8g2_DrawStr(g, 0, 9 + shift, state);
    if (on || any) u8g2_DrawStr(g, W - (int)u8g2_GetStrWidth(g, t), 9 + shift, t);
    u8g2_DrawHLine(g, 0, 12 + shift, W);
    if (showW && showB) {
      count(g, 0, W / 2, 28 + shift, "WiFi", s.aps, false);
      count(g, W / 2, W / 2, 28 + shift, "Bluetooth", s.bts, false);
    } else if (any) {
      count(g, 0, W, 25 + shift, showW ? "WiFi" : "Bluetooth", showW ? s.aps : s.bts, true);
    } else {
      centered(g, 0, W, 40 + shift, s.linked ? "Ready" : "No link yet");
    }
  }
}

}  // namespace sv
