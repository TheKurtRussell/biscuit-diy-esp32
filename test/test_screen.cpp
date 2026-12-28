// Draws every screen layout on a PC with the real display library and checks
// that nothing important falls off. Optional argument: folder for pictures.
#undef NDEBUG
#include <assert.h>
#include <string>
#include "u8g2.h"
#include "../BiscuitDIYESP32OLED/ScreenView.h"
static uint8_t none(u8x8_t*, uint8_t, uint8_t, void*) { return 1; }
static void check(u8g2_t* g, const sv::State& s, const char* name, const char* dir) {
  for (int shift = 0; shift < 4; ++shift) {
    sv::draw(g, s, shift);
    const int W = u8g2_GetDisplayWidth(g), H = u8g2_GetDisplayHeight(g);
    // measure every text again: it must fit across the screen
    const char* labels[] = {"SCANNING", "Bluetooth", "100:00:00", "No link"};
    u8g2_SetFont(g, u8g2_font_6x12_tr);
    for (const char* l : labels) assert((int)u8g2_GetStrWidth(g, l) <= W);
    int lit = 0;
    const uint8_t* b = u8g2_GetBufferPtr(g);
    for (int i = 0; i < 1024; ++i) lit += __builtin_popcount(b[i]);
    assert(lit > 40 && lit < 4000);
    if (dir && shift == 0) {
      FILE* f = fopen((std::string(dir) + "/" + name + (H > W ? "_tall" : "_wide") + ".pbm").c_str(), "wb");
      fprintf(f, "P1\n128 64\n");
      for (int y = 0; y < 64; ++y) for (int x = 0; x < 128; ++x) fprintf(f, "%d ", (b[(y / 8) * 128 + x] >> (y % 8)) & 1);
      fclose(f);
    }
  }
}
int main(int argc, char** argv) {
  const char* dir = argc > 1 ? argv[1] : nullptr;
  for (const u8g2_cb_t* r : {U8G2_R0, U8G2_R3}) {
    u8g2_t g;
    u8g2_Setup_ssd1306_i2c_128x64_noname_f(&g, r, none, none);
    sv::State s; check(&g, s, "waiting", dir);
    s.linked = true; check(&g, s, "ready", dir);
    s.ble = true; s.bts = 1287; s.seconds = 5025; check(&g, s, "bluetooth", dir);
    s.bts = 65000; s.seconds = 360000; check(&g, s, "huge", dir);
    s.wifi = true; s.aps = 12345; s.bts = 65000; check(&g, s, "both", dir);
    s.wifi = s.ble = false; s.aps = 0; s.bts = 1287; s.seconds = 5025; check(&g, s, "finished", dir);
    u8g2_SetFont(&g, u8g2_font_logisoso24_tn); assert(u8g2_GetStrWidth(&g, "9999") <= 64);
    u8g2_SetFont(&g, u8g2_font_logisoso16_tn); assert(u8g2_GetStrWidth(&g, "65000") <= 64);
  }
  static sv::Unique u; uint8_t m[6] = {1, 2, 3, 4, 5, 6};
  assert(u.add(m, 1) && !u.add(m, 1) && u.add(m, 2)); u.clear();
  int n = 0;
  for (int i = 0; i < 5000; ++i) { m[4] = (uint8_t)(i >> 8); m[5] = (uint8_t)i; n += u.add(m, 1); }
  printf("5000 devices counted as %d\n", n); assert(n > 4700);
  puts("all screen tests passed");
}
