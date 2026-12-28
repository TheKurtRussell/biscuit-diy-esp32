// Plays the part of the app and checks the replies against the Biscuit Wiki.
#undef NDEBUG
#include <assert.h>
#include <stdlib.h>
#include <vector>
#include "../BiscuitDIYESP32/BiscuitLink.h"
struct Fake : bl::Port {
  uint32_t t = 0; size_t mtu = 240; bool busy = false; std::string rx; size_t biggest = 0; std::vector<std::string> logs;
  uint32_t now() override { return t; }
  size_t room() override { return mtu; }
  bool notify(const uint8_t* d, size_t n) override { if (busy) return false; rx.append((const char*)d, n); if (n > biggest) biggest = n; return true; }
  void log(const char* s) override { logs.push_back(s); }
  std::string take() { std::string s; s.swap(rx); return s; }
};
static void w(bl::Link& l, const std::string& s) { l.onWrite(s.data(), s.size()); l.tick(); }
int main() {
  Fake p; bl::Link l(p); uint8_t m[6] = {0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0xFF}, n[6] = {0x11, 0x22, 0x33, 0x44, 0x55, 0x66};
  l.tick(); assert(p.take().empty());                                   // silent until subscribed
  l.onSubscribe(); l.tick(); assert(p.take() == "TIME:REQUEST:\nSTATUS:1:Ready\n");
  p.t = 5000; l.tick(); assert(p.take() == "TIME:REQUEST:\n");
  w(l, "TIME:SYNC:2026-12-27T20:05:00-05:00:\n"); p.t = 11000; l.tick(); assert(p.take().empty());
  l.ap(m, "x", 1, -50, "[OPEN]"); l.tick(); assert(p.take().empty());   // not scanning
  w(l, "CMD:wardriveall:"); assert(p.take() == "RSP:wardriveall:OK\nSTATUS:2:Scan started: wardriveall\n");
  assert(l.wifi() && l.ble() && l.status().find("\"status\":2") != std::string::npos);
  l.ap(m, "MyWiFi", 6, -58, "[WPA2_PSK]"); l.bt(n, "My,Head\nphones", -72); l.tick();
  assert(p.take() == "DATA:AP:MyWiFi,AA:BB:CC:DD:EE:FF,6,-58,[WPA2_PSK]\nDATA:BT:My_Head_phones,11:22:33:44:55:66,-72,BLE\n");
  w(l, "CMD:wardriveall:\n"); p.take(); l.ap(m, "MyWiFi", 6, -57, "[WPA2_PSK]"); l.tick(); assert(p.take().empty());
  l.ap(m, "MyWiFi", 6, -45, "[WPA2_PSK]"); l.tick(); assert(!p.take().empty());   // stronger
  w(l, "CMD:stopscan:"); assert(p.take() == "RSP:stopscan:OK\nSTATUS:1:Ready\n" && !l.scanning());
  w(l, "CMD:wardrive:"); assert(l.wifi() && !l.ble()); w(l, "CMD:btwardrive:"); assert(!l.wifi() && l.ble());
  w(l, "CMD:sniffbt:type=all\r\nCMD:stopscan:\n"); assert(!l.scanning()); p.take();
  for (const char* c : {"attack", "ota", "portalstart", "wardrive5g", "flockwardrive"}) {
    p.logs.clear(); w(l, std::string("CMD:") + c + ":type=secret,password=hunter2");
    assert(p.take() == std::string("RSP:") + c + ":ERROR:unsupported\n" && !l.scanning());
    for (auto& s : p.logs) assert(s.find("hunter2") == std::string::npos);
  }
  // small MTU, busy link, flood: every line arrives whole and in order, nothing grows without limit
  w(l, "CMD:wardriveall:"); p.take(); p.mtu = 100; p.biggest = 0;
  for (int i = 0; i < 20; ++i) { m[5] = i; l.ap(m, "Net", 1, -60, "[OPEN]"); l.tick(); }
  l.tick(); std::string s = p.take(); size_t k = 0, c = 0;
  while (k < s.size()) { size_t e = s.find('\n', k); assert(e != std::string::npos && s.compare(k, 8, "DATA:AP:") == 0); k = e + 1; ++c; }
  assert(c == 20 && p.biggest <= 100);
  p.mtu = 20; m[0] = 1; l.ap(m, "A name that is quite long indeed", 1, -60, "[OPEN]"); for (int i = 0; i < 9; ++i) l.tick();
  s = p.take(); assert(s.back() == '\n' && p.biggest <= 100);
  p.busy = true; for (int i = 0; i < 5000; ++i) { m[4] = i >> 8; m[5] = i; l.ap(m, "Flood", 1, -60, "[OPEN]"); }
  assert(l.dropped() > 0); p.busy = false; p.mtu = 240; w(l, "CMD:stopscan:"); for (int i = 0; i < 20; ++i) l.tick();
  s = p.take(); assert(s.size() < 4000 && s.size() > 40 && s.substr(s.size() - 31) == "RSP:stopscan:OK\nSTATUS:1:Ready\n");
  w(l, "CMD:wardrive:"); l.onDisconnect(); assert(!l.scanning() && !l.subscribed()); l.tick();
  l.onSubscribe(); srand(1);
  for (int i = 0; i < 200000; ++i) { char d[256]; int q = rand() % 257; for (int j = 0; j < q; ++j) d[j] = rand(); if (q > 9 && i % 2) memcpy(d, "CMD:", 4); l.onWrite(d, q); l.tick(); p.take(); p.logs.clear(); }
  puts("all link tests passed");
}
