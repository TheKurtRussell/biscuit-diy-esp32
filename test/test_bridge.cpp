// A pretend app on one side, the real ESP32 node protocol on the other.
#undef NDEBUG
#include <assert.h>
#include <algorithm>
#include <vector>
#include "../BiscuitBridgeC5/BridgeLink.h"
struct Fake : bl::Port {
  uint32_t t = 0; std::string rx;
  uint32_t now() override { return t; }
  size_t room() override { return 240; }
  bool notify(const uint8_t* d, size_t n) override { rx.append((const char*)d, n); return true; }
  void log(const char*) override {}
  std::string take() { std::string s; s.swap(rx); return s; }
};
static std::string w(Fake& p, bl::Link& l, const std::string& s) { l.onWrite(s.data(), s.size()); l.tick(); return p.take(); }
static std::string n(Fake& p, bl::Link& l, const std::string& s) { l.fromNode(s); l.tick(); return p.take(); }
int main() {
  Fake p; bl::Link l(p); const std::string A = "DATA:AP:Home,AA:BB:CC:00:00:01,6,-60,[WPA2_PSK]", B = "DATA:BT:Tag,11:22:33:44:55:66,-70,BLE";
  assert(!strcmp(l.nodeCommand(), "stopscan"));
  assert(n(p, l, A).empty());                                             // no app yet
  l.onSubscribe(); l.tick(); p.take(); w(p, l, "TIME:SYNC:2026-12-27T21:14:00-05:00:");
  assert(l.timeSync() == "TIME:SYNC:2026-12-27T21:14:00-05:00:");
  assert(n(p, l, A).empty());                                             // app not scanning
  assert(w(p, l, "CMD:wardriveall:") == "RSP:wardriveall:OK\nSTATUS:2:Scan started: wardriveall\n");
  assert(!strcmp(l.nodeCommand(), "wardriveall") && l.wifi5() && l.wifi24() && l.ble());
  assert(n(p, l, A) == A + "\n"); assert(n(p, l, A).empty());             // second node, same network: once
  assert(n(p, l, "DATA:AP:Home,AA:BB:CC:00:00:01,6,-50,[WPA2_PSK]").size());  // clearly stronger: again
  assert(n(p, l, B) == B + "\n"); assert(n(p, l, "DATA:BT:,11:22:33:44:55:67,-70,BLE,4C001005,SF=01").size());
  uint8_t m[6] = {9, 9, 9, 9, 9, 9}; l.ap(m, "Five", 149, -70, "[WPA3_PSK]"); l.tick();
  assert(p.take() == "DATA:AP:Five,09:09:09:09:09:09,149,-70,[WPA3_PSK]\n");
  for (const char* bad : {"", "DATA:AP:", "DATA:AP:x,AA:BB:CC:00:00:02,6,-60", "DATA:AP:x,AA-BB-CC-00-00-02,6,-60,[OPEN]", "DATA:AP:x,AA:BB:CC:00:00:02,999,-60,[OPEN]",
       "DATA:AP:x,AA:BB:CC:00:00:02,6,,[OPEN]", "DATA:AP:x,AA:BB:CC:00:00:02,6,-60,OPEN", "DATA:BT:x,zz:22:33:44:55:66,-70,BLE", "RSP:wardriveall:OK", "STATUS:1:Ready", "TIME:REQUEST:"})
    assert(n(p, l, bad).empty());                                          // node chatter never reaches the app
  w(p, l, "CMD:wardrive5g:"); assert(l.wifi5() && !l.wifi24() && !strcmp(l.nodeCommand(), "stopscan"));
  w(p, l, "CMD:wardrive:"); assert(!strcmp(l.nodeCommand(), "wardrive")); assert(n(p, l, B).empty()); assert(n(p, l, A).size());
  w(p, l, "CMD:btwardrive:"); assert(!strcmp(l.nodeCommand(), "btwardrive")); assert(n(p, l, A).empty()); assert(n(p, l, B).size());
  assert(w(p, l, "CMD:attack:type=deauth") == "RSP:attack:ERROR:unsupported\n");
  assert(w(p, l, "CMD:stopscan:") == "RSP:stopscan:OK\nSTATUS:1:Ready\n" && !strcmp(l.nodeCommand(), "stopscan"));
  w(p, l, "CMD:wardriveall:"); l.onDisconnect(); assert(!strcmp(l.nodeCommand(), "stopscan"));
  // lines cut anywhere arrive whole; oversized ones vanish without harming the next
  std::string all = A + "\n" + B + "\r\n" + std::string(500, 'x') + "\n" + A + "\n";
  for (size_t cut = 1; cut < 60; ++cut) {
    bl::LineBuffer b; std::vector<std::string> got;
    for (size_t i = 0; i < all.size(); i += cut)
      b.add((const uint8_t*)all.data() + i, std::min(cut, all.size() - i), [&](const char* s, size_t k) { got.emplace_back(s, k); });
    assert(got.size() == 3 && got[0] == A && got[1] == B && got[2] == A);
  }
  l.onSubscribe(); w(p, l, "CMD:wardriveall:"); srand(1);
  for (int i = 0; i < 200000; ++i) { std::string s = i % 2 ? "DATA:AP:" : "DATA:BT:"; for (int k = rand() % 240; k--;) s += ",:[]-0Aa\x80"[rand() % 9]; l.fromNode(s); l.tick(); p.take(); }
  puts("all bridge tests passed");
}
