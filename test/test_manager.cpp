#undef NDEBUG
#include <assert.h>
#include <vector>
#include "../BiscuitManagerADV/ManagerCore.h"
#include "../BiscuitBridgeC5/BridgeLink.h"
using namespace mc;
static std::string nmea(const std::string& body) {
  uint8_t x = 0; for (char c : body) x ^= (uint8_t)c;
  char e[8]; snprintf(e, sizeof(e), "*%02X\r\n", x); return "$" + body + e;
}
static void feed(Nmea& g, const std::string& s, uint32_t t) { for (char c : s) g.feed(c, t); }
struct Port : bl::Port {
  std::vector<std::string> out; uint32_t t = 0;
  uint32_t now() override { return t; }
  bool notify(const uint8_t* d, size_t n) override { out.emplace_back((const char*)d, n); return true; }
  size_t room() override { return 60; }  // forces split lines
  void log(const char*) override {}
};
int main() {
  Nmea g;
  assert(!g.usable(0));
  feed(g, nmea("GNGGA,192345.000,2732.4567,N,08020.1234,W,1,11,0.9,4.2,M,-28.0,M,,"), 1000);
  feed(g, nmea("GNRMC,192345.000,A,2732.4567,N,08020.1234,W,31.0,344.1,281226,,,A"), 1000);
  assert(g.sentences == 2 && g.usable(1500) && !g.usable(4100));
  assert(fabs(g.fix.lat - 27.540945) < 1e-6 && fabs(g.fix.lon + 80.335390) < 1e-6);
  assert(g.fix.sats == 11 && g.fix.year == 2026 && g.fix.hour == 19 && fabs(g.fix.kmh - 57.4) < 0.1);
  feed(g, "$GNRMC,192346.000,V,,,,,,,281226,,,N*00\r\n", 2000); assert(g.fix.valid);  // bad checksum
  feed(g, nmea("GNRMC,192346.000,V,,,,,,,281226,,,N"), 2000); assert(!g.usable(2000));
  feed(g, nmea("GNRMC,192345.000,A,3352.1000,S,15112.6000,E,0.0,0.0,281226,,,A"), 3000);
  assert(g.fix.lat < -33.8 && g.fix.lon > 151.2);
  feed(g, std::string(500, 'x') + "$" + std::string(500, 'y') + "\r\n", 3000);  // noise
  feed(g, nmea("GNRMC,1923"), 3000); feed(g, nmea(""), 3000); feed(g, nmea("GPRMC"), 3000);

  // what the real bridge code sends arrives whole and reads back the same
  Port p; bl::Link link(p); link.onSubscribe();
  const std::string cmd = "CMD:wardriveall:\n"; link.onWrite(cmd.data(), cmd.size());
  link.fromNode("DATA:AP:My_Cafe,AA:BB:CC:00:11:22,6,-61,[WPA2_PSK]");
  link.fromNode("DATA:BT:Tag,10:20:30:40:50:60,-77,BLE,0201061AFF4C00");
  const uint8_t m5[6] = {1, 2, 3, 4, 5, 6}; link.ap(m5, "a,b", 149, -80, "[OPEN]");
  for (int i = 0; i < 20; ++i) link.tick();
  LineBuffer lb; std::vector<std::string> lines;
  for (auto& n : p.out) lb.add((const uint8_t*)n.data(), n.size(), [&](const char* s, size_t k) { lines.emplace_back(s, k); });
  std::vector<Record> rs; Record r;
  bool ok = false;
  for (auto& l : lines) { if (parseRecord(l, r)) rs.push_back(r); ok |= l == "RSP:wardriveall:OK"; }
  assert(ok && rs.size() == 3);
  assert(rs[0].wifi && rs[0].name == "My_Cafe" && rs[0].channel == 6 && rs[0].rssi == -61 && rs[0].auth == "[WPA2_PSK]" && rs[0].mac[5] == 0x22);
  assert(!rs[1].wifi && rs[1].name == "Tag" && rs[1].rssi == -77);
  assert(rs[2].channel == 149 && rs[2].name == "a_b");
  assert(parseRecord("DATA:AP:,AA:BB:CC:00:11:22,11,-90,[OPEN]", r) && r.name.empty());
  assert(parseRecord("DATA:AP:x,y,AA:BB:CC:00:11:22,11,-90,[OPEN]", r) && r.name == "x,y");
  for (const char* bad : {"", "DATA:AP:", "DATA:AP:x,AA:BB:CC:00:11:22", "DATA:AP:x,AA:BB:CC:00:11:22,", "DATA:AP:x,AA:BB:CC:00:11:22,999,-5,[]",
                          "DATA:AP:x,AA:BB:CC:00:11:2G,6,-5,[]", "DATA:BT:x,AA:BB:CC:00:11:22,zz,BLE", "STATUS:1:Ready", "DATA:STATS:1,2"})
    assert(!parseRecord(bad, r));

  Fix f; f.lat = 27.540945; f.lon = -80.33539; f.alt = 4.2f; f.hdop = 1; f.year = 2026; f.month = 12; f.day = 28; f.hour = 19; f.minute = 3; f.second = 5;
  assert(csvRow(rs[0], f) == "aa:bb:cc:00:11:22,My_Cafe,[WPA2_PSK][ESS],2026-12-28 19:03:05,6,2437,-61,27.540945,-80.335390,4.2,2.5,,,WIFI\n");
  assert(csvRow(rs[1], f) == "10:20:30:40:50:60,Tag,[LE],2026-12-28 19:03:05,0,,-77,27.540945,-80.335390,4.2,2.5,,,BLE\n");
  assert(frequency(149) == 5745 && frequency(14) == 2484);
  r.name = "say \"hi\", ok"; assert(csvRow(r, f).find("\"say \"\"hi\"\", ok\"") != std::string::npos);
  auto commas = [](const std::string& s) { int n = 0; for (char c : s) n += c == ','; return n; };
  const std::string h = csvHeader("0.1.0"); assert(commas(h.substr(h.find('\n'))) == 13 && commas(csvRow(rs[0], f)) == 13 && commas(csvRow(rs[1], f)) == 13);

  Seen s; assert(s.begin(32768));
  uint8_t m[6] = {2, 0, 0, 0, 0, 1};
  assert(s.check(m, true, -80) == Seen::NEW && s.check(m, false, -80) == Seen::NEW);
  assert(s.check(m, true, -76) == Seen::SAME && s.check(m, true, -74) == Seen::STRONGER && s.check(m, true, -80) == Seen::SAME);
  s.clear();
  int fresh = 0, again = 0;
  for (int pass = 0; pass < 2; ++pass)
    for (int i = 0; i < 20000; ++i) { m[3] = (uint8_t)(i >> 16); m[4] = (uint8_t)(i >> 8); m[5] = (uint8_t)i; (pass ? again : fresh) += s.check(m, true, -70) == Seen::NEW; }
  printf("20000 devices: %d new, %d counted twice on a second pass\n", fresh, again);
  assert(fresh >= 19990 && again < 4000);

  std::string k, v;
  assert(setting(" ssid = My Home WiFi \r", k, v) && k == "ssid" && v == "My Home WiFi");
  assert(setting("pass=a=b#c", k, v) && v == "a=b#c");
  assert(!setting("# ssid=x", k, v) && !setting("ssid=", k, v) && !setting("", k, v));
  assert(httpStatus("HTTP/1.1 202 Accepted\r\n") == 202 && httpStatus("junk") == 0);
  assert(fabs(metres(28.5, -81.4, 28.501, -81.4) - 111.2) < 0.5 && fabs(metres(28.5, -81.4, 28.5, -81.401) - 97.7) < 0.5);
  AutoState a; a.unsent = a.home = true; a.quietMs = 999999;
  assert(autoStep(a) == AUTO_WAIT); a.ready = true; assert(autoStep(a) == AUTO_SEND);
  a.quietMs = 1000; assert(autoStep(a) == AUTO_COUNTDOWN);
  a.blocked = true; assert(autoStep(a) == AUTO_WAIT); a.blocked = false;
  a.driving = true; a.quietMs = 89000; assert(autoStep(a) == AUTO_WAIT); a.quietMs = 90000; assert(autoStep(a) == AUTO_SEND);
  a.home = false; assert(autoStep(a) == AUTO_WAIT); a.driving = false; assert(autoStep(a) == AUTO_WAIT);
  a.home = true; a.unsent = false; assert(autoStep(a) == AUTO_WAIT);
  assert(html("<b>\"Kurt's\" & co\n") == "&lt;b&gt;&quot;Kurt&#39;s&quot; &amp; co");
  puts("all manager tests passed");
}
