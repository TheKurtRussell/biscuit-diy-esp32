#include <cstdio>
#include "../BiscuitManagerADV/ManagerCore.h"
#include "../BiscuitManagerTab5/src/Recap.h"
#include "../BiscuitManagerTab5/src/Turf.h"
#define CHECK(x) do { if (!(x)) { printf("FAILED line %d: %s\n", __LINE__, #x); return 1; } } while (0)
static mc::Fix fix(double lat, double lon, int sec) {
  mc::Fix f; f.valid = f.timeValid = true; f.lat = lat; f.lon = lon; f.year = 2026; f.month = 12; f.day = 29; f.hour = 23 ; f.minute = 58 ; f.second = 0;
  f.minute += sec / 60; f.second = sec % 60; if (f.minute > 59) { f.minute -= 60; f.hour = 0; f.day = 30; } return f;
}
static std::string row(int id, const char* name, const char* auth, int ch, int rssi, const mc::Fix& f) {
  mc::Record r; r.wifi = ch > 0; r.mac[4] = (uint8_t)(id >> 8); r.mac[5] = (uint8_t)id; r.name = name; r.auth = auth; r.channel = ch; r.rssi = rssi;
  std::string s = mc::csvRow(r, f); s.pop_back(); return s;
}
int main() {
  using namespace rc;
  CHECK(security("[OPEN][ESS]") == OPEN && security("[ESS]") == OPEN && security("[OWE][ESS]") == OWE && security("[WPA_WPA2_PSK][ESS]") == WPA2 && security("[WPA_PSK][ESS]") == WPA);
  CHECK(security("[WPA2_WPA3_PSK][ESS]") == WPA3 && security("[WPA2_ENTERPRISE][ESS]") == ENTERPRISE && security("[UNDEFINED][ESS]") == UNKNOWN && security("[WEP][ESS]") == WEP);
  CHECK(seconds(1970, 1, 1, 0, 0, 0) == 0 && seconds(2026, 12, 29, 23, 58, 0) == 1798588680);
  Recap r;
  const std::string head = mc::csvHeader("x");
  r.add(head.substr(0, head.find('\n'))); r.add(head.substr(head.find('\n') + 1));
  CHECK(!r.rows);
  r.add(row(1, "Cafe, \"Free\" WiFi", "[OPEN]", 6, -70, fix(28.5385, -81.379, 0)));
  r.add(row(2, "Home", "[WPA2_PSK]", 149, -60, fix(28.5385, -81.379, 1)));
  r.add(row(1, "Cafe, \"Free\" WiFi", "[OPEN]", 6, -50, fix(28.5395, -81.379, 10)) + "\r");
  r.add(row(3, "", "[WPA3_PSK]", 1, -80, fix(28.5405, -81.379, 20)));
  r.add(row(4, "Home", "[WPA2_PSK]", 36, -60, fix(28.5405, -81.379, 21)));
  r.add(row(1, "Tag", "", 0, -90, fix(28.5405, -81.379, 22)));            // Bluetooth may share an address with Wi-Fi
  r.add(row(5, "Far", "[WEP]", 11, -60, fix(28.6405, -81.379, 140)));      // 11 km in 2 minutes: a gap, not driven
  for (const char* bad : {"", "x", "aa:bb:cc:dd:ee:ff,,,,,,,,,,,,,", ",,,,,,,,,,,,,WIFI", "00:00:00:00:00:09,a,[OPEN],2026-12-29 23:58:00,6,2437,-50,,,0,0,,,WIFI"}) r.add(bad);
  r.addBoard("link,2"); r.addBoard("board,Node 1 2.4 GHz,900,400,1"); r.addBoard("junk");
  r.finish();
  CHECK(r.rows == 7 && r.count[0] == 3 && r.count[1] == 2 && r.count[2] == 1 && r.total() == 6 && r.entries.size() == 6 && r.spots.size() == 6);
  CHECK(r.sec[OPEN] == 1 && r.sec[WPA2] == 2 && r.sec[WPA3] == 1 && r.sec[WEP] == 1 && r.closed() == 4 && r.hidden == 1);
  CHECK(r.channel[6] == 1 && r.channel[149] == 1 && r.channel[36] == 1 && r.entries[0].rssi == -50 && !strcmp(r.name(r.entries[0]), "Cafe, \"Free\" WiFi"));
  CHECK(r.last - r.first == 140 && r.meters > 215 && r.meters < 230);
  CHECK(r.names.size() == 1 && r.names[0].second == "Home" && r.names[0].first == 2);
  CHECK(r.boards.size() == 1 && r.boards[0].heard == 900 && r.linkDrops == 2);
  // Many devices: the table grows and stays right.
  Recap b;
  for (int pass = 0; pass < 2; ++pass) for (int i = 0; i < 30000; ++i) b.add(row(i, "n", "[WPA2_PSK]", 1 + i % 11, -70, fix(28.5, -81.3, 0)));
  b.finish();
  CHECK(b.total() == 30000 && b.rows == 60000);
  Counter c; for (uint32_t v : {100u, 150u, 10u, 30u}) c.see(v);
  CHECK(c.sum == 80);
  std::vector<Board> n;
  CHECK(parseNodes("NODES:1:Node 1 2.4 GHz,9,4,1;Bridge 5 GHz,3,2,0", n) && n.size() == 2 && n[1].role == "Bridge 5 GHz" && n[0].drops == 1);
  CHECK(!parseNodes("NODES:2:a,1,1,1", n) && !parseNodes("NODES:1:a,1", n) && !parseNodes("NODES:1:", n));
  // Newer territory replaces only its own area.
  auto ans = [](const char* cells, const char* color) { return std::string("{\"ok\":true,\"grid_lat\":0.02,\"grid_lng\":0.02,\"grid_through\":\"2026-12-29 1\",\"gangs\":{\"7\":{\"name\":\"A\",\"color\":\"") + color + "\"},\"9\":{\"name\":\"B\",\"color\":\"#00ff00\"}},\"cells\":[" + cells + "]}"; };
  mp::Turf o, w;
  const std::string x = ans("{\"lat\":28.5,\"lng\":-81.4,\"gang_id\":7},{\"lat\":28.52,\"lng\":-81.4,\"gang_id\":7},{\"lat\":29.5,\"lng\":-81.4,\"gang_id\":7}", "#ff0000");
  const std::string y = ans("{\"lat\":28.5,\"lng\":-81.4,\"gang_id\":9},{\"lat\":29.5,\"lng\":-81.4,\"gang_id\":9}", "#ff0000");
  CHECK(!o.parse(x.data(), x.size()) && !w.parse(y.data(), y.size()));
  CHECK(o.merge(w, -82, 28, -81, 29) && o.cells.size() == 2);
  CHECK(o.teams[o.find(28.51, -81.39)->team].id == 9 && o.teams[o.find(29.51, -81.39)->team].id == 7 && !o.find(28.53, -81.39));
  CHECK(!o.merge(w, -82, 28, -81, 29));
  mp::Turf e; CHECK(e.merge(w, -82, 28, -81, 29) && e.cells.size() == 1);
  puts("recap OK");
}
