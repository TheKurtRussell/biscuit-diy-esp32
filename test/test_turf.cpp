// Runs the territory code on made-up answers in the site's format.
#include <cstdio>
#include "../BiscuitManagerTab5/src/Turf.h"
#define CHECK(x) do { if (!(x)) { printf("FAILED line %d: %s\n", __LINE__, #x); return 1; } } while (0)
static std::string answer(const std::string& cells, const char* grid = "0.02") {
  return std::string("{\"ok\":true,\"bbox\":[-87.7,24.35,-79.9,31.1],\"zoom\":8,\"compact\":true,\"solo_cells\":[[28.5,-81.4],[1,2]],\"grid_lat\":") + grid +
         ",\"grid_lng\":" + grid + ",\"zoom_skipped_hulls\":true,\"gang_hulls\":[],\"gangs\":{\"7\":{\"name\":\"Caf\\u00e9 \\\"Crew\\\"\",\"color\":\"#ff8800\",\"logo\":null,\"members\":[{\"a\":1}]},"
         "\"12\":{\"name\":\"Blue Team\",\"color\":\"#0044ff\"}},\"grid_through\":\"2026-12-29 23:10:00\",\"cells\":[" + cells + "]}";
}
int main() {
  mp::Turf t;
  const std::string good = answer("{\"lat\":28.52,\"lng\":-81.38,\"count\":120,\"users\":3,\"user_id\":5,\"relay\":null,\"towers\":0,\"gang_id\":7},"
                                  "{\"lat\":28.54,\"lng\":-81.38,\"count\":\"9\",\"gang_id\":\"7\"},{\"lat\":28.52,\"lng\":-81.36,\"count\":4,\"gang_id\":12},"
                                  "{\"lat\":28.5,\"lng\":-81.36,\"count\":4,\"gang_id\":null},{\"lat\":28.5,\"lng\":-81.4,\"gang_id\":99}");
  CHECK(!t.parse(good.data(), good.size()));
  CHECK(t.cells.size() == 3 && t.teams.size() == 2 && !strcmp(t.through, "2026-12-29 23:10:00"));
  const mp::Turf::Cell* c = t.find(28.5385, -81.3790);  // downtown Orlando: the square from 28.52, -81.38
  CHECK(c && c->count == 120 && !strcmp(t.teams[c->team].name, "Cafe \"Crew\"") && t.teams[c->team].color == 0xFF8800);
  CHECK(t.find(28.52, -81.38) == c && t.find(28.54, -81.37) && t.find(28.54, -81.37)->count == 9);
  CHECK(!t.find(28.51, -81.35) && !t.find(28.52, -81.3999));
  t.mine = 12;
  const std::string file = t.save();
  mp::Turf u;
  CHECK(u.load((const uint8_t*)file.data(), file.size()) && u.cells.size() == 3 && u.mine == 12 && u.find(28.53, -81.35)->team == 1);
  for (size_t n = 0; n < file.size(); n += 7) CHECK(!u.load((const uint8_t*)file.data(), n));
  // A cut or damaged answer must be refused or at least never crash.
  for (size_t n = 0; n < good.size(); ++n) CHECK(t.parse(good.data(), n));
  for (size_t i = 0; i < good.size(); ++i) for (char k : {'"', '{', ']', '\\', 'x'}) { std::string b = good; b[i] = k; t.parse(b.data(), b.size()); }
  const std::string grid = answer("", "0.02").replace(answer("").find("0.02,\"zoom"), 4, "0.05");
  CHECK(t.parse(grid.data(), grid.size()));
  const std::string no = "{\"ok\":false,\"error\":\"Missing or invalid API key\"}";
  CHECK(t.parse(no.data(), no.size()));
  // Every pixel of a block belongs to the square that find() gives, at each zoom.
  CHECK(!t.parse(good.data(), good.size()));
  std::vector<uint16_t> px(512 * 512);
  std::vector<mp::Label> l;
  const mp::World w = mp::project(28.5385, -81.3790);
  size_t named = 0;
  for (int z = 7; z <= 18; ++z) {
    std::fill(px.begin(), px.end(), 0);
    l.clear();
    const uint32_t bx = w.x >> (mp::shift(z) + 9), by = w.y >> (mp::shift(z) + 9);
    t.paint(z, bx, by, px.data(), l);
    if (z == 14) {  // each team is named once in the area around, whatever block it falls in
      std::vector<uint16_t> spare(512 * 512);
      for (int dy = -1; dy <= 1; ++dy) for (int dx = -1; dx <= 1; ++dx) { std::vector<mp::Label> k; t.paint(z, bx + dx, by + dy, spare.data(), k); named += k.size(); }
    }
    int wrong = 0, painted = 0;
    for (int y = 0; y < 512; y += 3) for (int x = 0; x < 512; x += 3) {
      const double lat = mp::latitude((uint32_t)((((uint64_t)by * 512 + y) << mp::shift(z)) + (1u << mp::shift(z)) / 2));
      const double lon = mp::longitude((uint32_t)((((uint64_t)bx * 512 + x) << mp::shift(z)) + (1u << mp::shift(z)) / 2));
      const bool in = t.find(lat, lon) != nullptr, is = px[y * 512 + x] != 0;
      painted += is;
      wrong += in != is;
    }
    CHECK(z < 9 || painted);
    CHECK(wrong < 700);  // only pixels that a border runs through
  }
  CHECK(named == 2);
  puts("territory OK");
}
