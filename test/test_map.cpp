// Runs the map code on a real map file: test_map FILE [OUTPUT_FOLDER]
#include <zlib.h>
#include <chrono>
#include <cstdio>
#include "../BiscuitManagerTab5/src/MapCore.h"

static bool readFile(void* c, uint32_t at, void* d, uint32_t n) { return !fseek((FILE*)c, at, SEEK_SET) && fread(d, 1, n, (FILE*)c) == n; }
static size_t unpack(void* d, size_t dn, const void* s, size_t sn) {
  z_stream z{};
  inflateInit2(&z, -15);
  z.next_in = (Bytef*)s; z.avail_in = sn; z.next_out = (Bytef*)d; z.avail_out = dn;
  const int r = inflate(&z, Z_FINISH);
  inflateEnd(&z);
  return r == Z_STREAM_END ? z.total_out : 0;
}
#define CHECK(x) do { if (!(x)) { printf("FAILED line %d: %s\n", __LINE__, #x); return 1; } } while (0)

int main(int argc, char** argv) {
  CHECK(mp::File::tileId(0, 0, 0) == 0);
  CHECK(mp::File::tileId(1, 0, 0) == 1 && mp::File::tileId(1, 0, 1) == 2 && mp::File::tileId(1, 1, 1) == 3 && mp::File::tileId(1, 1, 0) == 4);
  CHECK(mp::File::tileId(12, 3423, 1763) == 19078479);  // from the PMTiles specification's tests
  const mp::World w = mp::project(28.538, -81.379);
  CHECK(fabs(mp::latitude(w.y) - 28.538) < 1e-6 && fabs(mp::longitude(w.x) + 81.379) < 1e-6);
  CHECK(mp::plain("Caf\xC3\xA9 \xE2\x80\x99s", 10) == "Cafe 's");
  if (argc < 2) { puts("map maths OK (no map file given)"); return 0; }

  FILE* f = fopen(argv[1], "rb");
  CHECK(f);
  mp::File m;
  m.read = readFile; m.inflate = unpack; m.ctx = f;
  CHECK(m.open());
  printf("covers %.2f %.2f to %.2f %.2f, detail %d\n", m.west, m.south, m.east, m.north, m.maxZoom);
  static mp::Painter p;
  std::vector<uint16_t> px(512 * 512);
  std::vector<mp::Label> l;
  for (int z = mp::MIN_ZOOM; z <= mp::MAX_ZOOM; ++z) {
    const uint32_t bx = w.x >> (mp::shift(z) + 9), by = w.y >> (mp::shift(z) + 9);
    const auto t = std::chrono::steady_clock::now();
    CHECK(p.block(m, z, bx, by, mp::NIGHT, px.data(), l));
    const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t).count();
    printf("zoom %d: %.1f ms, %d labels:", z, ms, (int)l.size());
    for (size_t i = 0; i < l.size() && i < 6; ++i) printf(" [%s]", l[i].text);
    puts("");
    CHECK(z < 9 || !l.empty());
  }
  // A damaged file must fail cleanly, never crash.
  static std::vector<uint8_t> copy;
  fseek(f, 0, SEEK_END); copy.resize(ftell(f)); rewind(f); CHECK(fread(copy.data(), 1, copy.size(), f) == copy.size());
  mp::File bad; bad.ctx = nullptr; bad.inflate = unpack;
  bad.read = [](void*, uint32_t at, void* d, uint32_t n) { if ((size_t)at + n > copy.size()) return false; memcpy(d, copy.data() + at, n); if (at > 2200 && n > 600) { ((uint8_t*)d)[n / 2] ^= 0x5A; ((uint8_t*)d)[n / 3] ^= 0x11; } return true; };
  CHECK(bad.open());
  for (int z = 8; z < 18; ++z) p.block(bad, z, w.x >> (mp::shift(z) + 9), w.y >> (mp::shift(z) + 9), mp::DAY, px.data(), l);
  puts("map OK");
}
