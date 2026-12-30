// Reads a PMTiles v3 file of Protomaps vector tiles and draws it in blocks of
// 512 x 512 pixels. Needs no hardware: test/test_map.cpp runs it on a PC.
// MIT License.
#pragma once
#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <algorithm>
#include <functional>
#include <string>
#include <vector>

namespace mp {

static const int BLOCK = 512;
static const int MIN_ZOOM = 7, MAX_ZOOM = 18;

// ------------------------------------------------------------- positions ----
// The whole world is 2^32 wide and high (Web Mercator).
struct World { uint32_t x = 0, y = 0; };
inline World project(double lat, double lon) {
  lat = std::max(-85.0, std::min(85.0, lat));
  const double r = lat * M_PI / 180;
  World w;
  w.x = (uint32_t)(int64_t)((lon + 180) / 360 * 4294967296.0);
  w.y = (uint32_t)(int64_t)((1 - log(tan(r) + 1 / cos(r)) / M_PI) / 2 * 4294967296.0);
  return w;
}
inline double latitude(uint32_t y) { return atan(sinh(M_PI * (1 - 2 * (y / 4294967296.0)))) * 180 / M_PI; }
inline double longitude(uint32_t x) { return x / 4294967296.0 * 360 - 180; }
// World units in one pixel at a zoom level (the world is 256 * 2^zoom pixels).
inline int shift(int zoom) { return 24 - zoom; }

// --------------------------------------------------------------- drawing ----
struct Pixels { uint16_t* p; int w, h, stride; };  // RGB565, normal byte order

inline uint16_t rgb(uint32_t c) { return (uint16_t)((c >> 8 & 0xF800) | (c >> 5 & 0x07E0) | (c >> 3 & 0x1F)); }
inline uint16_t mix(uint16_t back, uint16_t c, uint32_t a) {  // a: 0 to 32
  const uint32_t m = 0x07E0F81F;
  const uint32_t b = (back | (uint32_t)back << 16) & m, f = (c | (uint32_t)c << 16) & m;
  const uint32_t r = ((b * (32 - a) + f * a) >> 5) & m;
  return (uint16_t)(r | r >> 16);
}

// A line with round ends and soft edges.
inline void stroke(const Pixels& s, float x0, float y0, float x1, float y1, float half, uint16_t c) {
  const float r = half + 0.5f;
  if (std::max(x0, x1) < -r || std::min(x0, x1) > s.w + r || std::max(y0, y1) < -r || std::min(y0, y1) > s.h + r) return;
  const float dx = x1 - x0, dy = y1 - y0, len2 = dx * dx + dy * dy, len = sqrtf(len2);
  const float left = std::min(x0, x1) - r, right = std::max(x0, x1) + r;
  const int ya = std::max(0, (int)ceilf(std::min(y0, y1) - r)), yb = std::min(s.h - 1, (int)floorf(std::max(y0, y1) + r));
  const float inv = len2 > 1e-6f ? 1 / len2 : 0;
  for (int y = ya; y <= yb; ++y) {
    float a = left, b = right;
    if (len > 1e-3f && fabsf(dy) > 1e-3f) {  // where this row crosses the band around the line
      const float mid = x0 + (y - y0) * dx / dy, reach = r * len / fabsf(dy);
      a = std::max(a, mid - reach);
      b = std::min(b, mid + reach);
    }
    const int xa = std::max(0, (int)ceilf(a)), xb = std::min(s.w - 1, (int)floorf(b));
    uint16_t* row = s.p + (size_t)y * s.stride;
    for (int x = xa; x <= xb; ++x) {
      const float px = x - x0, py = y - y0;
      const float t = std::max(0.f, std::min(1.f, (px * dx + py * dy) * inv));
      const float ex = px - t * dx, ey = py - t * dy, d2 = ex * ex + ey * ey;
      if (d2 >= r * r) continue;
      const float in = half - 0.5f;
      if (in > 0 && d2 <= in * in) { row[x] = c; continue; }
      const float cover = std::min(std::min(1.f, 2 * half), r - sqrtf(d2));
      if (cover > 0) row[x] = mix(row[x], c, (uint32_t)(cover * 32));
    }
  }
}
inline void dot(const Pixels& s, int cx, int cy, int r, uint16_t c) {
  for (int y = std::max(0, cy - r); y <= std::min(s.h - 1, cy + r); ++y)
    for (int x = std::max(0, cx - r); x <= std::min(s.w - 1, cx + r); ++x)
      if ((x - cx) * (x - cx) + (y - cy) * (y - cy) <= r * r + r / 2) s.p[(size_t)y * s.stride + x] = c;
}

struct Theme {
  uint32_t land, water, green, building, minor, major, highway, rail, runway, none, text, halo, roadText;
};
static const Theme NIGHT = {0x12161C, 0x173A57, 0x17291E, 0x1D242D, 0x3D4754, 0x74808F, 0xC98A3C, 0x4A4058, 0x2C3440, 0x0A0C0F, 0xF2F5F8, 0x0A0D11, 0xB9C3CE};
static const Theme DAY = {0xF3F1EA, 0x9CC9E8, 0xCFE5C4, 0xE2DDD2, 0xFFFFFF, 0xFFE08A, 0xF2994A, 0xB8AEC4, 0xD5D9E0, 0xD8D8D4, 0x1A1F26, 0xFFFFFF, 0x3C4652};

struct Label {
  enum Kind : uint8_t { CITY, TEAM, TOWN, AREA, SHIELD, ROAD, STREET };  // also the order they are placed in
  int16_t x, y;  // inside the block
  Kind kind;
  uint8_t rank;
  uint32_t color = 0;  // teams only
  char text[38];
};

// The screen fonts only have plain letters: drop accents, replace the rest.
inline std::string plain(const char* s, size_t n) {
  static const char* latin = "AAAAAAACEEEEIIIIDNOOOOOxOUUUUYTsaaaaaaaceeeeiiiidnooooo/ouuuuyty";
  std::string r;
  for (size_t i = 0; i < n; ++i) {
    const uint8_t c = (uint8_t)s[i];
    if (c >= 32 && c < 127) r += (char)c;
    else if (c == 0xC3 && i + 1 < n && (uint8_t)s[i + 1] >= 0x80) r += latin[((uint8_t)s[++i] - 0x80) & 63];
    else if (c == 0xE2 && i + 2 < n && (uint8_t)s[i + 1] == 0x80) { r += (uint8_t)s[i + 2] < 0x96 ? '-' : (uint8_t)s[i + 2] < 0x9C ? '\'' : '"'; i += 2; }
    else if (c >= 0xC0) r += '?';
  }
  return r;
}

// ------------------------------------------------------------- map file -----
// Fills dst from the file. Returns false on a read error.
typedef bool (*ReadFn)(void* ctx, uint32_t offset, void* dst, uint32_t size);
// Unpacks raw deflate data. Returns the size, or 0 on failure.
typedef size_t (*InflateFn)(void* dst, size_t dstSize, const void* src, size_t srcSize);

struct Bytes {
  const uint8_t *p, *e;
  bool more() const { return p < e; }
  uint64_t num() {
    uint64_t v = 0;
    for (int s = 0; p < e && s < 64; s += 7) { const uint8_t b = *p++; v |= (uint64_t)(b & 127) << s; if (!(b & 128)) return v; }
    p = e;
    return v;
  }
  Bytes block() {
    const uint64_t n = num();
    const uint8_t* a = p;
    p = n > (uint64_t)(e - p) ? e : p + n;
    return {a, p};
  }
  void skip(int wire) {
    if (wire == 0) num();
    else if (wire == 2) block();
    else p = std::min(e, p + (wire == 1 ? 8 : wire == 5 ? 4 : (int)(e - p)));
  }
};

class File {
 public:
  ReadFn read = nullptr;
  InflateFn inflate = nullptr;
  void* ctx = nullptr;
  bool ok = false;
  int maxZoom = 0;
  double west = 0, south = 0, east = 0, north = 0;

  bool open() {
    ok = false;
    leaves_.clear();
    uint8_t h[127];
    if (!read(ctx, 0, h, sizeof(h)) || memcmp(h, "PMTiles", 7) || h[7] != 3) return false;
    const uint64_t rootAt = u64(h + 8), rootSize = u64(h + 16);
    leafAt_ = u64(h + 40);
    dataAt_ = u64(h + 56);
    if (h[97] != 2 || h[98] != 2 || h[99] != 1) return false;  // gzip inside and out, vector tiles
    maxZoom = h[101];
    west = i32(h + 102) / 1e7; south = i32(h + 106) / 1e7; east = i32(h + 110) / 1e7; north = i32(h + 114) / 1e7;
    if (!directory(rootAt, rootSize, root_)) return false;
    return ok = true;
  }

  // 1: found, 0: the map has nothing there, -1: could not be read.
  int tile(int z, uint32_t x, uint32_t y, std::vector<uint8_t>& out) {
    if (!ok) return -1;
    const uint64_t id = tileId(z, x, y);
    const std::vector<Entry>* dir = &root_;
    for (int depth = 0; depth < 4; ++depth) {
      const Entry* e = find(*dir, id);
      if (!e) return 0;
      if (e->run) return id < e->id + e->run ? (load(dataAt_ + e->offset, e->size, out) ? 1 : -1) : 0;
      if (!(dir = leaf(e->offset, e->size))) return -1;
    }
    return -1;
  }

  static uint64_t tileId(int z, uint32_t x, uint32_t y) {
    uint64_t id = ((1ull << (2 * z)) - 1) / 3;
    for (uint32_t s = z ? 1u << (z - 1) : 0; s; s >>= 1) {
      const uint32_t rx = (x & s) ? 1 : 0, ry = (y & s) ? 1 : 0;
      id += (uint64_t)s * s * ((3 * rx) ^ ry);
      if (!ry) {
        if (rx) { x = s - 1 - (x & (s - 1)); y = s - 1 - (y & (s - 1)); }
        std::swap(x, y);
      }
    }
    return id;
  }

 private:
  struct Entry { uint64_t id, offset; uint32_t size, run; };
  struct Leaf { uint64_t at; uint32_t used; std::vector<Entry> e; };
  std::vector<Entry> root_;
  std::vector<Leaf> leaves_;
  std::vector<uint8_t> packed_;
  uint64_t leafAt_ = 0, dataAt_ = 0;
  uint32_t clock_ = 0;

  static uint64_t u64(const uint8_t* p) { uint64_t v = 0; for (int i = 7; i >= 0; --i) v = v << 8 | p[i]; return v; }
  static int32_t i32(const uint8_t* p) { return (int32_t)(p[0] | p[1] << 8 | p[2] << 16 | (uint32_t)p[3] << 24); }

  bool load(uint64_t at, uint64_t size, std::vector<uint8_t>& out) {
    if (size < 18 || size > 4000000 || at + size > 0xFFFFFFFFull) return false;
    packed_.resize(size);
    if (!read(ctx, (uint32_t)at, packed_.data(), (uint32_t)size)) return false;
    const uint8_t *p = packed_.data(), *e = p + size;
    if (p[0] != 0x1F || p[1] != 0x8B) return false;
    const uint8_t flags = p[3];
    p += 10;
    if (flags & 4) p += std::min<size_t>(2 + (p[0] | p[1] << 8), e - p);
    for (int f : {8, 16}) if (flags & f) { while (p < e && *p) ++p; ++p; }
    if (flags & 2) p += 2;
    if (p + 8 >= e) return false;
    const uint32_t full = e[-4] | e[-3] << 8 | e[-2] << 16 | (uint32_t)e[-1] << 24;
    if (full > 12000000) return false;
    out.resize(full);
    return !full || inflate(out.data(), full, p, e - 8 - p) == full;
  }
  bool directory(uint64_t at, uint64_t size, std::vector<Entry>& v) {
    std::vector<uint8_t> raw;
    if (!load(at, size, raw)) return false;
    Bytes b{raw.data(), raw.data() + raw.size()};
    const uint64_t n = b.num();
    if (n > raw.size()) return false;
    v.assign(n, Entry());
    uint64_t id = 0;
    for (Entry& e : v) e.id = id += b.num();
    for (Entry& e : v) e.run = (uint32_t)b.num();
    for (Entry& e : v) e.size = (uint32_t)b.num();
    for (size_t i = 0; i < n; ++i) {
      const uint64_t o = b.num();
      v[i].offset = o ? o - 1 : i ? v[i - 1].offset + v[i - 1].size : 0;
    }
    return true;
  }
  const std::vector<Entry>* leaf(uint64_t at, uint32_t size) {
    for (Leaf& l : leaves_) if (l.at == at) { l.used = ++clock_; return &l.e; }
    if (leaves_.size() >= 8)
      leaves_.erase(std::min_element(leaves_.begin(), leaves_.end(), [](const Leaf& a, const Leaf& b) { return a.used < b.used; }));
    leaves_.push_back({at, ++clock_, {}});
    if (!directory(leafAt_ + at, size, leaves_.back().e)) { leaves_.pop_back(); return nullptr; }
    return &leaves_.back().e;
  }
  static const Entry* find(const std::vector<Entry>& d, uint64_t id) {
    auto it = std::upper_bound(d.begin(), d.end(), id, [](uint64_t v, const Entry& e) { return v < e.id; });
    return it == d.begin() ? nullptr : &*(it - 1);
  }
};

// ------------------------------------------------------------- one block ----
class Painter {
 public:
  // Draws block (bx, by) of a zoom level. Returns false if the file could not be read.
  bool block(File& f, int zoom, uint32_t bx, uint32_t by, const Theme& t, uint16_t* px, std::vector<Label>& labels,
             const std::function<void()>& ground = nullptr) {  // ground: paints under the roads
    labels.clear();
    const int z = std::min(zoom - 1, f.maxZoom), d = zoom - 1 - z;
    const int got = f.tile(z, bx >> d, by >> d, raw_);
    if (got < 0) return false;
    out_ = {px, BLOCK, BLOCK, BLOCK};
    std::fill(px, px + BLOCK * BLOCK, rgb(got ? t.land : t.none));
    if (!got) { if (ground) ground(); return true; }
    zoom_ = zoom;
    ox_ = -(float)((bx & ((1u << d) - 1)) * BLOCK);
    oy_ = -(float)((by & ((1u << d) - 1)) * BLOCK);
    span_ = (float)(BLOCK << d);
    labels_ = &labels;

    Layer earth, land, water, houses, roads, places;
    Bytes b{raw_.data(), raw_.data() + raw_.size()};
    while (b.more()) {
      const uint64_t k = b.num();
      if (k != (3 << 3 | 2)) { b.skip(k & 7); continue; }
      Bytes l = b.block();
      const std::string n = layerName(l);
      Layer* to = n == "earth" ? &earth : n == "landuse" ? &land : n == "water" ? &water : n == "buildings" ? &houses
                : n == "roads" ? &roads : n == "places" ? &places : nullptr;
      if (to) to->parse(l);
    }
    // Where the map has no land it is sea.
    std::fill(px, px + BLOCK * BLOCK, rgb(t.water));
    each(earth, [&](const Feature& g) { if (g.type == 3) fill(g, rgb(t.land)); });
    each(land, [&](const Feature& g) {
      if (g.type != 3) return;
      const std::string& k = g.kind;
      if (k == "park" || k == "wood" || k == "forest" || k == "golf_course" || k == "nature_reserve" || k == "cemetery" ||
          k == "garden" || k == "grassland" || k == "scrub" || k == "national_park" || k == "protected_area")
        fill(g, rgb(t.green));
      else if (k == "runway" || k == "aerodrome") fill(g, rgb(t.runway));
    });
    each(water, [&](const Feature& g) {
      if (g.type == 3) fill(g, rgb(t.water));
      else if (g.type == 2 && (zoom >= 13 || g.kind == "river")) lines(g, zoom >= 15 ? 1.5f : 0.7f, rgb(t.water));
    });
    if (ground) ground();
    if (zoom >= 16) each(houses, [&](const Feature& g) { if (g.type == 3) fill(g, rgb(t.building)); });
    for (int pass = 0; pass < 4; ++pass)
      each(roads, [&](const Feature& g) {
        if (g.type != 2) return;
        const bool high = g.kind == "highway", big = g.kind == "major_road", small = g.kind == "minor_road";
        const bool ramp = high && g.detail != "motorway" && g.detail != "trunk";
        if (pass == 0 && g.kind == "rail" && zoom >= 13) lines(g, 0.7f, rgb(t.rail));
        if (pass == 0 && g.kind == "aeroway" && zoom >= 12) lines(g, zoom >= 15 ? 3 : 1, rgb(t.runway));
        if (pass == 0 && g.kind == "path" && zoom >= 17) lines(g, 0.7f, rgb(t.minor));
        if (pass == 1 && (small || g.kind == "other") && zoom >= 13) lines(g, width(2) / 2, rgb(t.minor));
        if (pass == 2 && big) lines(g, width(1) / 2, rgb(t.major));
        if (pass == 3 && high) lines(g, width(ramp ? 1 : 0) / 2, rgb(t.highway));
        if (pass != 3) return;
        if (high && !g.ref.empty() && zoom >= 9) roadLabel(g, Label::SHIELD, shield(g.ref));
        else if (big && zoom >= 15) roadLabel(g, Label::ROAD, g.name);
        else if (small && zoom >= 16) roadLabel(g, Label::STREET, g.name);
      });
    each(places, [&](const Feature& g) {
      const bool area = g.kind == "neighbourhood" || g.kind == "macrohood";
      if (g.type != 1 || g.pts.empty() || g.name.empty() || (g.kind != "locality" && !area)) return;
      if (g.minZoom > zoom || (area && zoom < 14)) return;
      add(g.pts[0].x, g.pts[0].y, area ? Label::AREA : g.detail == "city" ? Label::CITY : Label::TOWN, g.rank, g.name);
    });
    return true;
  }

 private:
  struct Pt { float x, y; };
  struct Feature {
    int type = 0, minZoom = 0, rank = 0;
    std::string kind, detail, name, ref;
    std::vector<Pt> pts;
    std::vector<uint32_t> starts;  // where each line or ring begins in pts
  };
  struct Layer {
    std::vector<Bytes> features, values;
    std::vector<std::string> keys;
    uint32_t extent = 4096;
    void parse(Bytes b) {
      while (b.more()) {
        const uint64_t k = b.num();
        if (k == 18) features.push_back(b.block());
        else if (k == 26) { Bytes s = b.block(); keys.emplace_back((const char*)s.p, s.e - s.p); }
        else if (k == 34) values.push_back(b.block());
        else if (k == 40) extent = (uint32_t)b.num();
        else b.skip(k & 7);
      }
      if (!extent) extent = 4096;
    }
  };
  Pixels out_{};
  std::vector<uint8_t> raw_;
  std::vector<float> cross_[BLOCK];
  std::vector<Label>* labels_ = nullptr;
  Feature f_;
  int zoom_ = 0;
  float ox_ = 0, oy_ = 0, span_ = 0;

  static std::string shield(const std::string& ref) {  // "SR 408 Toll;SR 50" becomes "SR 408"
    std::string s = ref.substr(0, ref.find(';'));
    const size_t t = s.find(" Toll");
    return t == std::string::npos ? s : s.substr(0, t);
  }
  static std::string layerName(Bytes b) {
    while (b.more()) {
      const uint64_t k = b.num();
      if (k == 10) { Bytes s = b.block(); return std::string((const char*)s.p, s.e - s.p); }
      b.skip(k & 7);
    }
    return "";
  }
  static std::string text(Bytes v) {
    while (v.more()) {
      const uint64_t k = v.num();
      if (k == 10) { Bytes s = v.block(); return std::string((const char*)s.p, s.e - s.p); }
      v.skip(k & 7);
    }
    return "";
  }
  static int number(Bytes v) {
    while (v.more()) {
      const uint64_t k = v.num();
      if ((k & 7) == 0) { const uint64_t n = v.num(); return (int)(k >> 3 == 6 ? (int64_t)(n >> 1) ^ -(int64_t)(n & 1) : (int64_t)n); }
      if (k == 25 && v.e - v.p >= 8) { double d; memcpy(&d, v.p, 8); return (int)d; }
      if (k == 21 && v.e - v.p >= 4) { float d; memcpy(&d, v.p, 4); return (int)d; }
      v.skip(k & 7);
    }
    return 0;
  }

  template <class F> void each(const Layer& l, F use) {
    enum { NONE, KIND, DETAIL, NAME, REF, MINZ, RANK };
    std::vector<uint8_t> want(l.keys.size(), NONE);
    for (size_t i = 0; i < l.keys.size(); ++i) {
      const std::string& k = l.keys[i];
      want[i] = k == "kind" ? KIND : k == "kind_detail" ? DETAIL : k == "name" ? NAME : k == "ref" ? REF
              : k == "min_zoom" ? MINZ : k == "population_rank" ? RANK : NONE;
    }
    const float s = span_ / l.extent;
    for (Bytes b : l.features) {
      f_.type = f_.minZoom = f_.rank = 0;
      f_.kind.clear(); f_.detail.clear(); f_.name.clear(); f_.ref.clear();
      f_.pts.clear(); f_.starts.clear();
      while (b.more()) {
        const uint64_t k = b.num();
        if (k == 18) {
          Bytes t = b.block();
          while (t.more()) {
            const uint64_t key = t.num(), val = t.num();
            if (key >= want.size() || val >= l.values.size() || !want[key]) continue;
            const Bytes v = l.values[val];
            switch (want[key]) {
              case KIND: f_.kind = text(v); break;
              case DETAIL: f_.detail = text(v); break;
              case NAME: f_.name = text(v); break;
              case REF: f_.ref = text(v); break;
              case MINZ: f_.minZoom = number(v); break;
              default: f_.rank = number(v);
            }
          }
        } else if (k == 24) f_.type = (int)b.num();
        else if (k == 34) geometry(b.block(), s);
        else b.skip(k & 7);
      }
      use(f_);
    }
  }
  void geometry(Bytes g, float s) {
    int32_t x = 0, y = 0;
    while (g.more()) {
      const uint32_t c = (uint32_t)g.num(), op = c & 7;
      if (op == 7) continue;  // close: rings are closed when filled
      for (uint32_t n = c >> 3; n && g.more(); --n) {
        const uint32_t a = (uint32_t)g.num(), b = (uint32_t)g.num();
        x += (int32_t)(a >> 1) ^ -(int32_t)(a & 1);
        y += (int32_t)(b >> 1) ^ -(int32_t)(b & 1);
        if (op == 1) f_.starts.push_back((uint32_t)f_.pts.size());
        f_.pts.push_back({x * s + ox_, y * s + oy_});
      }
    }
  }

  float width(int level) const {  // 0 highway, 1 main road, 2 street
    static const float w[3][12] = {{1.5f, 2, 2, 2.5f, 3, 3.5f, 4.5f, 5.5f, 7, 10, 16, 26},
                                   {0.8f, 1, 1, 1.2f, 1.6f, 2, 2.6f, 3.6f, 5, 8, 13, 22},
                                   {0, 0, 0, 0, 0, 0, 0.7f, 1.2f, 2.2f, 4, 8, 15}};
    return w[level][std::max(0, std::min(11, zoom_ - MIN_ZOOM))];
  }
  void lines(const Feature& g, float half, uint16_t c) {
    if (half <= 0) return;
    for (size_t i = 0; i < g.starts.size(); ++i) {
      const size_t end = i + 1 < g.starts.size() ? g.starts[i + 1] : g.pts.size();
      Pt last = g.pts[g.starts[i]];
      for (size_t k = g.starts[i] + 1; k < end; ++k) {
        const Pt p = g.pts[k];
        if (k + 1 < end && fabsf(p.x - last.x) + fabsf(p.y - last.y) < 0.7f) continue;  // too small to see
        stroke(out_, last.x, last.y, p.x, p.y, half, c);
        last = p;
      }
    }
  }
  void fill(const Feature& g, uint16_t c) {
    int top = BLOCK, bottom = -1;
    for (size_t i = 0; i < g.starts.size(); ++i) {
      const size_t a = g.starts[i], end = i + 1 < g.starts.size() ? g.starts[i + 1] : g.pts.size();
      for (size_t k = a; k < end; ++k) {
        Pt p = g.pts[k], q = g.pts[k + 1 < end ? k + 1 : a];
        if (p.y == q.y) continue;
        if (p.y > q.y) std::swap(p, q);
        const int ya = std::max(0, (int)ceilf(p.y)), yb = std::min(BLOCK - 1, (int)ceilf(q.y) - 1);
        if (ya > yb) continue;
        const float step = (q.x - p.x) / (q.y - p.y);
        float x = p.x + (ya - p.y) * step;
        for (int y = ya; y <= yb; ++y, x += step) cross_[y].push_back(x);
        top = std::min(top, ya);
        bottom = std::max(bottom, yb);
      }
    }
    for (int y = top; y <= bottom; ++y) {
      std::vector<float>& v = cross_[y];
      std::sort(v.begin(), v.end());
      uint16_t* row = out_.p + (size_t)y * BLOCK;
      for (size_t i = 0; i + 1 < v.size(); i += 2) {
        const int a = std::max(0, (int)ceilf(std::max(v[i], -1.f))), b = std::min(BLOCK, (int)ceilf(std::min(v[i + 1], (float)BLOCK)));
        if (a < b) std::fill(row + a, row + b, c);
      }
      v.clear();
    }
  }

  void add(float x, float y, Label::Kind kind, int rank, const std::string& name) {
    if (x < 0 || y < 0 || x >= BLOCK || y >= BLOCK) return;  // the neighbouring block has it
    const std::string s = plain(name.data(), name.size());
    if (s.empty() || labels_->size() >= 90) return;
    Label l;
    l.x = (int16_t)x; l.y = (int16_t)y; l.kind = kind;
    l.rank = (uint8_t)std::max(0, std::min(255, rank));
    snprintf(l.text, sizeof(l.text), "%s", s.c_str());
    int same = 0;
    for (const Label& o : *labels_) if (o.kind == kind && !strcmp(o.text, l.text)) ++same;
    if (kind >= Label::SHIELD && same) return;
    labels_->push_back(l);
  }
  void roadLabel(const Feature& g, Label::Kind kind, const std::string& name) {
    if (name.empty()) return;
    // The middle of the longest stretch that is inside this block.
    float best = 0, bx = 0, by = 0;
    for (size_t i = 0; i < g.starts.size(); ++i) {
      const size_t end = i + 1 < g.starts.size() ? g.starts[i + 1] : g.pts.size();
      float len = 0;
      size_t from = g.starts[i];
      auto done = [&](size_t to) {
        if (len > best) {
          best = len;
          float half = 0;
          for (size_t k = from + 1; k <= to; ++k) {
            const Pt a = g.pts[k - 1], b = g.pts[k];
            const float d = hypotf(b.x - a.x, b.y - a.y);
            if (half + d >= len / 2) { const float t = d > 0 ? (len / 2 - half) / d : 0; bx = a.x + (b.x - a.x) * t; by = a.y + (b.y - a.y) * t; break; }
            half += d;
          }
        }
        len = 0;
      };
      auto inside = [](const Pt& p) { return p.x >= 0 && p.y >= 0 && p.x < BLOCK && p.y < BLOCK; };
      for (size_t k = from + 1; k < end; ++k) {
        if (inside(g.pts[k]) || inside(g.pts[k - 1])) len += hypotf(g.pts[k].x - g.pts[k - 1].x, g.pts[k].y - g.pts[k - 1].y);
        else { done(k - 1); from = k; }
      }
      done(end - 1);
    }
    if (best < (kind == Label::SHIELD ? 60 : name.size() * 9.f)) return;
    add(bx, by, kind, (int)std::min(255.f, best / 4), name);
  }
};

}  // namespace mp
