// WDGWars territory: which team holds each square of ground. Reads the answer
// of /api/member-territories, keeps it in a small file and paints it on the
// map. Needs no hardware: test/test_turf.cpp runs it on a PC. MIT License.
#pragma once
#include "MapCore.h"

namespace mp {

// Just enough JSON to walk through one document in memory.
struct Json {
  const char *p, *e;
  bool ok = true;
  Json(const char* s, size_t n) : p(s), e(s + n) {}
  void space() { while (p < e && (*p == ' ' || *p == '\n' || *p == '\r' || *p == '\t')) ++p; }
  char peek() { space(); return p < e ? *p : 0; }
  bool take(char c) { if (peek() != c) return false; ++p; return true; }
  bool fail() { ok = false; p = e; return false; }
  std::string string() {
    std::string r;
    if (!take('"')) { fail(); return r; }
    while (p < e && *p != '"') {
      char c = *p++;
      if (c != '\\') { r += c; continue; }
      if (p >= e) break;
      c = *p++;
      if (c == 'u') {
        if (e - p < 4) break;
        const unsigned u = (unsigned)strtoul(std::string(p, 4).c_str(), nullptr, 16);
        p += 4;
        if (u < 0x80) r += (char)u;
        else if (u < 0x800) { r += (char)(0xC0 | u >> 6); r += (char)(0x80 | (u & 63)); }
        else { r += (char)(0xE0 | u >> 12); r += (char)(0x80 | (u >> 6 & 63)); r += (char)(0x80 | (u & 63)); }
      } else r += c == 'n' || c == 't' || c == 'r' ? ' ' : c;
    }
    if (p >= e) fail(); else ++p;
    return r;
  }
  double number() {  // also a number inside quotes; anything else is 0
    const char c = peek();
    if (c == '"') return atof(string().c_str());
    if (c != '-' && (c < '0' || c > '9')) { skip(); return 0; }
    char t[32];
    size_t n = 0;
    while (p < e && n < sizeof(t) - 1 && (strchr("+-.eE", *p) || (*p >= '0' && *p <= '9'))) t[n++] = *p++;
    t[n] = 0;
    return atof(t);
  }
  void skip(int depth = 0) {
    const char c = peek();
    if (!c || depth > 30) { fail(); return; }
    if (c == '"') { string(); return; }
    if (c == '{') { object([&](const std::string&) { skip(depth + 1); }); return; }
    if (c == '[') { array([&]() { skip(depth + 1); }); return; }
    const char* from = p;
    while (p < e && !strchr(",]} \n\r\t", *p)) ++p;
    if (p == from) fail();
  }
  // use(key) must read or skip the value.
  template <class F> void object(F use) {
    if (!take('{')) { fail(); return; }
    if (take('}')) return;
    do {
      const std::string k = string();
      if (!ok || !take(':')) { fail(); return; }
      use(k);
    } while (ok && take(','));
    if (ok && !take('}')) fail();
  }
  template <class F> void array(F use) {
    if (!take('[')) { fail(); return; }
    if (take(']')) return;
    do use(); while (ok && take(','));
    if (ok && !take(']')) fail();
  }
};

class Turf {
 public:
  struct Team { uint32_t id = 0, color = 0x888888; char name[40] = ""; };
  struct Cell { int32_t lat, lng; uint32_t count; uint32_t team; };  // steps of the grid; the corner is south-west
  std::vector<Team> teams;
  std::vector<Cell> cells;
  double step = 0.02;
  char through[24] = "";  // how recent the data is, in the site's words
  uint32_t mine = 0;      // the user's team, 0 if not known

  bool empty() const { return cells.empty(); }

  // Reads the site's answer. Returns null, or what went wrong.
  const char* parse(const char* s, size_t n) {
    teams.clear();
    cells.clear();
    bool good = false, hasCells = false;
    double latStep = 0, lngStep = 0;
    struct Raw { double lat, lng; uint32_t team, count; };
    std::vector<Raw> raw;
    Json j(s, n);
    j.object([&](const std::string& k) {
      if (k == "ok") { good = j.peek() == 't'; j.skip(); }
      else if (k == "grid_lat") latStep = j.number();
      else if (k == "grid_lng") lngStep = j.number();
      else if (k == "grid_through" && j.peek() == '"') snprintf(through, sizeof(through), "%s", j.string().c_str());
      else if (k == "gangs" && j.peek() == '{') j.object([&](const std::string& id) {
        Team t;
        t.id = (uint32_t)strtoul(id.c_str(), nullptr, 10);
        if (j.peek() != '{') { j.skip(); return; }
        j.object([&](const std::string& f) {
          if (f == "name" && j.peek() == '"') { const std::string v = j.string(); snprintf(t.name, sizeof(t.name), "%s", plain(v.data(), v.size()).c_str()); }
          else if (f == "color" && j.peek() == '"') { const std::string v = j.string(); if (v.size() == 7 && v[0] == '#') t.color = (uint32_t)strtoul(v.c_str() + 1, nullptr, 16); }
          else j.skip();
        });
        if (t.id) teams.push_back(t);
      });
      else if (k == "cells" && j.peek() == '[') {
        hasCells = true;
        j.array([&]() {
          Raw c = {0, 0, 0, 0};
          if (j.peek() != '{') { j.skip(); return; }
          j.object([&](const std::string& f) {
            if (f == "lat") c.lat = j.number();
            else if (f == "lng") c.lng = j.number();
            else if (f == "gang_id") c.team = (uint32_t)std::max(0.0, j.number());
            else if (f == "count") c.count = (uint32_t)std::max(0.0, j.number());
            else j.skip();
          });
          if (c.team && raw.size() < 200000) raw.push_back(c);
        });
      } else j.skip();
    });
    if (!j.ok) return "The answer was cut off";
    if (!good || !hasCells) return "The answer was not understood";
    if (fabs(latStep - lngStep) > 1e-9 || latStep < 0.001 || latStep > 1) return "The grid has changed";
    step = latStep;
    std::sort(teams.begin(), teams.end(), [](const Team& a, const Team& b) { return a.id < b.id; });
    for (const Raw& c : raw) {
      auto t = std::lower_bound(teams.begin(), teams.end(), c.team, [](const Team& a, uint32_t id) { return a.id < id; });
      if (t == teams.end() || t->id != c.team) continue;
      cells.push_back({(int32_t)lround(c.lat / step), (int32_t)lround(c.lng / step), c.count, (uint32_t)(t - teams.begin())});
    }
    finish();
    return nullptr;
  }

  // Puts newer data for one area in place of the old. Returns whether anything changed.
  bool merge(const Turf& n, double west, double south, double east, double north) {
    if (fabs(n.step - step) > 1e-9 && !cells.empty()) return false;
    step = n.step;
    const int32_t w = (int32_t)ceil(west / step - 1e-6), e = (int32_t)floor(east / step + 1e-6) - 1;
    const int32_t s = (int32_t)ceil(south / step - 1e-6), t = (int32_t)floor(north / step + 1e-6) - 1;
    auto inside = [&](const Cell& c) { return c.lng >= w && c.lng <= e && c.lat >= s && c.lat <= t; };
    std::vector<uint32_t> to(n.teams.size());
    bool changed = false;
    for (size_t i = 0; i < n.teams.size(); ++i) {
      size_t k = 0;
      while (k < teams.size() && teams[k].id != n.teams[i].id) ++k;
      if (k == teams.size()) teams.push_back(n.teams[i]);
      else if (teams[k].color != n.teams[i].color || strcmp(teams[k].name, n.teams[i].name)) { teams[k] = n.teams[i]; changed = true; }
      to[i] = (uint32_t)k;
    }
    std::vector<Cell> next;
    for (const Cell& c : cells) if (!inside(c)) next.push_back(c);
    for (Cell c : n.cells) if (inside(c)) { c.team = to[c.team]; next.push_back(c); }
    std::sort(next.begin(), next.end(), before);
    changed |= next.size() != cells.size();
    for (size_t i = 0; !changed && i < next.size(); ++i)
      changed = next[i].lat != cells[i].lat || next[i].lng != cells[i].lng || next[i].team != cells[i].team || next[i].count != cells[i].count;
    memcpy(through, n.through, sizeof(through));
    if (!changed) return false;
    cells.swap(next);
    finish();
    return true;
  }

  std::string save() const {
    std::string s = "BTURF1\n";
    const uint32_t h[4] = {(uint32_t)teams.size(), (uint32_t)cells.size(), mine, (uint32_t)lround(step * 1e6)};
    s.append((const char*)h, sizeof(h));
    s.append(through, sizeof(through));
    s.append((const char*)teams.data(), teams.size() * sizeof(Team));
    s.append((const char*)cells.data(), cells.size() * sizeof(Cell));
    return s;
  }
  bool load(const uint8_t* p, size_t n) {
    teams.clear();
    cells.clear();
    uint32_t h[4];
    const size_t head = 7 + sizeof(h) + sizeof(through);
    if (n < head || memcmp(p, "BTURF1\n", 7)) return false;
    memcpy(h, p + 7, sizeof(h));
    if (h[0] > 100000 || h[1] > 200000 || n != head + h[0] * sizeof(Team) + h[1] * sizeof(Cell) || h[3] < 1000) return false;
    memcpy(through, p + 7 + sizeof(h), sizeof(through));
    through[sizeof(through) - 1] = 0;
    teams.resize(h[0]);
    cells.resize(h[1]);
    if (h[0]) memcpy(teams.data(), p + head, h[0] * sizeof(Team));
    if (h[1]) memcpy(cells.data(), p + head + h[0] * sizeof(Team), h[1] * sizeof(Cell));
    mine = h[2];
    step = h[3] / 1e6;
    for (Team& t : teams) t.name[sizeof(t.name) - 1] = 0;
    for (const Cell& c : cells) if (c.team >= teams.size()) { cells.clear(); return false; }
    finish();
    return true;
  }

  const Cell* at(int32_t lat, int32_t lng) const {
    const Cell k = {lat, lng, 0, 0};
    auto it = std::lower_bound(cells.begin(), cells.end(), k, before);
    return it != cells.end() && it->lat == lat && it->lng == lng ? &*it : nullptr;
  }
  const Cell* find(double lat, double lon) const { return at((int32_t)floor(lat / step + 1e-6), (int32_t)floor(lon / step + 1e-6)); }

  // Tints one map block and adds the team names that fit.
  void paint(int zoom, uint32_t bx, uint32_t by, uint16_t* px, std::vector<Label>& labels) const {
    if (cells.empty()) return;
    const int sh = shift(zoom);
    const int64_t x0 = (int64_t)bx * BLOCK, y0 = (int64_t)by * BLOCK;
    auto world = [&](int64_t v) { return (uint32_t)std::max<int64_t>(0, std::min<int64_t>(0xFFFFFFFFll, v << sh)); };
    const int32_t west = (int32_t)floor(longitude(world(x0)) / step), east = (int32_t)floor(longitude(world(x0 + BLOCK)) / step);
    const int32_t north = (int32_t)floor(latitude(world(y0)) / step), south = (int32_t)floor(latitude(world(y0 + BLOCK)) / step);
    auto xOf = [&](int32_t lng) { return (int)((int64_t)(project(0, lng * step).x >> sh) - x0); };
    auto yOf = [&](int32_t lat) { return (int)((int64_t)(project(lat * step, 0).y >> sh) - y0); };
    for (int32_t la = south; la <= north; ++la) {
      const int t = yOf(la + 1), b = yOf(la);
      const Cell k = {la, west, 0, 0};
      for (auto c = std::lower_bound(cells.begin(), cells.end(), k, before); c != cells.end() && c->lat == la && c->lng <= east; ++c) {
        const int l = xOf(c->lng), r = xOf(c->lng + 1);
        const Team& team = teams[c->team];
        const uint16_t color = rgb(team.color);
        tint(px, l, t, r, b, color, team.id == mine ? 13 : 9);
        if (r - l < 6) continue;
        const int w = zoom >= 13 ? 3 : 2;  // a line where another team or free ground begins
        auto other = [&](int dLat, int dLng) { const Cell* o = at(la + dLat, c->lng + dLng); return !o || o->team != c->team; };
        if (other(1, 0)) tint(px, l, t, r, t + w, color, 20);
        if (other(-1, 0)) tint(px, l, b - w, r, b, color, 20);
        if (other(0, -1)) tint(px, l, t, l + w, b, color, 20);
        if (other(0, 1)) tint(px, r - w, t, r, b, color, 20);
      }
    }
    const float cell = (float)(4294967296.0 * step / 360) / (float)(1u << sh);
    for (const Area& a : areas_) {
      const Cell& c = cells[a.cell];
      if (c.lat < south || c.lat > north || c.lng < west || c.lng > east) continue;
      const Team& team = teams[c.team];
      if (sqrtf((float)a.size) * cell < strlen(team.name) * 8.f) continue;
      const int x = (xOf(c.lng) + xOf(c.lng + 1)) / 2, y = (yOf(c.lat) + yOf(c.lat + 1)) / 2;
      if (x < 0 || y < 0 || x >= BLOCK || y >= BLOCK || labels.size() >= 120) continue;
      Label n;
      n.x = (int16_t)x; n.y = (int16_t)y; n.kind = Label::TEAM;
      n.rank = (uint8_t)std::min(255.f, sqrtf((float)a.size) * 4);
      n.color = team.color;
      snprintf(n.text, sizeof(n.text), "%.37s", team.name);
      labels.push_back(n);
    }
  }

 private:
  struct Area { uint32_t cell, size; };  // connected ground of one team, and its middle square
  std::vector<Area> areas_;
  static bool before(const Cell& a, const Cell& b) { return a.lat != b.lat ? a.lat < b.lat : a.lng < b.lng; }
  static void tint(uint16_t* px, int l, int t, int r, int b, uint16_t c, uint32_t a) {
    l = std::max(l, 0); t = std::max(t, 0); r = std::min(r, BLOCK); b = std::min(b, BLOCK);
    for (int y = t; y < b; ++y) for (uint16_t *p = px + (size_t)y * BLOCK + l, *q = px + (size_t)y * BLOCK + r; p < q; ++p) *p = mix(*p, c, a);
  }
  void finish() {
    std::sort(cells.begin(), cells.end(), before);
    cells.erase(std::unique(cells.begin(), cells.end(), [](const Cell& a, const Cell& b) { return a.lat == b.lat && a.lng == b.lng; }), cells.end());
    areas_.clear();
    std::vector<uint8_t> seen(cells.size(), 0);
    std::vector<uint32_t> group;
    for (uint32_t i = 0; i < cells.size(); ++i) {
      if (seen[i]) continue;
      group.assign(1, i);
      seen[i] = 1;
      double la = 0, ln = 0;
      for (size_t k = 0; k < group.size(); ++k) {
        const Cell c = cells[group[k]];
        la += c.lat; ln += c.lng;
        static const int8_t d[4][2] = {{1, 0}, {-1, 0}, {0, 1}, {0, -1}};
        for (const auto& s : d) {
          const Cell* o = at(c.lat + s[0], c.lng + s[1]);
          if (!o || o->team != c.team || seen[o - cells.data()]) continue;
          seen[o - cells.data()] = 1;
          group.push_back((uint32_t)(o - cells.data()));
        }
      }
      la /= group.size(); ln /= group.size();
      uint32_t best = i;
      double near = 1e18;
      for (uint32_t g : group) {
        const double dist = (cells[g].lat - la) * (cells[g].lat - la) + (cells[g].lng - ln) * (cells[g].lng - ln);
        if (dist < near) { near = dist; best = g; }
      }
      areas_.push_back({best, (uint32_t)group.size()});
    }
  }
};

}  // namespace mp
