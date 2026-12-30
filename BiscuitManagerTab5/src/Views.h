// Everything the Tab5 manager draws. Works on plain sprites, so the same code
// can be drawn on a PC. MIT License.
#pragma once
#include "MapCore.h"
#include "Recap.h"

namespace ui {

static const int W = 1280, H = 720, MAP_W = 960, SIDE_W = W - MAP_W;
static const uint32_t C24 = 0x2FD3EE, C5 = 0xF25FD0, CBT = 0xFFC83D, CROUTE = 0x3F8CFF;
static const uint32_t BACK = 0x0C1014, CARD = 0x1A2028, DIM = 0x8E9BA8, GOOD = 0x35C46A, WARN = 0xE0A030, BAD = 0xF05050, BLUE = 0x2F6FB0;

struct Rect { int x, y, w, h; bool has(int px, int py) const { return px >= x - 8 && py >= y - 8 && px < x + w + 8 && py < y + h + 8; } };
static const Rect ZOOM_IN = {20, 484, 96, 96}, ZOOM_OUT = {20, 596, 96, 96}, CENTER = {380, 624, 200, 72};
static const Rect START = {MAP_W + 16, 560, SIDE_W - 32, 88}, MENU = {MAP_W + 16, 660, SIDE_W - 32, 48};

struct Point { uint32_t x, y; uint8_t type; int8_t dx, dy; };  // type: 0 = 2.4 GHz, 1 = 5 GHz, 2 = Bluetooth
struct Block { int zoom = -1; uint32_t x = 0, y = 0; const uint16_t* px = nullptr; const std::vector<mp::Label>* labels = nullptr; };
struct View { mp::World at; int zoom = 15; };

struct MeshMark { uint32_t x, y; uint8_t type; bool heard; std::string name; };  // a MeshCore node
static const uint32_t CMESH = 0x9BE564;

struct State {
  bool open = false;  // a page covers the map
  bool gpsTalking = false, fix = false, linked = false, sd = false, driving = false, confirmStop = false, follow = true, mapFile = false;
  int sats = 0, battery = -1, mph = 0;
  bool charging = false;
  uint32_t wifi24 = 0, wifi5 = 0, ble = 0, saved = 0, seconds = 0;
  char note[64] = "";
  char turf[64] = "";  // who holds the ground here, or empty
  uint32_t turfColor = 0;
  char live[24] = "";  // state of live territory, or empty
  char feed[6][34] = {};
  uint8_t feedType[6] = {};
};

// Top left corner of the view, in pixels of the whole world.
inline int64_t left(const View& v) { return (int64_t)(v.at.x >> mp::shift(v.zoom)) - MAP_W / 2; }
inline int64_t top(const View& v) { return (int64_t)(v.at.y >> mp::shift(v.zoom)) - H / 2; }

template <class S> void text(S& c, const char* s, int x, int y, const lgfx::v1::IFont* f, uint32_t color, lgfx::v1::textdatum_t d = lgfx::v1::textdatum_t::middle_left) {
  c.setFont(f);
  c.setTextDatum(d);
  c.setTextColor(color);
  c.drawString(s, x, y);
}
// Cuts a text to fit a width.
template <class S> void fitted(S& c, const char* s, int x, int y, int w, const lgfx::v1::IFont* f, uint32_t color) {
  char t[64];
  snprintf(t, sizeof(t), "%s", s);
  c.setFont(f);
  for (size_t n = strlen(t); n > 1 && c.textWidth(t) > w; --n) { t[n - 1] = 0; if (n > 3) t[n - 2] = '.'; }
  text(c, t, x, y, f, color);
}
template <class S> void button(S& c, const Rect& r, const char* s, uint32_t color, int ox = 0, const lgfx::v1::IFont* f = &lgfx::v1::fonts::FreeSansBold18pt7b) {
  c.fillRoundRect(r.x - ox, r.y, r.w, r.h, 14, color);
  text(c, s, r.x - ox + r.w / 2, r.y + r.h / 2, f, 0xFFFFFFu, lgfx::v1::textdatum_t::middle_center);
}
inline const char* count(char* t, uint32_t n) {
  if (n < 1000) sprintf(t, "%u", (unsigned)n);
  else if (n < 1000000) sprintf(t, "%u,%03u", (unsigned)(n / 1000), (unsigned)(n % 1000));
  else sprintf(t, "%.2fM", n / 1e6);
  return t;
}

// The map with the route, the networks and where you are. find(zoom, x, y)
// returns a finished block, or null while it is still being drawn.
template <class S, class Find>
void map(S& c, const mp::Pixels& p, const View& v, const mp::Theme& t, Find find, const std::vector<mp::World>& route,
         const Point* pts, size_t n, const std::vector<MeshMark>& mesh, bool here, mp::World me, float course, const State& s) {
  const int64_t x0 = left(v), y0 = top(v);
  const int sh = mp::shift(v.zoom);
  struct Text { int x, y; const mp::Label* l; };
  std::vector<Text> texts;
  for (int64_t by = y0 >> 9; by <= (y0 + H - 1) >> 9; ++by)
    for (int64_t bx = x0 >> 9; bx <= (x0 + MAP_W - 1) >> 9; ++bx) {
      const Block* b = find(v.zoom, (uint32_t)bx, (uint32_t)by);
      const int ox = (int)(bx * 512 - x0), oy = (int)(by * 512 - y0);
      const int xa = std::max(0, ox), xb = std::min(MAP_W, ox + 512), ya = std::max(0, oy), yb = std::min(H, oy + 512);
      for (int y = ya; y < yb; ++y) {
        uint16_t* d = p.p + (size_t)y * p.stride;
        if (b) memcpy(d + xa, b->px + (size_t)(y - oy) * 512 + (xa - ox), (size_t)(xb - xa) * 2);
        else std::fill(d + xa, d + xb, mp::rgb(t.none));
      }
      if (b) for (const mp::Label& l : *b->labels) texts.push_back({ox + l.x, oy + l.y, &l});
    }
  auto sx = [&](uint32_t w) { return (int)((int64_t)(w >> sh) - x0); };
  auto sy = [&](uint32_t w) { return (int)((int64_t)(w >> sh) - y0); };

  for (size_t i = 1; i < route.size(); ++i) {
    if (!route[i].x || !route[i - 1].x) continue;  // a gap: the GPS was lost
    const int ax = sx(route[i - 1].x), ay = sy(route[i - 1].y), bx = sx(route[i].x), by = sy(route[i].y);
    if (abs(ax - bx) + abs(ay - by) < 1 || std::max(ax, bx) < -9 || std::min(ax, bx) > MAP_W + 9 || std::max(ay, by) < -9 || std::min(ay, by) > H + 9) continue;
    mp::stroke(p, ax, ay, bx, by, v.zoom >= 14 ? 3 : 2, mp::rgb(CROUTE));
  }

  // Names go under the dots. Important ones first; one that would overlap is left out.
  std::stable_sort(texts.begin(), texts.end(), [](const Text& a, const Text& b) { return a.l->kind != b.l->kind ? a.l->kind < b.l->kind : a.l->rank > b.l->rank; });
  std::vector<Rect> used;
  used.push_back({0, 0, MAP_W, 4});
  for (const Text& x : texts) {
    const mp::Label& l = *x.l;
    const bool shield = l.kind == mp::Label::SHIELD, team = l.kind == mp::Label::TEAM;
    c.setFont(l.kind == mp::Label::CITY ? (const lgfx::v1::IFont*)&lgfx::v1::fonts::FreeSansBold12pt7b
              : l.kind == mp::Label::TOWN || shield || team ? (const lgfx::v1::IFont*)&lgfx::v1::fonts::FreeSansBold9pt7b : &lgfx::v1::fonts::FreeSans9pt7b);
    const int w = c.textWidth(l.text) + (team ? 34 : 10), h = c.fontHeight() + 4;
    const Rect r = {x.x - w / 2, x.y - h / 2, w, h};
    if (r.x < 2 || r.y < 2 || r.x + w > MAP_W - 2 || r.y + h > H - 2) continue;
    bool hit = false;
    for (const Rect& o : used) hit |= r.x < o.x + o.w + 6 && o.x < r.x + w + 6 && r.y < o.y + o.h + 4 && o.y < r.y + h + 4;
    if (hit) continue;
    used.push_back(r);
    c.setTextDatum(lgfx::v1::textdatum_t::middle_center);
    if (shield) {
      c.fillRoundRect(r.x, r.y, w, h, 6, (uint32_t)0x274A86);
      c.setTextColor(0xFFFFFFu);
    } else if (team) {  // a dark tag with the team's color
      c.fillRoundRect(r.x, r.y, w, h, 6, (uint32_t)0x0C1014);
      c.fillRoundRect(r.x + 6, r.y + 6, 12, h - 12, 3, l.color);
      c.setTextColor(0xFFFFFFu);
      c.drawString(l.text, x.x + 9, x.y);
      continue;
    } else {
      c.setTextColor(t.halo);
      for (int k = 0; k < 4; ++k) c.drawString(l.text, x.x + (k < 2 ? (k ? 2 : -2) : 0), x.y + (k < 2 ? 0 : k == 2 ? 2 : -2));
      c.setTextColor(l.kind <= mp::Label::AREA ? t.text : t.roadText);
    }
    c.drawString(l.text, x.x, x.y);
  }

  // A dot sits where you were when the network was heard, fanned out a little
  // so that many heard at one spot can be told apart.
  const uint16_t color[3] = {mp::rgb(C24), mp::rgb(C5), mp::rgb(CBT)};
  const int r = v.zoom >= 16 ? 4 : v.zoom >= 14 ? 3 : v.zoom >= 12 ? 2 : 1;
  const int fan = v.zoom >= 16 ? 4 : v.zoom >= 14 ? 6 : v.zoom >= 12 ? 12 : 30;  // smaller is wider
  for (size_t i = 0; i < n; ++i) {
    const int x = sx(pts[i].x) + pts[i].dx / fan, y = sy(pts[i].y) + pts[i].dy / fan;
    if (x > -5 && y > -5 && x < MAP_W + 5 && y < H + 5) mp::dot(p, x, y, r, color[pts[i].type % 3]);
  }
  // MeshCore nodes, where they say they are: a diamond, filled once heard.
  for (const MeshMark& m : mesh) {
    const int x = sx(m.x), y = sy(m.y), q = m.type == 2 ? 12 : 9;
    if (x < -20 || y < -20 || x > MAP_W + 20 || y > H + 20) continue;
    auto diamond = [&](int k, uint32_t color) { c.fillTriangle(x - k, y, x + k, y, x, y - k, color); c.fillTriangle(x - k, y, x + k, y, x, y + k, color); };
    diamond(q + 3, 0x0C1014u);
    diamond(q, CMESH);
    if (!m.heard) diamond(q - 4, 0x0C1014u);
    if (v.zoom < 12 || m.name.empty()) continue;
    c.setFont(&lgfx::v1::fonts::FreeSansBold9pt7b);
    const int w = c.textWidth(m.name.c_str()) + 14;
    c.fillRoundRect(x - w / 2, y + q + 5, w, 24, 6, (uint32_t)0x0C1014);
    text(c, m.name.c_str(), x, y + q + 17, &lgfx::v1::fonts::FreeSansBold9pt7b, CMESH, lgfx::v1::textdatum_t::middle_center);
  }
  if (here) {
    const int x = sx(me.x), y = sy(me.y);
    const uint32_t k = s.fix ? 0x2A7BFFu : 0x7A8694u;
    if (course >= 0 && s.mph >= 4) {
      const float a = course * (float)M_PI / 180, dx = sinf(a), dy = -cosf(a);
      c.fillTriangle(x + dx * 36, y + dy * 36, x - dy * 15 + dx * 8, y + dx * 15 + dy * 8, x + dy * 15 + dx * 8, y - dx * 15 + dy * 8, (uint32_t)0xFFFFFF);
    }
    c.fillCircle(x, y, 17, (uint32_t)0xFFFFFF);
    c.fillCircle(x, y, 13, k);
  }

  button(c, ZOOM_IN, "+", CARD, 0, &lgfx::v1::fonts::FreeSansBold24pt7b);
  button(c, ZOOM_OUT, "-", CARD, 0, &lgfx::v1::fonts::FreeSansBold24pt7b);
  if (!s.follow) button(c, CENTER, "CENTER", BLUE);
  if (s.mapFile) {
    c.fillRect(MAP_W - 232, H - 24, 232, 24, BACK);
    text(c, "(c) OpenStreetMap contributors", MAP_W - 8, H - 12, &lgfx::v1::fonts::Font2, DIM, lgfx::v1::textdatum_t::middle_right);
  } else {
    c.fillRoundRect(170, 20, 620, 66, 12, CARD);
    text(c, "No map yet: copy map.pmtiles into the card's biscuit folder", 480, 53, &lgfx::v1::fonts::FreeSans12pt7b, WARN, lgfx::v1::textdatum_t::middle_center);
  }
  if (s.turf[0]) {
    c.setFont(&lgfx::v1::fonts::FreeSansBold12pt7b);
    const int w = std::min<int>(c.textWidth(s.turf) + 84, 640);
    c.fillRoundRect(20, 20, w, 52, 12, CARD);
    c.fillRoundRect(34, 34, 18, 24, 5, s.turfColor);
    fitted(c, s.turf, 64, 46, w - 78, &lgfx::v1::fonts::FreeSansBold12pt7b, 0xFFFFFFu);
  }
  if (s.note[0]) {
    c.setFont(&lgfx::v1::fonts::FreeSansBold12pt7b);
    const int w = c.textWidth(s.note) + 44, y = s.mapFile && !s.turf[0] ? 20 : 98;
    c.fillRoundRect((MAP_W - w) / 2, y, w, 52, 12, CARD);
    text(c, s.note, MAP_W / 2, y + 26, &lgfx::v1::fonts::FreeSansBold12pt7b, 0xFFFFFFu, lgfx::v1::textdatum_t::middle_center);
  }
}

template <class S> void side(S& c, const State& s) {
  char t[40];
  c.fillScreen(BACK);
  auto chip = [&](int i, const char* n, uint32_t k) {
    const int x = 16 + i % 2 * 148, y = 12 + i / 2 * 46;
    c.fillRoundRect(x, y, 140, 38, 9, CARD);
    c.fillCircle(x + 20, y + 19, 7, k);
    text(c, n, x + 36, y + 20, &lgfx::v1::fonts::FreeSansBold9pt7b, 0xFFFFFFu);
  };
  snprintf(t, sizeof(t), s.gpsTalking ? "GPS %d" : "GPS", s.sats);
  chip(0, t, s.fix ? GOOD : s.gpsTalking ? WARN : BAD);
  chip(1, "Bridge", s.linked ? GOOD : BAD);
  chip(2, "SD card", s.sd ? GOOD : BAD);
  if (s.battery >= 0) snprintf(t, sizeof(t), "%d%%%s", s.battery, s.charging ? " +" : "");
  else snprintf(t, sizeof(t), "No batt.");
  chip(3, t, s.battery < 0 ? DIM : s.battery > 20 || s.charging ? GOOD : BAD);

  auto big = [&](int i, const char* n, uint32_t v, uint32_t k) {
    const int y = 110 + i * 64;
    c.fillRoundRect(16, y, 288, 58, 10, CARD);
    c.fillRoundRect(16, y, 10, 58, 4, k);
    text(c, n, 38, y + 30, &lgfx::v1::fonts::FreeSans12pt7b, DIM);
    text(c, count(t, v), 292, y + 30, &lgfx::v1::fonts::FreeSansBold18pt7b, k, lgfx::v1::textdatum_t::middle_right);
  };
  big(0, "2.4 GHz", s.wifi24, C24);
  big(1, "5 GHz", s.wifi5, C5);
  big(2, "Bluetooth", s.ble, CBT);

  snprintf(t, sizeof(t), "%u:%02u:%02u", (unsigned)(s.seconds / 3600), (unsigned)(s.seconds / 60 % 60), (unsigned)(s.seconds % 60));
  text(c, t, 18, 322, &lgfx::v1::fonts::FreeSansBold12pt7b, 0xFFFFFFu);
  snprintf(t, sizeof(t), "%d mph", s.mph);
  text(c, t, 302, 322, &lgfx::v1::fonts::FreeSansBold12pt7b, 0xFFFFFFu, lgfx::v1::textdatum_t::middle_right);
  char k[16];
  snprintf(t, sizeof(t), "%s rows saved", count(k, s.saved));
  text(c, t, 18, 352, &lgfx::v1::fonts::FreeSans9pt7b, DIM);
  text(c, s.live, 302, 352, &lgfx::v1::fonts::FreeSans9pt7b, DIM, lgfx::v1::textdatum_t::middle_right);
  c.drawFastHLine(16, 372, 288, (uint32_t)0x2A323C);
  static const uint32_t colors[3] = {C24, C5, CBT};
  for (int i = 0; i < 6; ++i) {
    if (!s.feed[i][0]) continue;
    c.fillCircle(26, 392 + i * 28, 5, colors[s.feedType[i] % 3]);
    fitted(c, s.feed[i], 42, 392 + i * 28, 258, &lgfx::v1::fonts::FreeSans9pt7b, 0xD5DCE3u);
  }
  button(c, START, s.driving ? (s.confirmStop ? "TAP TO STOP" : "STOP") : "START", s.driving ? (s.confirmStop ? BAD : 0x8A3A3Au) : 0x2C8F50u, MAP_W);
  button(c, MENU, s.open ? "Back to the map" : "Menu", CARD, MAP_W, &lgfx::v1::fonts::FreeSansBold12pt7b);
}

// A page of big rows over the map: the menu, or the bridges to pick from.
inline Rect row(int i) { return {60, 100 + i * 72, MAP_W - 120, 64}; }
template <class S> void page(S& c, const char* title, const std::vector<std::pair<std::string, std::string>>& rows, const char* foot) {
  c.fillScreen(BACK);
  text(c, title, 60, 52, &lgfx::v1::fonts::FreeSansBold24pt7b, 0xFFFFFFu);
  for (size_t i = 0; i < rows.size() && i < 8; ++i) {
    const Rect r = row((int)i);
    c.fillRoundRect(r.x, r.y, r.w, r.h, 14, CARD);
    text(c, rows[i].first.c_str(), r.x + 28, r.y + r.h / 2, &lgfx::v1::fonts::FreeSansBold18pt7b, 0xFFFFFFu);
    text(c, rows[i].second.c_str(), r.x + r.w - 28, r.y + r.h / 2, &lgfx::v1::fonts::FreeSans18pt7b, DIM, lgfx::v1::textdatum_t::middle_right);
  }
  text(c, foot, 60, 700, &lgfx::v1::fonts::FreeSans12pt7b, DIM);
}

// Six digits for pairing with a mesh node. Keys: 1 to 9, delete, 0, done.
inline Rect key(int i) { return {250 + i % 3 * 156, 210 + i / 3 * 112, 148, 100}; }
template <class S> void pinPad(S& c, const std::string& pin) {
  c.fillScreen(BACK);
  text(c, "PIN on the node's screen", 60, 52, &lgfx::v1::fonts::FreeSansBold24pt7b, 0xFFFFFFu);
  text(c, "No screen? It is 123456 unless you changed it.", 60, 104, &lgfx::v1::fonts::FreeSans12pt7b, DIM);
  for (int i = 0; i < 6; ++i) {
    const int x = 250 + i * 78;
    c.fillRoundRect(x, 134, 70, 62, 10, CARD);
    const char d[2] = {i < (int)pin.size() ? pin[i] : '-', 0};
    text(c, d, x + 35, 165, &lgfx::v1::fonts::FreeSansBold18pt7b, i < (int)pin.size() ? 0xFFFFFFu : DIM, lgfx::v1::textdatum_t::middle_center);
  }
  static const char* k[] = {"1", "2", "3", "4", "5", "6", "7", "8", "9", "DEL", "0", "PAIR"};
  for (int i = 0; i < 12; ++i) button(c, key(i), k[i], i == 11 && pin.size() == 6 ? GOOD : CARD);
}

// The page shown while online: what is happening, line by line.
template <class S> void online(S& c, const char* title, const std::vector<std::string>& lines, bool done) {
  c.fillScreen(BACK);
  text(c, title, 60, 62, &lgfx::v1::fonts::FreeSansBold24pt7b, 0xFFFFFFu);
  for (size_t i = 0; i < lines.size() && i < 9; ++i) text(c, lines[i].c_str(), 60, 150 + (int)i * 46, &lgfx::v1::fonts::FreeSans18pt7b, i + 1 == lines.size() ? 0xFFFFFFu : DIM);
  button(c, row(7), done ? "BACK TO THE MAP" : "CANCEL", BLUE);
}

// The menu: two columns of big cells.
inline Rect cell(int i) { return {40 + i % 2 * 446, 92 + i / 2 * 98, 434, 88}; }
template <class S> void menu(S& c, const std::vector<std::pair<std::string, std::string>>& cells, const char* foot) {
  c.fillScreen(BACK);
  text(c, "Menu", 40, 48, &lgfx::v1::fonts::FreeSansBold24pt7b, 0xFFFFFFu);
  for (size_t i = 0; i < cells.size() && i < 12; ++i) {
    const Rect r = cell((int)i);
    c.fillRoundRect(r.x, r.y, r.w, r.h, 14, CARD);
    const bool one = cells[i].second.empty();
    text(c, cells[i].first.c_str(), r.x + 24, r.y + (one ? 45 : 31), &lgfx::v1::fonts::FreeSansBold12pt7b, 0xFFFFFFu);
    fitted(c, cells[i].second.c_str(), r.x + 24, r.y + 62, r.w - 40, &lgfx::v1::fonts::FreeSans9pt7b, DIM);
  }
  text(c, foot, 40, 700, &lgfx::v1::fonts::FreeSans9pt7b, DIM);
}

// Buttons along the bottom of a page.
inline Rect foot(int i, int n) { const int w = (MAP_W - 40 - (n - 1) * 12) / n; return {20 + i * (w + 12), 640, w, 64}; }
template <class S> void feet(S& c, const std::vector<const char*>& b, int on = -1) {
  for (size_t i = 0; i < b.size(); ++i) button(c, foot((int)i, (int)b.size()), b[i], (int)i == on ? BLUE : CARD, 0, &lgfx::v1::fonts::FreeSansBold12pt7b);
}

struct RecapView {
  std::string title, turf;
  int tab = 0, filter = 0;       // tabs: numbers, channels, list
  size_t top = 0;                // first row of the list
  std::vector<uint32_t> shown;   // entries that pass the filter
  bool canMap = true;
};
static const char* const FILTERS[] = {"Everything", "Open Wi-Fi", "Closed Wi-Fi", "5 GHz", "Bluetooth"};
static const Rect FILTER = {20, 72, 300, 52}, UP = {676, 72, 128, 52}, DOWN = {812, 72, 128, 52};
static const int LIST_ROWS = 12;
inline bool passes(const rc::Entry& e, int f) {
  return f == 0 || (f == 1 && e.type < 2 && e.sec == rc::OPEN) || (f == 2 && e.type < 2 && e.sec != rc::OPEN && e.sec != rc::UNKNOWN) ||
         (f == 3 && e.type == 1) || (f == 4 && e.type == 2);
}
inline int megahertz(int ch) { return ch == 14 ? 2484 : ch < 14 ? 2407 + 5 * ch : 5000 + 5 * ch; }

template <class S> void recap(S& c, const rc::Recap& d, const RecapView& v) {
  const auto &b9 = lgfx::v1::fonts::FreeSansBold9pt7b, &b12 = lgfx::v1::fonts::FreeSansBold12pt7b, &b18 = lgfx::v1::fonts::FreeSansBold18pt7b;
  const auto &t9 = lgfx::v1::fonts::FreeSans9pt7b, &t12 = lgfx::v1::fonts::FreeSans12pt7b;
  char t[96], n[16], m[16];
  c.fillScreen(BACK);
  fitted(c, v.title.c_str(), 24, 38, 910, &b18, 0xFFFFFFu);
  feet(c, {"NUMBERS", "CHANNELS", "LIST", v.canMap ? "ON MAP" : "-", "CLOSE"}, v.tab);
  if (v.tab == 0) {
    const double hours = (d.last - d.first) / 3600.0;
    auto tile = [&](int i, const char* name, const char* value, uint32_t k) {
      const int x = 20 + i * 232;
      c.fillRoundRect(x, 72, 222, 92, 12, CARD);
      text(c, name, x + 16, 94, &t9, DIM);
      text(c, value, x + 16, 132, &b18, k);
    };
    tile(0, "Wi-Fi networks", count(n, d.networks()), C24);
    tile(1, "Bluetooth devices", count(n, d.count[2]), CBT);
    snprintf(t, sizeof(t), "%d:%02d", (int)((d.last - d.first) / 3600), (int)((d.last - d.first) / 60 % 60));
    tile(2, "Time", t, 0xFFFFFF);
    snprintf(t, sizeof(t), "%.1f", d.meters / 1609.344);
    tile(3, "Miles", t, 0xFFFFFF);

    // Open against closed, then each kind.
    c.fillRoundRect(20, 176, 454, 452, 12, CARD);
    text(c, "Open or closed", 38, 202, &b12, 0xFFFFFFu);
    const uint32_t all = std::max<uint32_t>(1, d.networks());
    const int open = (int)(418ull * d.sec[rc::OPEN] / all), closed = (int)(418ull * d.closed() / all);
    c.fillRect(38, 224, 418, 26, (uint32_t)0x2A323C);
    c.fillRect(38, 224, open, 26, (uint32_t)BAD);
    c.fillRect(38 + open, 224, closed, 26, (uint32_t)GOOD);
    snprintf(t, sizeof(t), "%s open (%.1f%%)", count(n, d.sec[rc::OPEN]), 100.0 * d.sec[rc::OPEN] / all);
    text(c, t, 38, 270, &t9, BAD);
    snprintf(t, sizeof(t), "%s closed (%.1f%%)", count(n, d.closed()), 100.0 * d.closed() / all);
    text(c, t, 456, 270, &t9, GOOD, lgfx::v1::textdatum_t::middle_right);
    uint32_t most = 1;
    for (uint32_t k : d.sec) most = std::max(most, k);
    for (int i = 0; i < rc::SECURITIES; ++i) {
      const int y = 304 + i * 33;
      text(c, rc::securityName(i), 38, y, &t9, 0xD5DCE3u);
      const int w = (int)(170ull * d.sec[i] / most);
      if (d.sec[i]) c.fillRect(196, y - 8, std::max(w, 2), 16, i == rc::OPEN ? BAD : i == rc::WEP || i == rc::WPA ? WARN : i == rc::UNKNOWN ? 0x59636E : GOOD);
      text(c, count(n, d.sec[i]), 456, y, &b9, 0xFFFFFFu, lgfx::v1::textdatum_t::middle_right);
    }
    snprintf(t, sizeof(t), "%s with a hidden name", count(n, d.hidden));
    text(c, t, 38, 588, &t9, DIM);
    if (hours > 0.05) { snprintf(t, sizeof(t), "%s finds per hour", count(n, (uint32_t)(d.total() / hours))); text(c, t, 38, 612, &t9, DIM); }

    c.fillRoundRect(486, 176, 454, 212, 12, CARD);
    text(c, "Boards", 504, 202, &b12, 0xFFFFFFu);
    if (d.boards.empty()) {
      text(c, "Not recorded for this drive.", 504, 240, &t9, DIM);
      text(c, "Needs bridge 0.1.4 while driving.", 504, 266, &t9, DIM);
      snprintf(t, sizeof(t), "2.4 GHz %s   5 GHz %s", count(n, d.count[0]), count(m, d.count[1]));
      text(c, t, 504, 304, &t9, 0xD5DCE3u);
    } else {
      const char* h[] = {"heard", "sent", "drops"};
      for (int i = 0; i < 3; ++i) text(c, h[i], 772 + i * 80, 204, &t9, DIM, lgfx::v1::textdatum_t::middle_right);
      for (size_t i = 0; i < d.boards.size() && i < 5; ++i) {
        const rc::Board& b = d.boards[i];
        const int y = 236 + (int)i * 28;
        fitted(c, b.role.c_str(), 504, y, 200, &t9, 0xD5DCE3u);
        text(c, count(n, b.heard), 772, y, &b9, 0xFFFFFFu, lgfx::v1::textdatum_t::middle_right);
        text(c, count(n, b.kept), 852, y, &b9, 0xFFFFFFu, lgfx::v1::textdatum_t::middle_right);
        text(c, count(n, b.drops), 932, y, &b9, b.drops ? WARN : DIM, lgfx::v1::textdatum_t::middle_right);
      }
      if (d.linkDrops >= 0) { snprintf(t, sizeof(t), "Tab5 lost the bridge %d time%s", d.linkDrops, d.linkDrops == 1 ? "" : "s"); text(c, t, 504, 370, &t9, d.linkDrops ? WARN : DIM); }
    }
    c.fillRoundRect(486, 400, 454, 228, 12, CARD);
    text(c, "Along the way", 504, 426, &b12, 0xFFFFFFu);
    fitted(c, v.turf.c_str(), 504, 456, 424, &t9, 0xD5DCE3u);
    text(c, "Most common names", 504, 488, &t9, DIM);
    for (size_t i = 0; i < d.names.size(); ++i) {
      fitted(c, d.names[i].second.c_str(), 504, 514 + (int)i * 24, 340, &t9, 0xD5DCE3u);
      text(c, count(n, d.names[i].first), 924, 514 + (int)i * 24, &b9, 0xFFFFFFu, lgfx::v1::textdatum_t::middle_right);
    }
  } else if (v.tab == 1) {
    auto chart = [&](int y, const char* name, const std::vector<int>& ch, uint32_t color, uint32_t sum) {
      c.fillRoundRect(20, y, 920, 274, 12, CARD);
      uint32_t most = 1;
      int best = 0;
      for (int k : ch) if (d.channel[k] > most || !best) { if (d.channel[k]) { most = std::max(most, d.channel[k]); best = k; } }
      if (best) snprintf(t, sizeof(t), "%s: %s networks. Busiest: channel %d (%d MHz)", name, count(n, sum), best, megahertz(best));
      else snprintf(t, sizeof(t), "%s: none found", name);
      text(c, t, 38, y + 26, &b12, 0xFFFFFFu);
      const int step = 884 / (int)std::max<size_t>(1, ch.size()), w = std::min(46, step - 5);
      for (size_t i = 0; i < ch.size(); ++i) {
        const int x = 38 + (int)i * step + step / 2, h = (int)(148ull * d.channel[ch[i]] / most);
        if (d.channel[ch[i]]) c.fillRect(x - w / 2, y + 216 - std::max(h, 2), w, std::max(h, 2), color);
        text(c, count(n, d.channel[ch[i]]), x, y + 206 - h, step < 40 ? (const lgfx::v1::IFont*)&lgfx::v1::fonts::Font0 : &t9, 0xD5DCE3u, lgfx::v1::textdatum_t::middle_center);
        snprintf(t, sizeof(t), "%d", ch[i]);
        text(c, t, x, y + 232, step < 40 ? (const lgfx::v1::IFont*)&lgfx::v1::fonts::Font2 : &b9, 0xFFFFFFu, lgfx::v1::textdatum_t::middle_center);
        snprintf(t, sizeof(t), "%d", megahertz(ch[i]));
        text(c, t, x, y + 254, step < 40 ? (const lgfx::v1::IFont*)&lgfx::v1::fonts::Font0 : (const lgfx::v1::IFont*)&lgfx::v1::fonts::Font2, DIM, lgfx::v1::textdatum_t::middle_center);
      }
    };
    std::vector<int> low, high;
    for (int k = 1; k <= 13; ++k) low.push_back(k);
    if (d.channel[14]) low.push_back(14);
    for (int k = 15; k < 200; ++k) if (d.channel[k]) high.push_back(k);
    chart(70, "2.4 GHz", low, C24, d.count[0]);
    chart(354, "5 GHz", high, C5, d.count[1]);
  } else {
    snprintf(t, sizeof(t), "Show: %s", FILTERS[v.filter]);
    button(c, FILTER, t, BLUE, 0, &b9);
    button(c, UP, "UP", CARD, 0, &b12);
    button(c, DOWN, "DOWN", CARD, 0, &b12);
    if (v.shown.empty()) snprintf(t, sizeof(t), "None");
    else snprintf(t, sizeof(t), "%u to %u of %s", (unsigned)v.top + 1, (unsigned)std::min(v.shown.size(), v.top + LIST_ROWS), count(n, (uint32_t)v.shown.size()));
    text(c, t, 340, 98, &t12, DIM);
    static const uint32_t colors[3] = {C24, C5, CBT};
    for (int i = 0; i < LIST_ROWS && v.top + i < v.shown.size(); ++i) {
      const rc::Entry& e = d.entries[v.shown[v.top + i]];
      const int y = 154 + i * 40;
      if (i % 2 == 0) c.fillRect(20, y - 20, 920, 40, CARD);
      c.fillCircle(38, y, 6, colors[e.type % 3]);
      const char* name = d.name(e);
      fitted(c, *name ? name : e.type == 2 ? "Bluetooth device" : "(hidden)", 56, y, 400, &t12, *name ? 0xFFFFFFu : DIM);
      if (e.type < 2) {
        text(c, rc::securityName(e.sec), 480, y, &t9, e.sec == rc::OPEN ? BAD : 0xD5DCE3u);
        snprintf(t, sizeof(t), "ch %d, %d MHz", e.channel, megahertz(e.channel));
        text(c, t, 650, y, &t9, 0xD5DCE3u);
      }
      snprintf(t, sizeof(t), "%d dBm", e.rssi);
      text(c, t, 924, y, &t9, DIM, lgfx::v1::textdatum_t::middle_right);
    }
  }
}

}  // namespace ui
