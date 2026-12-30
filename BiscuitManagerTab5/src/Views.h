// Everything the Tab5 manager draws. Works on plain sprites, so the same code
// can be drawn on a PC. MIT License.
#pragma once
#include "MapCore.h"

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

struct State {
  bool gpsTalking = false, fix = false, linked = false, sd = false, driving = false, confirmStop = false, follow = true, mapFile = false;
  int sats = 0, battery = -1, mph = 0;
  bool charging = false;
  uint32_t wifi24 = 0, wifi5 = 0, ble = 0, saved = 0, seconds = 0;
  char note[64] = "";
  char turf[64] = "";  // who holds the ground here, or empty
  uint32_t turfColor = 0;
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
         const Point* pts, size_t n, bool here, mp::World me, float course, const State& s) {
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
    const int w = std::min<int>(c.textWidth(s.turf) + 66, 640);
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
  c.drawFastHLine(16, 372, 288, (uint32_t)0x2A323C);
  static const uint32_t colors[3] = {C24, C5, CBT};
  for (int i = 0; i < 6; ++i) {
    if (!s.feed[i][0]) continue;
    c.fillCircle(26, 392 + i * 28, 5, colors[s.feedType[i] % 3]);
    fitted(c, s.feed[i], 42, 392 + i * 28, 258, &lgfx::v1::fonts::FreeSans9pt7b, 0xD5DCE3u);
  }
  button(c, START, s.driving ? (s.confirmStop ? "TAP TO STOP" : "STOP") : "START", s.driving ? (s.confirmStop ? BAD : 0x8A3A3Au) : 0x2C8F50u, MAP_W);
  button(c, MENU, "Menu", CARD, MAP_W, &lgfx::v1::fonts::FreeSansBold12pt7b);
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

// The page shown while online: what is happening, line by line.
template <class S> void online(S& c, const std::vector<std::string>& lines, bool done) {
  c.fillScreen(BACK);
  text(c, "Team territory", 60, 62, &lgfx::v1::fonts::FreeSansBold24pt7b, 0xFFFFFFu);
  for (size_t i = 0; i < lines.size() && i < 9; ++i) text(c, lines[i].c_str(), 60, 150 + (int)i * 46, &lgfx::v1::fonts::FreeSans18pt7b, i + 1 == lines.size() ? 0xFFFFFFu : DIM);
  button(c, row(7), done ? "BACK TO THE MAP" : "CANCEL", BLUE);
}

}  // namespace ui
