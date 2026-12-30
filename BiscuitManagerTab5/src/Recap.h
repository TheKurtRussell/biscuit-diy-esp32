// What a drive found, worked out from its WiGLE file. Reads this app's files
// and the Cardputer's. Needs no hardware: test/test_recap.cpp. MIT License.
#pragma once
#include <functional>
#include "MapCore.h"

namespace rc {

enum Security : uint8_t { OPEN, OWE, WEP, WPA, WPA2, WPA3, ENTERPRISE, UNKNOWN, SECURITIES };
inline const char* securityName(int s) {
  static const char* n[] = {"Open", "Open, encrypted", "WEP", "WPA", "WPA2", "WPA3", "Enterprise", "Unknown"};
  return n[s];
}
inline Security security(const std::string& mode) {
  auto has = [&](const char* k) { return mode.find(k) != std::string::npos; };
  if (has("ENTERPRISE") || has("EAP")) return ENTERPRISE;
  if (has("OWE")) return OWE;
  if (has("WPA3") || has("SAE")) return WPA3;
  if (has("WPA2") || has("RSN")) return WPA2;
  if (has("WPA")) return WPA;
  if (has("WEP")) return WEP;
  if (has("OPEN") || mode == "[ESS]") return OPEN;
  return UNKNOWN;
}

// Days since 1970 and seconds, without any time zone.
inline int64_t seconds(int y, int mo, int d, int h, int mi, int s) {
  y -= mo <= 2;
  const int64_t era = y / 400, yoe = y - era * 400, doy = (153 * (mo + (mo > 2 ? -3 : 9)) + 2) / 5 + d - 1;
  return (era * 146097 + yoe * 365 + yoe / 4 - yoe / 100 + doy - 719468) * 86400 + h * 3600 + mi * 60 + s;
}

inline void split(const std::string& line, std::vector<std::string>& f) {
  f.clear();
  std::string v;
  bool quoted = false;
  for (size_t i = 0; i < line.size(); ++i) {
    const char c = line[i];
    if (quoted) {
      if (c != '"') v += c;
      else if (i + 1 < line.size() && line[i + 1] == '"') { v += '"'; ++i; }
      else quoted = false;
    } else if (c == '"' && v.empty()) quoted = true;
    else if (c == ',') { f.push_back(v); v.clear(); }
    else if (c != '\r') v += c;
  }
  f.push_back(v);
}

struct Entry { uint32_t name; uint8_t type, sec, channel; int8_t rssi; };  // type: 0 = 2.4 GHz, 1 = 5 GHz, 2 = Bluetooth
struct Spot { double lat, lon; uint32_t entry; };
struct Board { std::string role; uint32_t heard = 0, kept = 0, drops = 0; };

class Recap {
 public:
  uint32_t rows = 0, count[3] = {}, sec[SECURITIES] = {}, hidden = 0, channel[256] = {};
  int64_t first = 0, last = 0;
  double meters = 0;
  std::vector<Entry> entries;          // each network and device once, in the order met
  std::vector<Spot> spots;             // where each was first heard
  std::vector<std::pair<double, double>> route;  // {999, 999} marks a gap
  std::vector<std::pair<uint32_t, std::string>> names;  // the most common network names
  std::vector<Board> boards;
  int linkDrops = -1;                  // how often the bridge was lost, -1 if not known

  void clear() { *this = Recap(); }
  uint32_t total() const { return count[0] + count[1] + count[2]; }
  uint32_t networks() const { return count[0] + count[1]; }
  uint32_t closed() const { return networks() - sec[OPEN] - sec[UNKNOWN]; }
  const char* name(const Entry& e) const { return pool_.data() + e.name; }

  void add(const std::string& line) {
    split(line, f_);
    if (f_.size() < 13) return;
    uint64_t mac = 0;
    if (!parseMac(f_[0], mac)) return;  // also skips the two header lines
    const std::string& kind = f_[13 < f_.size() ? 13 : f_.size() - 1];
    const bool wifi = kind == "WIFI", ble = kind == "BLE" || kind == "BT";
    if (!wifi && !ble) return;
    const double lat = atof(f_[7].c_str()), lon = atof(f_[8].c_str());
    if (fabs(lat) > 90 || fabs(lon) > 180 || (lat == 0 && lon == 0)) return;
    const int rssi = std::max(-127, std::min(0, atoi(f_[6].c_str()))), ch = std::max(0, std::min(255, atoi(f_[4].c_str())));
    ++rows;
    int y, mo, d, h, mi, s;
    if (sscanf(f_[3].c_str(), "%d-%d-%d %d:%d:%d", &y, &mo, &d, &h, &mi, &s) == 6 && y > 2000 && mo >= 1 && mo <= 12) move(seconds(y, mo, d, h, mi, s), lat, lon);

    const uint32_t known = slot(mac << 1 | (wifi ? 1 : 0));
    if (known != NONE) {  // met again, nearer: keep the better signal
      if (rssi > entries[known].rssi) entries[known].rssi = (int8_t)rssi;
      return;
    }
    Entry e;
    e.type = !wifi ? 2 : ch > 14 ? 1 : 0;
    e.sec = wifi ? security(f_[2]) : UNKNOWN;
    e.channel = (uint8_t)ch;
    e.rssi = (int8_t)rssi;
    const std::string n = mp::plain(f_[1].data(), f_[1].size());
    e.name = 0;
    if (!n.empty()) {
      Name& k = nameSlot(n);
      e.name = k.at;
      if (wifi) ++k.count;
    } else if (wifi) ++hidden;
    ++count[e.type];
    if (wifi) { ++sec[e.sec]; ++channel[ch]; }
    entries.push_back(e);
    spots.push_back({lat, lon, (uint32_t)entries.size() - 1});
  }
  // The small file beside a drive: what each board did.
  void addBoard(const std::string& line) {
    split(line, f_);
    if (f_.size() == 2 && f_[0] == "link") linkDrops = atoi(f_[1].c_str());
    if (f_.size() == 5 && f_[0] == "board") {
      Board b;
      b.role = f_[1];
      b.heard = (uint32_t)atol(f_[2].c_str()); b.kept = (uint32_t)atol(f_[3].c_str()); b.drops = (uint32_t)atol(f_[4].c_str());
      boards.push_back(b);
    }
  }
  void finish() {
    for (const Name& n : nameTable_) if (n.count > 1) pick(n);
    std::vector<Name>().swap(nameTable_);
    std::vector<Known>().swap(table_);
  }

 private:
  static const uint32_t NONE = 0xFFFFFFFF;
  struct Known { uint64_t key = 0; uint32_t entry = 0; };
  std::vector<Known> table_;
  std::vector<std::string> f_;
  std::vector<char> pool_ = {0};  // all names, one after the other; the first is empty
  struct Name { uint32_t at = 0, count = 0; };
  std::vector<Name> nameTable_;
  size_t nameUsed_ = 0;
  int64_t moved_ = 0;
  double lat_ = 999, lon_ = 999;

  static uint32_t hash(const char* s) { uint32_t h = 2166136261u; while (*s) h = (h ^ (uint8_t)*s++) * 16777619u; return h ^ h >> 15; }
  size_t nameFind(const char* s) const {
    size_t i = hash(s) & (nameTable_.size() - 1);
    while (nameTable_[i].at && strcmp(pool_.data() + nameTable_[i].at, s)) i = (i + 1) & (nameTable_.size() - 1);
    return i;
  }
  Name& nameSlot(const std::string& s) {
    if (nameTable_.size() < (nameUsed_ + 1) * 2) {
      std::vector<Name> old;
      old.swap(nameTable_);
      nameTable_.resize(std::max<size_t>(1024, old.size() * 2));
      for (const Name& n : old) if (n.at) nameTable_[nameFind(pool_.data() + n.at)] = n;
    }
    Name& n = nameTable_[nameFind(s.c_str())];
    if (!n.at) { n.at = (uint32_t)pool_.size(); ++nameUsed_; pool_.insert(pool_.end(), s.c_str(), s.c_str() + s.size() + 1); }
    return n;
  }
  void pick(const Name& n) {  // keeps the five most common
    names.push_back({n.count, std::string(pool_.data() + n.at)});
    std::sort(names.begin(), names.end(), [](const auto& a, const auto& b) { return a.first != b.first ? a.first > b.first : a.second < b.second; });
    if (names.size() > 5) names.pop_back();
  }
  static bool parseMac(const std::string& s, uint64_t& m) {
    if (s.size() != 17) return false;
    for (int i = 0; i < 17; ++i) {
      const char c = s[i];
      if (i % 3 == 2) { if (c != ':') return false; continue; }
      const int v = c >= '0' && c <= '9' ? c - '0' : c >= 'a' && c <= 'f' ? c - 'a' + 10 : c >= 'A' && c <= 'F' ? c - 'A' + 10 : -1;
      if (v < 0) return false;
      m = m << 4 | (uint64_t)v;
    }
    return true;
  }
  // The entry a key belongs to, or NONE after making room for a new one.
  uint32_t slot(uint64_t key) {
    if (table_.size() < (entries.size() + 1) * 2) {
      std::vector<Known> old;
      old.swap(table_);
      table_.resize(std::max<size_t>(1024, old.size() * 2));
      for (const Known& k : old) if (k.key) table_[find(k.key)] = k;
    }
    const size_t i = find(key + 1);
    if (table_[i].key) return table_[i].entry;
    table_[i].key = key + 1;  // never 0
    table_[i].entry = (uint32_t)entries.size();
    return NONE;
  }
  size_t find(uint64_t k) const {
    uint64_t h = k * 0x9E3779B97F4A7C15ull;
    size_t i = (size_t)((h ^ h >> 31) & (table_.size() - 1));
    while (table_[i].key && table_[i].key != k) i = (i + 1) & (table_.size() - 1);
    return i;
  }
  void move(int64_t t, double lat, double lon) {
    if (!first || t < first) first = t;
    if (t > last) last = t;
    if (lat_ > 900) { route.push_back({lat, lon}); lat_ = lat; lon_ = lon; moved_ = t; return; }
    const double n = (lat - lat_) * 111320, e = (lon - lon_) * 111320 * cos(lat * M_PI / 180), m = sqrt(n * n + e * e);
    if (m < 8) { if (t > moved_) moved_ = t; return; }
    const int64_t dt = t - moved_;
    if (dt < 0 || dt > 120 || m > (double)(dt + 2) * 70) route.push_back({999, 999});  // no straight line across a gap
    else meters += m;
    route.push_back({lat, lon});
    lat_ = lat; lon_ = lon; moved_ = t;
  }
};

// Counters that start again when the bridge restarts.
struct Counter {
  uint32_t sum = 0, last = 0;
  bool known = false;
  void see(uint32_t v) { if (known) sum += v >= last ? v - last : v; last = v; known = true; }
};
// "NODES:1:role,heard,kept,drops;role,heard,kept,drops;..." from the bridge, build 0.1.4 on.
inline bool parseNodes(const std::string& s, std::vector<Board>& out) {
  out.clear();
  if (s.compare(0, 8, "NODES:1:") != 0) return false;
  for (size_t at = 8; at < s.size();) {
    size_t end = s.find(';', at);
    if (end == std::string::npos) end = s.size();
    char role[24];
    unsigned long h, k, d;
    if (sscanf(s.substr(at, end - at).c_str(), "%23[^,],%lu,%lu,%lu", role, &h, &k, &d) != 4 || out.size() >= 16) return false;
    Board b;
    b.role = role; b.heard = (uint32_t)h; b.kept = (uint32_t)k; b.drops = (uint32_t)d;
    out.push_back(b);
    at = end + 1;
  }
  return !out.empty();
}

}  // namespace rc
