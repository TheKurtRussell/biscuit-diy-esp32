// What a MeshCore companion node says over Bluetooth: which nodes it knows and
// which it hears. Only asks questions; messages are left waiting on the node.
// Protocol: docs.meshcore.io/companion_protocol. Needs no hardware:
// test/test_mesh.cpp. MIT License.
#pragma once
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <algorithm>
#include <string>
#include <vector>

namespace mesh {

struct Node {
  uint8_t key[32] = {};
  uint8_t type = 0;          // 1 person, 2 repeater, 3 room, 4 sensor
  std::string name;
  double lat = 0, lon = 0;   // as the node announces it, 0 if it does not
  bool details = false;      // false: heard, but not described yet
  uint32_t heard = 0;        // times heard while connected
  uint32_t heardAt = 0;      // when, in milliseconds
  int rssi = 0;              // of the last time, 0 if not known
  bool fresh = false;        // heard and not saved yet
  bool placed() const { return lat != 0 || lon != 0; }
  std::string id() const { return hex(8); }
  std::string hex(int n = 32) const {
    std::string s;
    char b[3];
    for (int i = 0; i < n; ++i) { snprintf(b, sizeof(b), "%02x", key[i]); s += b; }
    return s;
  }
};
inline const char* typeName(int t) {
  static const char* n[] = {"NONE", "CHAT", "REPEATER", "ROOM", "SENSOR"};
  return n[t >= 0 && t < 5 ? t : 0];
}

class Book {
 public:
  std::vector<Node> nodes;
  std::string self;                             // the user's own node
  bool listed = false;                          // the whole contact list has come in
  std::vector<std::vector<uint8_t>> ask;        // commands to send, oldest first

  void connected(uint32_t unixTime) {
    listed = false;
    raw_.clear();
    ask.clear();
    std::vector<uint8_t> start = {1, 0, 0, 0, 0, 0, 0, 0};
    for (const char* p = "Tab5 manager"; *p; ++p) start.push_back((uint8_t)*p);
    ask.push_back({22, 3});
    ask.push_back(start);
    if (unixTime) setTime(unixTime);
    ask.push_back({4});
  }
  // A node without its own clock battery forgets the time when the car is off.
  void setTime(uint32_t t) { ask.push_back({6, (uint8_t)t, (uint8_t)(t >> 8), (uint8_t)(t >> 16), (uint8_t)(t >> 24)}); }

  // One message from the node. Returns the node it was about if that was just heard.
  Node* frame(const uint8_t* d, size_t n, uint32_t now) {
    if (!n) return nullptr;
    switch (d[0]) {
      case 5:
        if (n > 58) self = clean((const char*)d + 58, n - 58);
        return nullptr;
      case 4: listed = true; return nullptr;
      case 3: case 0x8A: {
        if (n < 144) return nullptr;
        Node* k = find(d + 1, true);
        if (!k) return nullptr;
        k->type = d[33];
        k->name = clean((const char*)d + 100, 32);
        const int32_t la = i32(d + 136), lo = i32(d + 140);
        const bool good = (la || lo) && abs(la) <= 90000000 && lo >= -180000000 && lo <= 180000000;
        k->lat = good ? la / 1e6 : 0;
        k->lon = good ? lo / 1e6 : 0;
        const bool waited = !k->details || k->fresh;
        k->details = true;
        if (d[0] == 0x8A) { hear(*k, now); return k; }
        return waited && k->fresh ? k : nullptr;
      }
      case 0x80: {
        if (n < 33) return nullptr;
        Node* k = find(d + 1, true);
        if (!k) return nullptr;
        hear(*k, now);
        std::vector<uint8_t> c(1, 30);  // ask for its newest name and position
        c.insert(c.end(), k->key, k->key + 32);
        if (ask.size() < 40) ask.push_back(c);
        return nullptr;  // told once the details are in
      }
      case 0x88:
        if (n > 3) { rssi_ = (int8_t)d[2]; raw_.assign(d + 3, d + n); }
        return nullptr;
      default: return nullptr;
    }
  }
  size_t heardCount() const { size_t c = 0; for (const Node& k : nodes) c += k.heard > 0; return c; }

 private:
  std::vector<uint8_t> raw_;  // the last radio packet, to match a signal to a node
  int rssi_ = 0;

  static int32_t i32(const uint8_t* p) { return (int32_t)(p[0] | p[1] << 8 | p[2] << 16 | (uint32_t)p[3] << 24); }
  static std::string clean(const char* s, size_t n) {
    std::string r;
    for (size_t i = 0; i < n && s[i]; ++i) if ((uint8_t)s[i] >= 32 && s[i] != 127) r += s[i];
    return r;
  }
  Node* find(const uint8_t* key, bool make) {
    for (Node& k : nodes) if (!memcmp(k.key, key, 32)) return &k;
    if (!make || nodes.size() >= 2000) return nullptr;
    Node k;
    memcpy(k.key, key, 32);
    nodes.push_back(k);
    return &nodes.back();
  }
  void hear(Node& k, uint32_t now) {
    ++k.heard;
    k.heardAt = now;
    k.fresh = true;
    k.rssi = std::search(raw_.begin(), raw_.end(), k.key, k.key + 32) != raw_.end() ? rssi_ : 0;
  }
};

// --------------------------------------------------------------- the log ----
static const char* const HEADER = "node_id,node_type,name,lat,lon,rssi,first_seen,public_key,my_lat,my_lon\n";
inline std::string row(const Node& k, const char* utc, double lat, double lon) {
  std::string name;
  for (char c : k.name) { if (c == '"') name += '"'; name += c; }
  char b[160], r[8] = "";
  if (k.rssi) snprintf(r, sizeof(r), "%d", k.rssi);
  std::string s = k.id() + "," + typeName(k.type) + ",\"" + name + "\"";
  snprintf(b, sizeof(b), ",%.6f,%.6f,%s,%s,", k.lat, k.lon, r, utc);
  s += b + k.hex();
  if (lat || lon) snprintf(b, sizeof(b), ",%.6f,%.6f\n", lat, lon); else snprintf(b, sizeof(b), ",,\n");
  return s + b;
}

inline std::string quote(const std::string& s) {
  std::string r = "\"";
  for (size_t i = 0; i < s.size(); ++i) {
    const uint8_t c = (uint8_t)s[i];
    if (c == '"' || c == '\\') { r += '\\'; r += (char)c; }
    else if (c < 32) r += ' ';
    else if (c < 128) r += (char)c;
    else {  // keep whole UTF-8 characters, drop broken ones
      const int more = c >= 0xF0 && c < 0xF5 ? 3 : c >= 0xE0 ? 2 : c >= 0xC2 ? 1 : 0;
      bool ok = more && c < 0xF5 && i + more < s.size();
      for (int k = 1; ok && k <= more; ++k) ok = ((uint8_t)s[i + k] & 0xC0) == 0x80;
      if (!ok) continue;
      r.append(s, i, more + 1);
      i += more;
    }
  }
  return r + '"';
}

// Collects rows of the log into WDGWars' format: each node once, only with a position.
class Upload {
 public:
  void add(const std::vector<std::string>& f) {
    if (f.size() < 8 || f[0].size() != 16 || f[7].size() != 64 || f[0] == "node_id") return;
    const double lat = atof(f[3].c_str()), lon = atof(f[4].c_str());
    if ((lat == 0 && lon == 0) || fabs(lat) > 90 || fabs(lon) > 180) return;
    if (f[1] == "NONE" || f[6].size() < 19) return;
    for (auto& o : list_) if (o[0] == f[0]) { const std::string first = o[6]; o = f; o[6] = std::min(first, f[6]); return; }
    list_.push_back(f);
  }
  size_t size() const { return list_.size(); }
  std::string json(size_t from = 0, size_t count = 1000) const {
    std::string s = "{\"networks\":[],\"aircraft\":[],\"meshcore_nodes\":[";
    for (size_t i = from; i < list_.size() && i < from + count; ++i) {
      const auto& f = list_[i];
      if (i > from) s += ',';
      char b[96];
      snprintf(b, sizeof(b), "\"lat\":%.6f,\"lon\":%.6f,\"rssi\":", atof(f[3].c_str()), atof(f[4].c_str()));
      s += "{\"node_id\":" + quote(f[0]) + ",\"node_type\":" + quote(f[1]) + ",\"name\":" + quote(f[2].empty() ? f[0] : f[2]) + "," + b;
      if (f[5].empty()) s += "null"; else s += std::to_string(atoi(f[5].c_str()));
      s += ",\"first_seen\":" + quote(f[6]) + ",\"type\":\"MESHCORE\",\"network\":\"meshcore\",\"public_key\":" + quote(f[7]) + "}";
    }
    return s + "]}";
  }
 private:
  std::vector<std::vector<std::string>> list_;
};

}  // namespace mesh
