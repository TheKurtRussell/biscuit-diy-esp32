// The parts of the Cardputer ADV manager that need no hardware: GPS sentences,
// the scanner's messages, choosing what to save, and WiGLE rows.
// Tested on a PC by test/test_manager.cpp. MIT License.
#pragma once
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <string>

namespace mc {

// ---------------------------------------------------------------- GPS ------
struct Fix {
  bool valid = false, timeValid = false;
  double lat = 0, lon = 0;
  float alt = 0, hdop = 99, kmh = 0;
  int sats = 0, year = 0, month = 0, day = 0, hour = 0, minute = 0, second = 0;
  uint32_t at = 0;  // when the last good position arrived
};

class Nmea {
 public:
  Fix fix;
  uint32_t sentences = 0;  // with a correct checksum: shows the GPS is talking

  void feed(char c, uint32_t now) {
    if (c == '$') { n_ = 0; on_ = true; return; }
    if (!on_) return;
    if (c == '\r' || c == '\n') { on_ = false; b_[n_] = 0; line(now); return; }
    if (n_ >= sizeof(b_) - 1) { on_ = false; return; }
    b_[n_++] = c;
  }
  // Good enough to put a network on the map.
  bool usable(uint32_t now) const {
    return fix.valid && fix.timeValid && fix.at && now - fix.at < 3000 && fix.hdop < 10;
  }

 private:
  char b_[100];
  size_t n_ = 0;
  bool on_ = false;

  static int two(const char* s) { return (s[0] - '0') * 10 + (s[1] - '0'); }
  static bool digits(const char* s, int n) {
    for (int i = 0; i < n; ++i) if (s[i] < '0' || s[i] > '9') return false;
    return true;
  }
  static bool angle(const char* v, const char* hemi, double& out) {
    const char* dot = strchr(v, '.');
    const int whole = dot ? (int)(dot - v) : (int)strlen(v);
    if (whole < 3 || !*hemi) return false;
    const double raw = atof(v), deg = floor(raw / 100);
    out = deg + (raw - deg * 100) / 60;
    if (*hemi == 'S' || *hemi == 'W') out = -out;
    return fabs(out) <= ((*hemi == 'N' || *hemi == 'S') ? 90 : 180);
  }

  void line(uint32_t now) {
    char* star = strchr(b_, '*');
    if (!star || strlen(star) < 3) return;
    uint8_t sum = 0;
    for (char* p = b_; p < star; ++p) sum ^= (uint8_t)*p;
    if (sum != strtoul(star + 1, nullptr, 16)) return;
    *star = 0;
    ++sentences;
    const char* f[20];
    int n = 0;
    f[n++] = b_;
    for (char* p = b_; *p && n < 20; ++p) if (*p == ',') { *p = 0; f[n++] = p + 1; }
    if (strlen(f[0]) != 5) return;
    if (!strcmp(f[0] + 2, "RMC") && n >= 10) {
      double lat, lon;
      const bool ok = f[2][0] == 'A' && angle(f[3], f[4], lat) && angle(f[5], f[6], lon);
      // The clock can be right before the position is, but only trust it with a fix.
      if (ok && strlen(f[1]) >= 6 && strlen(f[9]) == 6 && digits(f[1], 6) && digits(f[9], 6)) {
        fix.hour = two(f[1]); fix.minute = two(f[1] + 2); fix.second = two(f[1] + 4);
        fix.day = two(f[9]); fix.month = two(f[9] + 2); fix.year = 2000 + two(f[9] + 4);
        fix.timeValid = fix.year >= 2026;
      }
      fix.valid = ok;
      if (ok) { fix.lat = lat; fix.lon = lon; fix.kmh = (float)atof(f[7]) * 1.852f; fix.at = now; }
    } else if (!strcmp(f[0] + 2, "GGA") && n >= 10) {
      fix.sats = atoi(f[7]);
      fix.hdop = *f[8] ? (float)atof(f[8]) : 99;
      if (*f[9]) fix.alt = (float)atof(f[9]);
    }
  }
};

// ------------------------------------------------------- scanner messages ---
struct Record {
  bool wifi = false;
  uint8_t mac[6] = {};
  std::string name, auth;
  int channel = 0, rssi = 0;
};

inline bool parseMac(const char* s, uint8_t m[6]) {
  for (int i = 0; i < 6; ++i) {
    char h[3] = {s[0], s[0] ? s[1] : '\0', 0}, *end;
    m[i] = (uint8_t)strtoul(h, &end, 16);
    if (end != h + 2 || s[2] != (i < 5 ? ':' : ',')) return false;
    s += 3;
  }
  return true;
}

// DATA:AP:ssid,mac,channel,rssi,[security]  or  DATA:BT:name,mac,rssi,BLE...
inline bool parseRecord(const std::string& s, Record& r) {
  const bool ap = s.compare(0, 8, "DATA:AP:") == 0;
  if (!ap && s.compare(0, 8, "DATA:BT:") != 0) return false;
  // Names should hold no comma, but look for the address in case one does.
  for (size_t c = s.find(',', 8); c != std::string::npos; c = s.find(',', c + 1)) {
    if (s.size() < c + 19 || !parseMac(s.c_str() + c + 1, r.mac)) continue;
    r.wifi = ap;
    r.name = s.substr(8, c - 8);
    const char* p = s.c_str() + c + 19;
    char* end;
    if (ap) {
      r.channel = (int)strtol(p, &end, 10);
      if (end == p || *end != ',' || r.channel < 1 || r.channel > 177) return false;
      p = end + 1;
    } else {
      r.channel = 0;
    }
    r.rssi = (int)strtol(p, &end, 10);
    if (end == p || r.rssi < -127 || r.rssi > 20) return false;
    r.auth = ap && *end == ',' ? end + 1 : "";
    return true;
  }
  return false;
}

// --------------------------------------------------------- what to save -----
// Remembers each device's best signal in 4 bytes: a device is saved when it is
// new, and again when it is clearly stronger, which is nearer to where it is.
class Seen {
 public:
  enum Result { SAME, NEW, STRONGER };
  // slots: a multiple of 4. Returns false when memory is short.
  bool begin(uint32_t slots) {
    free(e_);
    e_ = (uint32_t*)calloc(slots, 4);
    sets_ = e_ ? slots / 4 : 0;
    return e_ != nullptr;
  }
  uint32_t slots() const { return sets_ * 4; }
  void clear() { if (e_) memset(e_, 0, (size_t)sets_ * 16); }
  ~Seen() { free(e_); }

  Result check(const uint8_t mac[6], bool wifi, int rssi) {
    if (!e_) return NEW;
    uint64_t h = 1469598103934665603ull ^ (wifi ? 1 : 2);
    for (int i = 0; i < 6; ++i) h = (h ^ mac[i]) * 1099511628211ull;
    h ^= h >> 32; h *= 0x9E3779B97F4A7C15ull; h ^= h >> 29;
    uint32_t* s = e_ + (size_t)(h % sets_) * 4;
    const uint32_t tag = (uint32_t)(h >> 39) | 1;                       // 25 bits, never 0
    const uint32_t level = (uint32_t)(rssi < -127 ? 0 : rssi > 0 ? 127 : rssi + 127);  // 7 bits
    int spot = -1;
    for (int i = 0; i < 4; ++i) {
      if (s[i] >> 7 == tag) {
        if (level < (s[i] & 127) + 6) return SAME;
        s[i] = tag << 7 | level;
        return STRONGER;
      }
      if (!s[i] && spot < 0) spot = i;
    }
    if (spot < 0) spot = (int)(next_++ & 3);  // full: forget one, it is only saved again if met again
    s[spot] = tag << 7 | level;
    return NEW;
  }

 private:
  uint32_t* e_ = nullptr;
  uint32_t sets_ = 0, next_ = 0;
};

// ------------------------------------------------------------- WiGLE CSV ----
inline std::string csvHeader(const char* version) {
  return std::string("WigleWifi-1.6,appRelease=") + version +
         ",model=Cardputer-Adv,release=" + version +
         ",device=biscuit-manager-adv,display=240x135,board=ESP32-S3,brand=M5Stack,star=Sol,body=3,subBody=0\n"
         "MAC,SSID,AuthMode,FirstSeen,Channel,Frequency,RSSI,CurrentLatitude,CurrentLongitude,"
         "AltitudeMeters,AccuracyMeters,RCOIs,MfgrId,Type\n";
}
inline int frequency(int ch) { return ch == 14 ? 2484 : ch < 14 ? 2407 + 5 * ch : 5000 + 5 * ch; }
inline std::string field(const std::string& s) {
  if (s.find_first_of(",\"\r\n") == std::string::npos) return s;
  std::string r = "\"";
  for (char c : s) { if (c == '"') r += '"'; if (c != '\r' && c != '\n') r += c; }
  return r + '"';
}
inline std::string csvRow(const Record& r, const Fix& f) {
  char a[64], b[128];
  snprintf(a, sizeof(a), "%02x:%02x:%02x:%02x:%02x:%02x", r.mac[0], r.mac[1], r.mac[2], r.mac[3], r.mac[4], r.mac[5]);
  snprintf(b, sizeof(b), "%04d-%02d-%02d %02d:%02d:%02d", f.year, f.month, f.day, f.hour, f.minute, f.second);
  std::string s = std::string(a) + ',' + field(r.name) + ',' + (r.wifi ? field(r.auth + "[ESS]") : "[LE]") + ',' + b;
  if (r.wifi) snprintf(b, sizeof(b), ",%d,%d,%d", r.channel, frequency(r.channel), r.rssi);
  else snprintf(b, sizeof(b), ",0,,%d", r.rssi);
  s += b;
  snprintf(b, sizeof(b), ",%.6f,%.6f,%.1f,%.1f,,,%s\n", f.lat, f.lon, f.alt, f.hdop * 2.5f, r.wifi ? "WIFI" : "BLE");
  return s + b;
}

// ---------------------------------------------------------------- misc ------
// Rebuilds whole lines from notifications, which may split them.
class LineBuffer {
 public:
  template <class F> void add(const uint8_t* d, size_t n, F line) {
    for (size_t i = 0; i < n; ++i) {
      if (d[i] == '\n') {
        if (len_ && !skip_) { buf_[len_] = 0; line(buf_, len_); }
        len_ = 0;
        skip_ = false;
      } else if (d[i] != '\r') {
        if (len_ < sizeof(buf_) - 1) buf_[len_++] = (char)d[i];
        else skip_ = true;
      }
    }
  }
  void clear() { len_ = 0; skip_ = false; }
 private:
  char buf_[240];
  size_t len_ = 0;
  bool skip_ = false;
};

// "name = value" from the settings file; # starts a comment line.
inline bool setting(const std::string& line, std::string& key, std::string& value) {
  auto trim = [](std::string s) {
    const size_t a = s.find_first_not_of(" \t\r\n\xEF\xBB\xBF"), b = s.find_last_not_of(" \t\r\n");
    return a == std::string::npos ? std::string() : s.substr(a, b - a + 1);
  };
  const std::string t = trim(line);
  const size_t eq = t.find('=');
  if (t.empty() || t[0] == '#' || eq == std::string::npos) return false;
  key = trim(t.substr(0, eq));
  value = trim(t.substr(eq + 1));
  return !key.empty() && !value.empty();
}

// Metres between two nearby points.
inline double metres(double lat1, double lon1, double lat2, double lon2) {
  const double k = 0.017453292519943295, x = (lon2 - lon1) * k * cos((lat1 + lat2) / 2 * k), y = (lat2 - lat1) * k;
  return sqrt(x * x + y * y) * 6371000;
}

// When to send files without being asked: only at home, never during a drive
// that is still receiving. The bridge going quiet there means the car is off.
struct AutoState {
  bool ready = false, home = false, driving = false, unsent = false, blocked = false;
  uint32_t quietMs = 0;  // driving: time without the bridge. Otherwise: time since anything happened
};
enum AutoStep { AUTO_WAIT, AUTO_COUNTDOWN, AUTO_SEND };
static const uint32_t AUTO_LOST_MS = 90000, AUTO_IDLE_MS = 15000;
inline AutoStep autoStep(const AutoState& s) {
  if (!s.ready || !s.home || s.blocked) return AUTO_WAIT;
  if (s.driving) return s.quietMs >= AUTO_LOST_MS ? AUTO_SEND : AUTO_WAIT;
  if (!s.unsent) return AUTO_WAIT;
  return s.quietMs >= AUTO_IDLE_MS ? AUTO_SEND : AUTO_COUNTDOWN;
}

// Network names come from strangers, so make them harmless inside a web page.
inline std::string html(const std::string& s) {
  std::string r;
  for (char c : s) {
    if (c == '&') r += "&amp;"; else if (c == '<') r += "&lt;"; else if (c == '>') r += "&gt;";
    else if (c == '"') r += "&quot;"; else if (c == '\'') r += "&#39;"; else if ((uint8_t)c >= 0x20) r += c;
  }
  return r;
}

// Status number from "HTTP/1.1 202 Accepted", or 0.
inline int httpStatus(const std::string& response) {
  return response.compare(0, 7, "HTTP/1.") == 0 && response.size() > 12 ? atoi(response.c_str() + 9) : 0;
}

}  // namespace mc
