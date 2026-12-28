// The Biscuit Manager text protocol, kept apart from the radio code so it can
// be tested on a PC (test/test_link.cpp). MIT License.
// Source: Biscuit Wiki > 3rd-Party Integration (GATT Reference, Commands, Wardrive).
#pragma once
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <string>

namespace bl {

struct Port {
  virtual ~Port() {}
  virtual uint32_t now() = 0;
  virtual bool notify(const uint8_t* data, size_t len) = 0;  // false = try again later
  virtual size_t room() = 0;                                 // bytes per notification
  virtual void log(const char* line) = 0;
};

// Skips repeats: a device is sent again if clearly stronger, or after a while.
class Recent {
 public:
  bool shouldSend(const uint8_t mac[6], int rssi, uint32_t now) {
    for (uint16_t i = 0; i < N; ++i) {
      Entry& e = e_[i];
      if (!e.used || memcmp(e.mac, mac, 6) != 0) continue;
      if (rssi < e.rssi + 6 && now - e.at < 30000) return false;
      e.rssi = (int8_t)rssi; e.at = now;
      return true;
    }
    Entry& e = e_[pos_];
    pos_ = (uint16_t)((pos_ + 1) % N);
    memcpy(e.mac, mac, 6);
    e.rssi = (int8_t)rssi; e.at = now; e.used = true;
    return true;
  }
  void clear() { memset(e_, 0, sizeof(e_)); pos_ = 0; }
 private:
  static const uint16_t N = 400;
  struct Entry { uint8_t mac[6]; int8_t rssi; bool used; uint32_t at; };
  Entry e_[N] = {};
  uint16_t pos_ = 0;
};

class Link {
 public:
  explicit Link(Port& p) : p_(p) {}

  bool wifi() const { return wifi_; }
  bool ble() const { return ble_; }
  bool scanning() const { return wifi_ || ble_; }
  bool subscribed() const { return sub_; }
  uint32_t sent() const { return sent_; }
  uint32_t dropped() const { return dropped_; }

  std::string status() const {
    return std::string("{\"status\":") + (scanning() ? "2" : "1") + ",\"battery\":-1,\"sd\":false}";
  }

  void onSubscribe() {
    reset();
    sub_ = true;
    lastTime_ = p_.now();
    line("TIME:REQUEST:");
    line("STATUS:1:Ready");
  }
  void onDisconnect() { reset(); }

  // Raw bytes from the Command characteristic; may hold several lines.
  void onWrite(const char* data, size_t len) {
    size_t start = 0;
    for (size_t i = 0; i <= len; ++i) {
      if (i < len && data[i] != '\n') continue;
      size_t end = i;
      while (end > start && (data[end - 1] == '\r' || data[end - 1] == '\0')) --end;
      if (end > start) command(std::string(data + start, end - start));
      start = i + 1;
    }
  }

  void ap(const uint8_t mac[6], const char* ssid, int ch, int rssi, const char* auth) {
    if (!sub_ || !wifi_ || !recent_.shouldSend(mac, rssi, p_.now())) return;
    char b[128];
    snprintf(b, sizeof(b), "DATA:AP:%s,%s,%d,%d,%s", clean(ssid).c_str(), addr(mac).c_str(), ch, rssi, auth);
    data(b);
  }
  void bt(const uint8_t mac[6], const char* name, int rssi) {
    if (!sub_ || !ble_ || !recent_.shouldSend(mac, rssi, p_.now())) return;
    char b[128];
    snprintf(b, sizeof(b), "DATA:BT:%s,%s,%d,BLE", clean(name).c_str(), addr(mac).c_str(), rssi);
    data(b);
  }

  // Call often: sends queued text and repeats the time request until answered.
  void tick() {
    if (!sub_) return;
    const uint32_t t = p_.now();
    if (!timed_ && t - lastTime_ >= 5000) { lastTime_ = t; line("TIME:REQUEST:"); }
    flush();
  }

 private:
  void reset() {
    sub_ = wifi_ = ble_ = timed_ = false;
    out_.clear();
    recent_.clear();
  }

  static std::string addr(const uint8_t m[6]) {
    char b[18];
    snprintf(b, sizeof(b), "%02X:%02X:%02X:%02X:%02X:%02X", m[0], m[1], m[2], m[3], m[4], m[5]);
    return b;
  }
  static std::string clean(const char* s) {
    std::string r;
    for (size_t i = 0; s && s[i] && i < 32; ++i) {
      const uint8_t c = (uint8_t)s[i];
      r += (c == ',' || c < 0x20 || c == 0x7F) ? '_' : (char)c;
    }
    return r;
  }

  void command(const std::string& s) {
    if (s.compare(0, 10, "TIME:SYNC:") == 0) { timed_ = true; return; }
    if (s.compare(0, 4, "CMD:") != 0) return;
    const size_t colon = s.find(':', 4);
    const std::string cmd = s.substr(4, colon == std::string::npos ? std::string::npos : colon - 4);
    const std::string arg = colon == std::string::npos ? "" : s.substr(colon + 1);
    if (cmd.empty() || cmd.size() > 24) return;
    p_.log(("App: " + cmd).c_str());  // arguments are not logged: some carry WiFi passwords

    if (cmd == "stopscan") {
      wifi_ = ble_ = false;
      line("RSP:stopscan:OK");
      line("STATUS:1:Ready");
    } else if (cmd == "wardriveall") {
      start(cmd, true, true, "Scan started: wardriveall");
    } else if (cmd == "wardrive") {
      start(cmd, true, false, "Scan started: wardrive");
    } else if (cmd == "scanap" || cmd == "scanall") {
      start(cmd, true, false, "Scanning...");  // access points only, no stations
    } else if (cmd == "btwardrive") {
      start(cmd, false, true, "Scan started: btwardrive");
    } else if (cmd == "sniffbt" && (arg.empty() || arg == "type=all")) {
      start(cmd, false, true, "Scan started: all");
    } else {
      line("RSP:" + cmd + ":ERROR:unsupported");
    }
  }

  void start(const std::string& cmd, bool w, bool b, const char* text) {
    if (w != wifi_ || b != ble_) recent_.clear();  // the app may repeat a command
    wifi_ = w;
    ble_ = b;
    line("RSP:" + cmd + ":OK");
    line(std::string("STATUS:2:") + text);
  }

  void data(const char* s) {
    if (out_.size() > 3000) { ++dropped_; return; }  // phone too slow: drop, keep replies flowing
    ++sent_;
    line(s);
  }
  void line(const std::string& s) { out_ += s; out_ += '\n'; }

  void flush() {
    size_t room = p_.room();
    if (room > 240) room = 240;
    for (int i = 0; i < 6 && !out_.empty(); ++i) {
      size_t n = out_.size();
      if (n > room) {
        const size_t cut = out_.rfind('\n', room - 1);
        n = cut == std::string::npos ? room : cut + 1;  // whole lines when they fit
      }
      if (!p_.notify((const uint8_t*)out_.data(), n)) return;
      out_.erase(0, n);
    }
  }

  Port& p_;
  Recent recent_;
  std::string out_;
  bool sub_ = false, wifi_ = false, ble_ = false, timed_ = false;
  uint32_t lastTime_ = 0, sent_ = 0, dropped_ = 0;
};

}  // namespace bl
