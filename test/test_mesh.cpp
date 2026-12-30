#include <cstdio>
#include "../BiscuitManagerTab5/src/Mesh.h"
#include "../BiscuitManagerTab5/src/Recap.h"
#define CHECK(x) do { if (!(x)) { printf("FAILED line %d: %s\n", __LINE__, #x); return 1; } } while (0)
typedef std::vector<uint8_t> B;
static void put(B& b, uint32_t v) { for (int i = 0; i < 4; ++i) b.push_back((uint8_t)(v >> 8 * i)); }
static B contact(uint8_t code, uint8_t id, uint8_t type, const char* name, double lat, double lon) {  // as MyMesh::writeContactRespFrame
  B b{code};
  b.insert(b.end(), 32, id);
  b.push_back(type); b.push_back(0); b.push_back(0);
  b.insert(b.end(), 64, 0);
  char n[32] = {}; strncpy(n, name, 31); b.insert(b.end(), n, n + 32);
  put(b, 1); put(b, (uint32_t)(int32_t)lround(lat * 1e6)); put(b, (uint32_t)(int32_t)lround(lon * 1e6)); put(b, 2);
  return b;
}
int main(int argc, char** argv) {
  mesh::Book k;
  auto feed = [&](const B& b, uint32_t t = 5) { return k.frame(b.data(), b.size(), t); };
  k.connected(1798600000);
  CHECK(k.ask.size() == 4 && k.ask[0][0] == 22 && k.ask[1][0] == 1 && k.ask[1].size() > 8 && k.ask[2][0] == 6 && k.ask[2].size() == 5 && k.ask[3] == B{4});
  for (const B& c : k.ask) CHECK(c[0] != 10 && c[0] != 2 && c[0] != 3 && c[0] != 7);  // never takes or sends messages
  k.ask.clear();
  B self{5, 1, 22, 22}; self.insert(self.end(), 32, 7); self.insert(self.end(), 22, 0); for (char c : std::string("My node")) self.push_back(c);
  CHECK(!feed(self) && k.self == "My node");
  CHECK(!feed(contact(3, 1, 2, "Hill \"top\"", 28.5, -81.3)) && k.nodes.size() == 1 && k.heardCount() == 0 && k.nodes[0].placed());
  CHECK(!feed({4}) && k.listed);
  // Heard again: the signal comes from the packet that holds its key, details are asked for.
  B raw{0x88, 20, (uint8_t)-97, 0x11, 0x00}; raw.insert(raw.end(), 32, 1); raw.push_back(9);
  feed(raw);
  B adv{0x80}; adv.insert(adv.end(), 32, 1);
  CHECK(!feed(adv, 9) && k.nodes[0].fresh && k.nodes[0].rssi == -97 && k.ask.size() == 1 && k.ask[0][0] == 30 && k.ask[0].size() == 33);
  mesh::Node* n = feed(contact(3, 1, 2, "Hill \"top\"", 28.51, -81.31));
  CHECK(n && n->lat == 28.51 && n->heard == 1);
  n->fresh = false;
  CHECK(!feed(contact(3, 1, 2, "Hill \"top\"", 28.51, -81.31)));
  n = feed(contact(0x8A, 2, 1, "Zo\xC3\xAB \xF0\x9F\x9A\x97", 0, 0));
  CHECK(n && !n->placed() && n->rssi == 0 && k.heardCount() == 2);
  feed(contact(0x8A, 3, 3, "Far", 95, 10)); CHECK(!k.nodes[2].placed());
  for (size_t i = 0; i < 148; ++i) { B c = contact(3, 9, 2, "x", 1, 1); c.resize(i); feed(c); }
  CHECK(k.nodes.size() == 3 + 1);  // only a frame with a whole description counts
  // The log and the upload.
  const std::string r1 = mesh::row(k.nodes[0], "2026-12-30 05:00:00", 28.4, -81.2), r2 = mesh::row(k.nodes[1], "2026-12-30 05:01:00", 0, 0);
  CHECK(r1.compare(0, 26, "0101010101010101,REPEATER,") == 0);
  mesh::Upload u;
  std::vector<std::string> f;
  for (std::string line : {std::string(mesh::HEADER), r1, r2, r1, std::string("junk\n")}) { line.pop_back(); rc::split(line, f); u.add(f); }
  std::string later = mesh::row(k.nodes[0], "2026-12-29 01:00:00", 0, 0); later.pop_back(); rc::split(later, f); u.add(f);
  CHECK(u.size() == 1);
  const std::string j = u.json();
  CHECK(j.find("\"name\":\"Hill \\\"top\\\"\"") != std::string::npos && j.find("2026-12-29 01:00:00") != std::string::npos && j.find("\"rssi\":-97") != std::string::npos);
  CHECK(mesh::quote("a\xFF\xC3") == "\"a\"" && mesh::quote("Zo\xC3\xAB\n") == "\"Zo\xC3\xAB \"" && mesh::quote("\xF0\x9F\x9A\x97") == "\"\xF0\x9F\x9A\x97\"");
  if (argc > 1) puts(j.c_str()); else puts("mesh OK");
}
