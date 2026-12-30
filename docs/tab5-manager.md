# Tab5 manager: plan

**Why:** a bigger screen than the Cardputer for driving, with a live map and the saved drives.

**Rules**
- Never write to the ESP32-C6. The app matches the C6 software SquachWatch installed (ESP-Hosted 2.12.13).
- Never write a charging setting. Only read the power chip.
- SquachWatch stays in app slot 1 (`app0`). Ours goes in slot 2 (`app1`), with a way back on screen.
- The Cardputer firmware stays as it is.

**Steps**
1. (done, all passed 2026-12-29 except the GPS, not there yet) Tab5 check: proves radio, bridge, GPS (Unit GPS v1.1 on Port A), SD card and battery on the real board.
2. (built, 0.1.0) Manager: same logic as `BiscuitManagerADV/ManagerCore.h`, touch screen, live map with new networks, WiGLE files.
3. (built, 0.2.0) WDGWars team territory: fetched at home with the key in config.txt, used offline.
4. (built, 0.3.0) Live territory over a hotspot, recap after a drive, saved drives, uploads. Bridge 0.1.4 adds numbers per board.
5. (built, 0.4.0) MeshCore nodes: Bluetooth to a companion node with its PIN, nodes on the map, heard ones in `mesh_nodes.csv` and to WDGWars. A node serves one Bluetooth app at a time, so it has an on/off switch, off by default. It never takes messages from the node.
6. MeshCore messages. Uses the Tab5 keyboard (I2C 0x6D, SDA 0, SCL 1, INT 50); an on-screen keyboard is an option, off by default. First to settle: how phone and Tab5 share, since a message read by one app is gone for the other.

**Map:** tiles on the SD card, made from open map data, Florida first. OpenStreetMap's own tile server does not allow offline use.

**Ways considered:** updating the C6 to the newest release (rejected: a bad update needs wires to recover);
replacing SquachWatch (rejected: loses the working fallback); a second app slot (chosen).
