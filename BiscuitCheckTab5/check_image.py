"""Stops a build that would not start on an early Tab5 or would not fit its slot."""
import struct, sys
d = open(sys.argv[1], "rb").read()
chip, = struct.unpack("<H", d[12:14])
low, high = struct.unpack("<HH", d[15:19])
print(f"chip {chip}, chip revisions {low} to {high}, {len(d)} bytes")
assert d[0] == 0xE9 and chip == 18, "not an ESP32-P4 app"
assert low <= 100, "would refuse to start on a revision 1.x chip"
assert 200_000 < len(d) < 0x600000
