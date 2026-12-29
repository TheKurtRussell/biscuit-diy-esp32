"""Writes the boot marker (otadata) that starts the app in the second slot."""
import binascii, struct, sys

def entry(seq):
    crc = binascii.crc32(struct.pack("<I", seq), 0xFFFFFFFF) & 0xFFFFFFFF
    return (struct.pack("<I", seq) + b"\xff" * 24 + struct.pack("<I", crc)).ljust(4096, b"\xff")

# The first slot's marker is known from Espressif's boot_app0.bin: check the sum.
assert entry(1)[:32].hex() == "01000000" + "ff" * 24 + "9a984347"
data = entry(2) + b"\xff" * 4096
assert len(data) == 0x2000
open(sys.argv[1], "wb").write(data)
