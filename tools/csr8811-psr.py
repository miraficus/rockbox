#!/usr/bin/env python3
"""Convert the F20 HW3 vendor PSR to little-endian CSR8811 PSRAM records."""

import argparse
from pathlib import Path
import struct


def convert(source):
    records = bytearray()
    for line in source.read_text(encoding="ascii").splitlines():
        content = line.split("//", 1)[0].strip()
        if not content.startswith("&"):
            continue
        key_text, values = content[1:].split("=", 1)
        key = int(key_text, 16)
        # Keep the controller's own Bluetooth address. The dump is from another unit.
        if key == 0x0001:
            continue
        words = [int(value, 16) for value in values.split()]
        if not 1 <= len(words) <= 119:
            raise ValueError(f"Invalid word count for key {key:04x}")
        records.extend(struct.pack(f"<HH{len(words)}H", key, len(words), *words))
    if not records:
        raise ValueError("No CSR8811 settings found")
    return records


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    args.output.write_bytes(convert(args.source))
