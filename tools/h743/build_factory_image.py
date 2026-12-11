#!/usr/bin/env python3
"""Assemble a new H743 boot+A layout offline; never open/program a device."""
from __future__ import annotations
import argparse
import hashlib
import json
from pathlib import Path
import struct
from h743_boot_cli import BootError, SLOTS, crc32c, extract_elf32_flash, load_image
BASE, END, BOOT_BYTES = 0x08000000, 0x08200000, 0x20000


def manifest_word(image):
    slot, origin, _ = SLOTS[image.slot]
    first = struct.pack('<7I', 0x314D3748, 1, slot, origin, len(image.data),
                        image.crc, (~len(image.data)) & 0xFFFFFFFF)
    return first + struct.pack('<I', crc32c(first))


def intel_hex(segments):
    records, current = [], None
    def record(address, kind, payload):
        raw = bytes((len(payload), address >> 8, address & 255, kind)) + payload
        return ':' + (raw + bytes(((-sum(raw)) & 255,))).hex().upper()
    for origin, data in segments:
        for offset in range(0, len(data), 16):
            address = origin + offset
            if current != address >> 16:
                current = address >> 16
                records.append(record(0, 4, current.to_bytes(2, 'big')))
            records.append(record(address & 0xFFFF, 0, data[offset:offset + 16]))
    records.append(':00000001FF')
    return '\n'.join(records) + '\n'


def assemble(boot_path: Path, app_path: Path, output: Path):
    outputs = {output.resolve(), output.with_suffix('.hex').resolve(), output.with_suffix('.json').resolve()}
    if outputs & {boot_path.resolve(), app_path.resolve()}:
        raise BootError('factory outputs must differ from input images')
    boot_raw = boot_path.read_bytes()
    boot = extract_elf32_flash(boot_raw, BASE, BOOT_BYTES) if boot_raw[:4] == b'\x7fELF' else boot_raw
    if not 8 <= len(boot) <= BOOT_BYTES:
        raise BootError('boot image exceeds its128KiB partition')
    msp, reset = struct.unpack_from('<II', boot)
    if msp & 7 or not (0x24000000 < msp <= 0x24080000) or not reset & 1 or not (BASE + 8 <= (reset & ~1) < BASE + len(boot)):
        raise BootError('boot binary vector/origin mismatch')
    app = load_image(app_path, 'A')
    _, origin, capacity = SLOTS['A']
    metadata_address = origin + capacity
    metadata = manifest_word(app)
    segments = [(BASE, boot), (origin, app.data), (metadata_address, metadata)]
    result = bytearray(b'\xff' * (END - BASE))
    for address, data in segments:
        result[address - BASE:address - BASE + len(data)] = data
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_bytes(result)
    output.with_suffix('.hex').write_text(intel_hex(segments))
    summary = {'schema': 'h743-factory-layout-v1', 'base': BASE, 'length': len(result),
               'sha256': hashlib.sha256(result).hexdigest(),
               'boot_sha256': hashlib.sha256(boot).hexdigest(), 'boot_length': len(boot),
               'app_a': app.manifest(), 'app_a_commit_address': metadata_address,
               'app_b': 'erased', 'serial_updates': 'target slot only; preserve boot and other slot',
               'hardware_written': False}
    output.with_suffix('.json').write_text(json.dumps(summary, indent=2) + '\n')
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--boot', required=True, type=Path)
    parser.add_argument('--app-a', required=True, type=Path)
    parser.add_argument('--output', required=True, type=Path)
    args = parser.parse_args()
    try:
        print(json.dumps(assemble(args.boot, args.app_a, args.output), indent=2))
    except (OSError, ValueError, BootError) as exc:
        parser.exit(2, f'factory image rejected: {exc}\n')


if __name__ == '__main__':
    main()
