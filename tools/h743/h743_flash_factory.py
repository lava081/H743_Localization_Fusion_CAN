#!/usr/bin/env python3
"""Initial H743 Bootloader-only installation via official prebuilt probe-rs CLI.

OFFLINE unless --execute is supplied. Validates that the Bootloader ELF (or BIN)
maps exclusively inside the first 128 KiB Flash sector at 0x08000000..0x08020000
so APP_A (0x08020000) and APP_B (0x081C0000) remain outside the write range.
Never passes --chip-erase.
"""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path
import shutil
import struct
import subprocess
import sys
import tempfile

from h743_boot_cli import BootError, extract_elf32_flash

BASE, SIZE = 0x08000000, 0x20000
CHIP = 'STM32H743ZITx'


def load_bootloader(path: Path, expected_sha256: str | None = None) -> dict:
    raw = path.read_bytes()
    file_sha = hashlib.sha256(raw).hexdigest()
    is_elf = raw[:4] == b'\x7fELF'
    flash = extract_elf32_flash(raw, BASE, SIZE) if is_elf else raw
    if not 8 <= len(flash) <= SIZE:
        raise BootError('Bootloader image must contain 8..131072 bytes for 0x08000000')
    msp, reset = struct.unpack_from('<II', flash)
    if (msp & 7 or not 0x24000000 < msp <= 0x24080000 or not reset & 1 or
            not BASE + 8 <= (reset & ~1) < BASE + len(flash)):
        raise BootError('Bootloader MSP/Reset vector differs from 0x08000000 partition')
    flash_sha = hashlib.sha256(flash).hexdigest()
    if expected_sha256 is not None:
        exp = expected_sha256.lower()
        if exp not in (file_sha, flash_sha):
            raise BootError('Bootloader SHA256 differs from --sha256')
    return {
        'raw': raw,
        'is_elf': is_elf,
        'file_sha256': file_sha,
        'flash_sha256': flash_sha,
        'flash_bytes': len(flash),
        'initial_msp': msp,
        'reset_vector': reset,
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--boot', type=Path, required=True,
                        help='h743-boot.elf (recommended) or raw bootloader.bin')
    parser.add_argument('--sha256', help='expected ELF or Flash payload SHA256')
    parser.add_argument('--probe', help='explicit ST-Link selector VID:PID:SERIAL (required for --execute)')
    parser.add_argument('--speed', type=int, default=500, help='SWD speed in kHz (default: 500, max: 500)')
    parser.add_argument('--probe-rs', default='probe-rs',
                        help='path to official prebuilt probe-rs binary (default: probe-rs)')
    parser.add_argument('--execute', action='store_true',
                        help='program and verify the 128 KiB Bootloader sector via ST-Link')
    args = parser.parse_args(argv)

    try:
        if not 50 <= args.speed <= 500:
            raise BootError('SWD --speed must be within 50..500 kHz')
        info = load_bootloader(args.boot, args.sha256)
        summary = {
            'schema': 'h743-bootloader-preflight-v2',
            'chip': CHIP,
            'origin': BASE,
            'sector_capacity': SIZE,
            'format': 'elf32-littlearm' if info['is_elf'] else 'raw-bin',
            'file_sha256': info['file_sha256'],
            'flash_sha256': info['flash_sha256'],
            'flash_bytes': info['flash_bytes'],
            'initial_msp': info['initial_msp'],
            'reset_vector': info['reset_vector'],
            'chip_erase': False,
            'hardware_written': False,
        }
        if not args.execute:
            print(json.dumps(summary, indent=2, sort_keys=True))
            return 0

        if not args.probe or args.probe.count(':') < 2:
            raise BootError('--execute requires explicit --probe VID:PID:SERIAL')
        exe = shutil.which(args.probe_rs)
        if not exe:
            raise BootError(f'prebuilt probe-rs CLI not found: {args.probe_rs}')

        # Seal the verified bytes in a private temporary file so path mutation cannot swap inputs.
        suffix = '.elf' if info['is_elf'] else '.bin'
        with tempfile.TemporaryDirectory(prefix='h743-boot-') as tmp:
            staged = Path(tmp) / ('h743-boot' + suffix)
            staged.write_bytes(info['raw'])
            cmd = [
                exe, 'download',
                '--chip', CHIP,
                '--protocol', 'swd',
                '--speed', str(args.speed),
                '--probe', args.probe,
                '--verify',
            ]
            if not info['is_elf']:
                cmd.extend(['--binary-format', 'bin', '--base-address', hex(BASE)])
            cmd.append(str(staged))
            subprocess.run(cmd, check=True)
            subprocess.run([
                exe, 'reset',
                '--chip', CHIP,
                '--protocol', 'swd',
                '--speed', str(args.speed),
                '--probe', args.probe,
            ], check=True)

        summary['hardware_written'] = True
        summary['probe'] = args.probe
        summary['verified'] = True
        print(json.dumps(summary, indent=2, sort_keys=True))
        return 0
    except (BootError, OSError, subprocess.CalledProcessError, struct.error, ValueError) as exc:
        print(f'h743_flash_factory: {exc}', file=sys.stderr)
        return 1


if __name__ == '__main__':
    raise SystemExit(main())
