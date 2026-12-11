#!/usr/bin/env python3
"""Assemble deterministic H743 firmware Release bundle metadata and archive."""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path
import tarfile

SOURCE_SUFFIXES = ('.rs', '.toml', '.lock', '.x', '.py', '.sh')


def sha256_file(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def build_source_manifest(repo_root: Path) -> dict:
    files = {}
    for rel_dir in ('rust', 'profiles', 'protocol'):
        base = repo_root / rel_dir
        if not base.is_dir():
            continue
        for path in sorted(base.rglob('*')):
            if not path.is_file():
                continue
            rel = path.relative_to(repo_root)
            if {'target', 'examples', 'tests', '__pycache__'} & set(rel.parts):
                continue
            if rel.parts[0] == 'rust' and path.suffix.lower() not in SOURCE_SUFFIXES:
                continue
            files[rel.as_posix()] = sha256_file(path)
    return {
        'schema': 'h743-mcu-source-manifest-v1',
        'files': files,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--repo-root', type=Path, required=True)
    parser.add_argument('--stage-dir', type=Path, required=True)
    parser.add_argument('--version', required=True)
    parser.add_argument('--commit', required=True)
    parser.add_argument('--tag', required=True)
    parser.add_argument('--output-tar', type=Path, required=True)
    args = parser.parse_args()

    repo_root = args.repo_root.resolve()
    stage = args.stage_dir.resolve()

    source_manifest = build_source_manifest(repo_root)
    (stage / 'mcu-source-manifest.json').write_text(
        json.dumps(source_manifest, indent=2, sort_keys=True) + '\n'
    )

    boot_bin = stage / 'boot/h743-boot.bin'
    if not boot_bin.is_file():
        raise SystemExit('missing boot/h743-boot.bin in stage directory')

    profiles_out = {}
    profiles_dir = stage / 'profiles'
    for pdir in sorted(p for p in profiles_dir.iterdir() if p.is_dir()):
        veh = pdir.name
        prof_json = pdir / 'profile.json'
        slots_out = {}
        for slot, slug in (('A', 'app-a'), ('B', 'app-b')):
            img_path = pdir / f'h743-{slug}.bin'
            man_path = pdir / f'h743-{slug}.manifest.json'
            elf_path = pdir / f'h743-{slug}.elf'
            man = json.loads(man_path.read_text())
            if man.get('sha256') != sha256_file(img_path):
                raise SystemExit(f'{veh} slot {slot} manifest SHA256 mismatch')
            slots_out[slot] = {
                'image': img_path.relative_to(stage).as_posix(),
                'manifest': man_path.relative_to(stage).as_posix(),
                'elf': elf_path.relative_to(stage).as_posix(),
                'length': img_path.stat().st_size,
                'sha256': man['sha256'],
                'crc32c': man['crc32c'],
            }
        fac_bin = pdir / 'factory-boot-app-a.bin'
        profiles_out[veh] = {
            'profile': prof_json.relative_to(stage).as_posix(),
            'profile_sha256': sha256_file(prof_json),
            'wheel_geometry_receipt': (pdir / 'wheel_geometry_receipt.json').relative_to(stage).as_posix(),
            'elf_audit': (pdir / 'elf-audit.json').relative_to(stage).as_posix(),
            'startup_audit': (pdir / 'startup-audit.json').relative_to(stage).as_posix(),
            'slots': slots_out,
            'factory_layout': {
                'bin': fac_bin.relative_to(stage).as_posix(),
                'hex': (pdir / 'factory-boot-app-a.hex').relative_to(stage).as_posix(),
                'summary': (pdir / 'factory-boot-app-a.json').relative_to(stage).as_posix(),
                'sha256': sha256_file(fac_bin),
            },
        }

    if not profiles_out:
        raise SystemExit('no vehicle profiles packaged in stage directory')

    release_manifest = {
        'schema': 'h743-firmware-release-v1',
        'version': args.version,
        'commit': args.commit,
        'release_tag': args.tag,
        'bootloader': {
            'image': 'boot/h743-boot.bin',
            'elf': 'boot/h743-boot.elf',
            'elf_audit': 'boot/elf-audit.json',
            'startup_audit': 'boot/startup-audit.json',
            'length': boot_bin.stat().st_size,
            'sha256': sha256_file(boot_bin),
        },
        'profiles': profiles_out,
        'mcu_source_manifest': 'mcu-source-manifest.json',
    }
    (stage / 'release-manifest.json').write_text(
        json.dumps(release_manifest, indent=2, sort_keys=True) + '\n'
    )

    args.output_tar.parent.mkdir(parents=True, exist_ok=True)
    with tarfile.open(args.output_tar, 'w:gz') as tf:
        for item in sorted(stage.rglob('*')):
            if item.is_file():
                arcname = item.relative_to(stage).as_posix()
                info = tf.gettarinfo(str(item), arcname=arcname)
                info.uid = info.gid = 0
                info.uname = info.gname = 'root'
                with item.open('rb') as fp:
                    tf.addfile(info, fp)
    print(json.dumps({
        'release_tag': args.tag,
        'archive': str(args.output_tar),
        'archive_sha256': sha256_file(args.output_tar),
        'profiles': sorted(profiles_out),
    }, indent=2))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
