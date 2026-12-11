#!/usr/bin/env python3
"""Materialize the pinned USART-fixed HAL from Cargo's verified local cache."""
import fcntl
import hashlib
import io
import json
import os
from pathlib import Path, PurePosixPath
import tarfile
import tempfile
import urllib.request


CRATE = 'embassy-stm32-0.6.0'
UPSTREAM_SHA256 = '486c0622deb5a519fc4d2cb8e3ef324f7568fcdfff201ff8fcab46557d663ceb'
USART_BEFORE = '7f5dd1ea67567f321380cd89dadcceee9434759fa0655501b720c1ba8785bcce'
USART_AFTER = '18f9c04967a0f41ac317ed20d55321a44b957c286810175941e57e6a269eb357'
HELPER_SHA256 = '9216ea795d585adb24205f7c14582b72c2c25d18a39feac0f68d6ee4742f8a9d'
LICENSE_SHA256 = '83d04e56c5beb631d65d6bd7b78c9350083084acc19753a3e6e1b68806a607f5'
PATCH_BEFORE = b'    r.icr().write(|w| *w = regs::Icr(sr.0));'
PATCH_AFTER = b'''    // RX owns only PE/FE/NE/ORE/IDLE. Copying the full ISR to ICR also clears
    // TC and can strand a simultaneous TX flush until its software timeout.
    r.icr().write(|w| *w = regs::Icr(rx_status_flags::rx_clear_mask(sr.0)));'''


def sha256(data):
    return hashlib.sha256(data).hexdigest()


def checked(data, expected, label):
    if sha256(data) != expected:
        raise ValueError(f'{label} SHA256 differs from the pinned input')
    return data


def fetch_pinned_archive(cache_dir):
    cached = cache_dir / f'{CRATE}.crate'
    if cached.is_file():
        data = cached.read_bytes()
        if sha256(data) == UPSTREAM_SHA256:
            return data
        cached.unlink()
    if os.environ.get('H743_OFFLINE') == '1':
        return None
    url = f'https://static.crates.io/crates/embassy-stm32/{CRATE}.crate'
    req = urllib.request.Request(url, headers={'User-Agent': 'h743-prepare-embassy/1.0'})
    with urllib.request.urlopen(req, timeout=30) as resp:
        data = resp.read()
    if sha256(data) != UPSTREAM_SHA256:
        raise ValueError(f'downloaded {CRATE} SHA256 differs from pinned upstream archive')
    cache_dir.mkdir(parents=True, exist_ok=True)
    cached.write_bytes(data)
    return data


def source_files(cargo_home, cache_dir):
    archives = sorted((cargo_home / 'registry/cache').glob(f'*/{CRATE}.crate'))
    archive = next((data for path in archives if sha256(data := path.read_bytes()) == UPSTREAM_SHA256), None)
    if archive is None:
        archive = fetch_pinned_archive(cache_dir)
    if archive is None:
        raise ValueError(f'{CRATE} is absent from Cargo cache and offline mode prevented download')
    files = {}
    with tarfile.open(fileobj=io.BytesIO(archive), mode='r:gz') as package:
        for member in package:
            relative = PurePosixPath(member.name).relative_to(CRATE)
            if '..' in relative.parts or relative.is_absolute():
                raise ValueError('invalid crate member path')
            if member.isdir():
                continue
            if not member.isfile() or str(relative) in files:
                raise ValueError('unexpected crate member type or duplicate path')
            files[str(relative)] = package.extractfile(member).read()
    usart = checked(files['src/usart/mod.rs'], USART_BEFORE, 'upstream USART')
    if usart.count(PATCH_BEFORE) != 1:
        raise ValueError('USART patch anchor is not unique')
    files['src/usart/mod.rs'] = checked(usart.replace(PATCH_BEFORE, PATCH_AFTER) +
        b'\n#[cfg(any(usart_v3, usart_v4))]\nmod rx_status_flags;\n', USART_AFTER, 'patched USART')
    files['src/usart/rx_status_flags.rs'] = checked(
        Path(__file__).with_name('rx_status_flags.rs').read_bytes(), HELPER_SHA256, 'USART RX helper')
    files['LICENSE-MIT'] = checked(Path(__file__).resolve().parents[1].joinpath(
        'licenses/Embassy-MIT.txt').read_bytes().replace(b'\r\n', b'\n'), LICENSE_SHA256, 'Embassy MIT notice')
    inventory = {name: sha256(data) for name, data in sorted(files.items())}
    receipt = {'crate': CRATE, 'upstream_sha256': UPSTREAM_SHA256,
               'materializer_sha256': sha256(Path(__file__).read_bytes()),
               'helper_sha256': HELPER_SHA256,
               'source_tree_sha256': sha256(json.dumps(inventory, sort_keys=True).encode())}
    files['h743-origin.json'] = (json.dumps(receipt, sort_keys=True, indent=2) + '\n').encode()
    return files


def verify(directory, expected):
    paths = list(directory.rglob('*'))
    if any(path.is_symlink() for path in paths):
        raise ValueError(f'{directory} contains a symbolic link')
    actual = {str(path.relative_to(directory)): sha256(path.read_bytes())
              for path in paths if path.is_file()}
    if actual != {name: sha256(data) for name, data in expected.items()}:
        raise ValueError(f'{directory} differs from the pinned patched dependency; '
                         'stop builds using it before removing and rematerializing it')


def main():
    repository = Path(__file__).resolve().parents[2]
    parent = repository / 'build/deps'
    parent.mkdir(parents=True, exist_ok=True)
    destination = parent / CRATE
    cargo_home = Path(os.environ.get('CARGO_HOME', Path.home() / '.cargo'))
    with (parent / '.embassy-stm32.lock').open('a') as lease:
        fcntl.flock(lease, fcntl.LOCK_EX)
        files = source_files(cargo_home, parent / 'cache')
        if destination.exists():
            if destination.is_symlink():
                raise ValueError('patched dependency must be a real directory')
            verify(destination, files)
            return
        with tempfile.TemporaryDirectory(prefix='.embassy-stm32-', dir=parent) as temporary:
            prepared = Path(temporary) / CRATE
            for name, data in files.items():
                path = prepared / name
                path.parent.mkdir(parents=True, exist_ok=True)
                path.write_bytes(data)
            verify(prepared, files)
            prepared.rename(destination)


if __name__ == '__main__':
    try:
        main()
    except (OSError, ValueError, tarfile.TarError) as error:
        raise SystemExit(f'Embassy dependency preparation failed: {error}') from error
