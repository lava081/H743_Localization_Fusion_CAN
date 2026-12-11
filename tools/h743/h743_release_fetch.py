#!/usr/bin/env python3
"""Fetch, verify, retain, and preflight H743 GitHub Release ELF firmware assets.

Pure Python 3 standard library client for consuming `lava081/H743_Localization_Fusion_CAN`
GitHub Releases (`h743-boot.elf` and `h743-app-a.elf`) without local Rust/ARM build tools
or `gh` CLI. Retains verified copies under `build/releases/<tag>/` by default.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import re
import subprocess
import sys
import tempfile
import urllib.error
import urllib.parse
import urllib.request

SCRIPT_DIR = Path(__file__).resolve().parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

from h743_boot_cli import BootError, CHUNK, load_image
from h743_flash_factory import BASE as BOOT_BASE, CHIP, SIZE as BOOT_SIZE, load_bootloader

REPO_ROOT = Path(__file__).resolve().parents[2]
DEFAULT_REPO = 'lava081/H743_Localization_Fusion_CAN'
REQUIRED_ASSETS = ('h743-boot.elf', 'h743-app-a.elf')
DEFAULT_RELEASES_ROOT = REPO_ROOT / 'build' / 'releases'
SHA256_RE = re.compile(r'^[0-9a-f]{64}$')
REPO_RE = re.compile(r'^[A-Za-z0-9_.-]+/[A-Za-z0-9_.-]+$')


def _validate_tag_name(tag: str) -> str:
    if (not tag or tag in ('.', '..') or '/' in tag or '\\' in tag or
            '..' in tag or any(ord(ch) < 32 for ch in tag)):
        raise BootError(f'unsafe release tag name: {tag!r}')
    return tag


def _resolve_git_tag(repo_root: Path) -> str | None:
    try:
        proc = subprocess.run(
            ['git', '-C', str(repo_root), 'describe', '--tags', '--abbrev=0', 'HEAD'],
            check=False,
            capture_output=True,
            text=True,
        )
    except OSError:
        return None
    if proc.returncode != 0:
        return None
    tag = proc.stdout.strip()
    return tag or None


def _file_sha256(path: Path) -> tuple[str, int]:
    digest = hashlib.sha256()
    total = 0
    with path.open('rb') as stream:
        while True:
            block = stream.read(65536)
            if not block:
                break
            digest.update(block)
            total += len(block)
    return digest.hexdigest(), total


def _github_headers(accept: str) -> dict[str, str]:
    headers = {
        'Accept': accept,
        'User-Agent': 'h743-release-fetch',
    }
    token = os.environ.get('GITHUB_TOKEN') or os.environ.get('GH_TOKEN')
    if token:
        headers['Authorization'] = f'Bearer {token}'
    return headers


def _fetch_release_metadata(repo: str, tag: str, timeout: float) -> dict:
    if tag == 'latest':
        url = f'https://api.github.com/repos/{repo}/releases/latest'
    else:
        quoted = urllib.parse.quote(tag, safe='')
        url = f'https://api.github.com/repos/{repo}/releases/tags/{quoted}'
    request = urllib.request.Request(url, headers=_github_headers('application/vnd.github+json'))
    try:
        with urllib.request.urlopen(request, timeout=timeout) as response:
            payload = json.loads(response.read().decode('utf-8'))
    except urllib.error.HTTPError as exc:
        raise BootError(f'GitHub API returned HTTP {exc.code} for {repo} release {tag}') from exc
    except (urllib.error.URLError, TimeoutError, OSError, UnicodeDecodeError, json.JSONDecodeError) as exc:
        raise BootError(f'failed to query GitHub release {tag}: {exc}') from exc
    if not isinstance(payload, dict) or not isinstance(payload.get('tag_name'), str):
        raise BootError('unexpected GitHub release metadata payload')
    return payload


def _parse_sha256_text(text: str) -> dict[str, str]:
    parsed: dict[str, str] = {}
    for raw_line in text.splitlines():
        line = raw_line.strip()
        if not line:
            continue
        match = re.match(r'^([0-9a-fA-F]{64})\s+\*?(\S+)$', line)
        if not match:
            continue
        digest = match.group(1).lower()
        name = Path(match.group(2)).name
        if name in parsed and parsed[name] != digest:
            raise BootError(f'conflicting SHA-256 entries for {name}')
        parsed[name] = digest
    return parsed


def _extract_release_assets(release: dict) -> tuple[str, dict[str, dict]]:
    resolved_tag = _validate_tag_name(release['tag_name'])
    body_hashes = _parse_sha256_text(release.get('body') or '')
    raw_assets = release.get('assets')
    if not isinstance(raw_assets, list):
        raise BootError(f'release {resolved_tag} contains no asset list')
    by_name = {
        asset.get('name'): asset
        for asset in raw_assets
        if isinstance(asset, dict) and isinstance(asset.get('name'), str)
    }
    selected: dict[str, dict] = {}
    for name in REQUIRED_ASSETS:
        asset = by_name.get(name)
        if asset is None:
            raise BootError(f'release {resolved_tag} is missing required asset {name}')
        url = asset.get('browser_download_url')
        if not isinstance(url, str) or not url.startswith('https://'):
            raise BootError(f'release {resolved_tag} asset {name} has invalid download URL')
        raw_digest = asset.get('digest')
        if not isinstance(raw_digest, str) or not raw_digest.startswith('sha256:'):
            raise BootError(f'release {resolved_tag} asset {name} is missing sha256 API digest')
        api_sha = raw_digest[len('sha256:'):].lower()
        if not SHA256_RE.match(api_sha):
            raise BootError(f'release {resolved_tag} asset {name} has malformed API sha256 digest')
        body_sha = body_hashes.get(name)
        if body_sha is None:
            raise BootError(f'release {resolved_tag} notes are missing SHA-256 for {name}')
        if body_sha != api_sha:
            raise BootError(f'release {resolved_tag} SHA-256 mismatch between API digest and notes for {name}')
        size = asset.get('size')
        if size is not None and (type(size) is not int or size <= 0):
            raise BootError(f'release {resolved_tag} asset {name} has invalid size {size!r}')
        selected[name] = {
            'name': name,
            'url': url,
            'sha256': api_sha,
            'size': size,
        }
    return resolved_tag, selected


def _atomic_write_text(path: Path, content: str) -> None:
    fd, tmp_name = tempfile.mkstemp(prefix=f'.{path.name}.', suffix='.tmp', dir=str(path.parent))
    tmp_path = Path(tmp_name)
    try:
        with os.fdopen(fd, 'w', encoding='utf-8') as stream:
            stream.write(content)
        os.chmod(tmp_path, 0o644)
        os.replace(tmp_path, path)
    finally:
        if tmp_path.exists():
            tmp_path.unlink()


def _download_asset(asset: dict, dest: Path, timeout: float) -> tuple[int, str]:
    request = urllib.request.Request(
        asset['url'],
        headers=_github_headers('application/octet-stream'),
    )
    fd, tmp_name = tempfile.mkstemp(prefix=f'.{dest.name}.', suffix='.tmp', dir=str(dest.parent))
    tmp_path = Path(tmp_name)
    digest = hashlib.sha256()
    total = 0
    try:
        with os.fdopen(fd, 'wb') as out_stream:
            try:
                with urllib.request.urlopen(request, timeout=timeout) as response:
                    while True:
                        block = response.read(65536)
                        if not block:
                            break
                        out_stream.write(block)
                        digest.update(block)
                        total += len(block)
            except urllib.error.HTTPError as exc:
                raise BootError(f'failed to download {asset["name"]}: HTTP {exc.code}') from exc
            except (urllib.error.URLError, TimeoutError, OSError) as exc:
                raise BootError(f'failed to download {asset["name"]}: {exc}') from exc
        actual_sha = digest.hexdigest()
        if asset['size'] is not None and total != asset['size']:
            raise BootError(
                f'{asset["name"]} size mismatch: expected {asset["size"]} bytes, got {total}'
            )
        if actual_sha != asset['sha256']:
            raise BootError(
                f'{asset["name"]} SHA-256 mismatch: expected {asset["sha256"]}, got {actual_sha}'
            )
        os.chmod(tmp_path, 0o644)
        os.replace(tmp_path, dest)
        return total, actual_sha
    finally:
        if tmp_path.exists():
            tmp_path.unlink()


def _verify_existing_sums(out_dir: Path) -> dict[str, str]:
    sums_path = out_dir / 'SHA256SUMS.txt'
    if not sums_path.is_file():
        raise BootError(f'missing checksum manifest: {sums_path}')
    parsed = _parse_sha256_text(sums_path.read_text(encoding='utf-8'))
    expected: dict[str, str] = {}
    for name in REQUIRED_ASSETS:
        digest = parsed.get(name)
        if not digest or not SHA256_RE.match(digest):
            raise BootError(f'{sums_path} is missing a valid SHA-256 for {name}')
        asset_path = out_dir / name
        if not asset_path.is_file():
            raise BootError(f'missing retained release asset: {asset_path}')
        actual_sha, _ = _file_sha256(asset_path)
        if actual_sha != digest:
            raise BootError(f'{asset_path} SHA-256 mismatch against {sums_path}')
        expected[name] = digest
    return expected


def _preflight_assets(out_dir: Path, expected: dict[str, str], downloaded: dict[str, bool]) -> dict[str, dict]:
    boot_path = out_dir / 'h743-boot.elf'
    app_a_path = out_dir / 'h743-app-a.elf'

    boot_info = load_bootloader(boot_path, expected['h743-boot.elf'])
    app_a_image = load_image(app_a_path, 'A', expected['h743-app-a.elf'])

    boot_preflight = {
        'schema': 'h743-bootloader-preflight-v2',
        'chip': CHIP,
        'origin': BOOT_BASE,
        'sector_capacity': BOOT_SIZE,
        'format': 'elf32-littlearm' if boot_info['is_elf'] else 'raw-bin',
        'file_sha256': boot_info['file_sha256'],
        'flash_sha256': boot_info['flash_sha256'],
        'flash_bytes': boot_info['flash_bytes'],
        'initial_msp': boot_info['initial_msp'],
        'reset_vector': boot_info['reset_vector'],
        'chip_erase': False,
        'hardware_written': False,
    }
    app_a_preflight = {
        **app_a_image.manifest(),
        'device_opened': False,
        'data_frames': math.ceil(len(app_a_image.data) / CHUNK),
        'erase_scope': 'APP_A_only',
        'bootloader_modified': False,
        'other_application_modified': False,
    }
    return {
        'h743-boot.elf': {
            'path': str(boot_path),
            'bytes': boot_path.stat().st_size,
            'sha256': expected['h743-boot.elf'],
            'downloaded': downloaded['h743-boot.elf'],
            'preflight': boot_preflight,
        },
        'h743-app-a.elf': {
            'path': str(app_a_path),
            'bytes': app_a_path.stat().st_size,
            'sha256': expected['h743-app-a.elf'],
            'downloaded': downloaded['h743-app-a.elf'],
            'preflight': app_a_preflight,
        },
    }


def parser() -> argparse.ArgumentParser:
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument(
        '--tag',
        help='Release tag (e.g. 1.0.0-aa151c3) or "latest"; defaults to current submodule HEAD tag',
    )
    cli.add_argument(
        '--repo',
        default=DEFAULT_REPO,
        help=f'GitHub owner/repo (default: {DEFAULT_REPO})',
    )
    cli.add_argument(
        '--output-dir',
        type=Path,
        help='Override retained release directory (default: build/releases/<resolved-tag>)',
    )
    cli.add_argument(
        '--force',
        action='store_true',
        help='Re-download assets even if local copies already match expected SHA-256',
    )
    cli.add_argument(
        '--check-only',
        action='store_true',
        help='Offline-verify retained SHA256SUMS.txt and ELF preflight without network access',
    )
    cli.add_argument(
        '--timeout',
        type=float,
        default=30.0,
        help='HTTP request/download timeout in seconds (default: 30.0)',
    )
    return cli


def main(argv: list[str] | None = None) -> int:
    args = parser().parse_args(argv)
    try:
        if not REPO_RE.match(args.repo):
            raise BootError(f'invalid GitHub repository {args.repo!r}')
        if not math.isfinite(args.timeout) or not 0 < args.timeout <= 300:
            raise BootError('--timeout must be finite and in (0, 300] seconds')

        requested_tag = args.tag
        if requested_tag is None:
            requested_tag = _resolve_git_tag(REPO_ROOT)
            if requested_tag is None:
                if args.check_only:
                    raise BootError('cannot infer release tag from git HEAD; pass --tag explicitly')
                requested_tag = 'latest'

        if args.check_only:
            if requested_tag == 'latest':
                raise BootError('--check-only cannot be combined with --tag latest')
            if args.force:
                raise BootError('--check-only cannot be combined with --force')
            resolved_tag = _validate_tag_name(requested_tag)
            out_dir = (args.output_dir or (DEFAULT_RELEASES_ROOT / resolved_tag)).resolve()
            expected = _verify_existing_sums(out_dir)
            downloaded = {name: False for name in REQUIRED_ASSETS}
            assets = _preflight_assets(out_dir, expected, downloaded)
            result = {
                'schema': 'h743-release-bundle-v1',
                'repo': args.repo,
                'tag': resolved_tag,
                'release_dir': str(out_dir),
                'sha256sums': str(out_dir / 'SHA256SUMS.txt'),
                'mode': 'check-only',
                'assets': assets,
            }
            print(json.dumps(result, indent=2, sort_keys=True))
            return 0

        if requested_tag != 'latest':
            _validate_tag_name(requested_tag)

        release = _fetch_release_metadata(args.repo, requested_tag, args.timeout)
        resolved_tag, release_assets = _extract_release_assets(release)
        out_dir = (args.output_dir or (DEFAULT_RELEASES_ROOT / resolved_tag)).resolve()
        out_dir.mkdir(parents=True, exist_ok=True)

        downloaded: dict[str, bool] = {}
        expected: dict[str, str] = {}
        for name in REQUIRED_ASSETS:
            asset = release_assets[name]
            dest = out_dir / name
            if dest.exists() and not dest.is_file():
                raise BootError(f'destination exists and is not a regular file: {dest}')
            reused = False
            if dest.is_file() and not args.force:
                local_sha, local_size = _file_sha256(dest)
                size_matches = asset['size'] is None or local_size == asset['size']
                if local_sha == asset['sha256'] and size_matches:
                    reused = True
            if reused:
                downloaded[name] = False
            else:
                _download_asset(asset, dest, args.timeout)
                downloaded[name] = True
            expected[name] = asset['sha256']

        sums_content = ''.join(f'{expected[name]}  {name}\n' for name in REQUIRED_ASSETS)
        sums_path = out_dir / 'SHA256SUMS.txt'
        _atomic_write_text(sums_path, sums_content)

        assets = _preflight_assets(out_dir, expected, downloaded)
        result = {
            'schema': 'h743-release-bundle-v1',
            'repo': args.repo,
            'tag': resolved_tag,
            'release_dir': str(out_dir),
            'sha256sums': str(sums_path),
            'mode': 'fetch',
            'assets': assets,
        }
        print(json.dumps(result, indent=2, sort_keys=True))
        return 0
    except (BootError, OSError, ValueError) as exc:
        print(f'h743_release_fetch: {exc}', file=sys.stderr)
        return 1


if __name__ == '__main__':
    raise SystemExit(main())
