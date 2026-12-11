#!/usr/bin/env python3
"""Initial H743 Bootloader-only installation via ST-Link/probe-rs.

OFFLINE unless --execute. Only the first 128KiB sector at 0x08000000 is
replaced; APP_A/B and their commit metadata are outside the permitted range.
No full-chip erase, old Flash backup, automatic rollback, retry or option write.
"""
import argparse
import hashlib
import importlib.util
import json
from pathlib import Path
import signal
import struct
import time

BASE, SIZE = 0x08000000, 0x20000
BACKEND_SHA = '385b2bccb973cd9a6aaf389a4f6ddfc937496beae3446197ad68fed3fb96b1fd'
SCOPE = {'base': BASE, 'bytes': SIZE, 'purpose': 'bootloader_only_initial_installation', 'erase_authorized': True}
POLICY = {'prewrite_flash_backup': False, 'automatic_rollback': False,
          'failure_action': 'root_owned_halt_or_unknown'}


def sha(blob):
    return hashlib.sha256(blob).hexdigest()


def reviewed_backend():
    path = Path(__file__).with_name('h743_flash_backend.py')
    if sha(path.read_bytes()) != BACKEND_SHA:
        raise ValueError('reviewed physical backend changed')
    spec = importlib.util.spec_from_file_location('h743_factory_reviewed_backend', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


B = reviewed_backend()


def guard_valid(value, now):
    if value.get('schema') != 'h743-bootloader-maintenance-guard-v1':
        raise B.Reject('bootloader-specific fresh maintenance guard required')
    for key in ('root_reviewed', 'localization_interruption_authorized',
                'single_can_sender_verified', 'h743_serial_reader_stopped'):
        if value.get(key) is not True:
            raise B.Reject('bootloader maintenance gate is not qualified: ' + key)
    count = value.get('can_sender_count')
    if type(count) is not int or count not in (0, 1):
        raise B.Reject('at most one verified CAN sender required')
    begin, end = value.get('observed_at_unix'), value.get('expires_at_unix')
    if (type(begin) not in (int, float) or type(end) not in (int, float) or
            not begin <= now <= end or not 0 < end - begin <= 300):
        raise B.Reject('bootloader maintenance guard expired or exceeds 300s')


def validate_boot(boot):
    if not 8 <= len(boot) <= SIZE:
        raise B.Reject('Bootloader image must fit its 128KiB partition')
    stack, entry = struct.unpack_from('<II', boot)
    if (stack & 7 or not 0x24000000 < stack <= 0x24080000 or not entry & 1 or
            not BASE + 8 <= (entry & ~1) < BASE + len(boot)):
        raise B.Reject('Bootloader vector/origin differs from 0x08000000')
    return boot.ljust(SIZE, b'\xff')


def manifest_files(source):
    rows = source.get('files')
    if isinstance(rows, dict):
        return {k: (v.get('sha256') if isinstance(v, dict) else v) for k, v in rows.items()}
    rows = source.get('source_files')
    if isinstance(rows, list):
        return {row['path']: row['sha256'] for row in rows}
    raise B.Reject('source manifest has no file inventory')


SOURCE_SUFFIXES = ('.rs', '.toml', '.lock', '.x', '.py', '.sh')


def validate_sources(source, repository):
    root = Path(repository)
    if not root.is_absolute() or root.resolve() != root:
        raise B.Reject('canonical repository root required')
    files = manifest_files(source)
    if (root / 'rust/Cargo.toml').is_file():
        prefix = ''
    elif (root / 'H743_Localization_Fusion_CAN/rust/Cargo.toml').is_file():
        prefix = 'H743_Localization_Fusion_CAN/'
    else:
        raise B.Reject('repository root lacks H743 rust workspace')
    required = {prefix + name for name in (
        'rust/Cargo.toml', 'rust/Cargo.lock', 'rust/rust-toolchain.toml', 'rust/.cargo/config.toml',
        'rust/build.rs', 'rust/cargo.sh', 'rust/linker/boot.x', 'rust/boot/build.rs',
        'rust/boot/src/main.rs', 'rust/boot/src/lib.rs', 'rust/platform/src/board.rs',
        'rust/platform/src/boot.rs', 'rust/contract/src/lib.rs')}
    for path in (root / (prefix + 'rust')).rglob('*'):
        if (path.is_file() and path.suffix.lower() in SOURCE_SUFFIXES and
                not {'target', 'examples', 'tests'} & set(path.relative_to(root / prefix.rstrip('/')) if prefix else root.parts)):
            required.add(str(path.relative_to(root)))
    if not required <= set(files):
        raise B.Reject('MCU source inventory lacks production build inputs: ' + str(sorted(required - set(files))[:4]))
    checked = 0
    for name, digest in files.items():
        relative = Path(name)
        if relative.is_absolute() or '..' in relative.parts:
            raise B.Reject('source inventory escapes repository')
        if not name.startswith(prefix) or relative.suffix.lower() not in SOURCE_SUFFIXES:
            continue
        if sha(B.read(root / relative)) != digest:
            raise B.Reject('production source changed: ' + name)
        checked += 1
    return checked


def load(path, digest, execute=False):
    raw = B.read(path)
    if not B.HEX.fullmatch(digest or '') or sha(raw) != digest:
        raise B.Reject('trusted reviewed Bootloader contract SHA required')
    c = json.loads(raw)
    if (c.get('schema') != 'h743-bootloader-publication-v1' or c.get('user_flash_scope') != SCOPE or
            c.get('execution_policy') != POLICY):
        raise B.Reject('explicit Bootloader-only scope/no-backup policy required')
    if execute and c.get('template_not_executable') is not False:
        raise B.Reject('finalized attempt-specific Bootloader contract required')
    if c.get('publisher_sha256') != sha(Path(__file__).read_bytes()):
        raise B.Reject('reviewed Bootloader publisher changed')
    boot = B.bound(c['bootloader_bin'])
    image = validate_boot(boot)
    elf = B.bound(c['bootloader_elf'])
    audit = json.loads(B.bound(c['elf_audit']))
    report = audit.get('images', {}).get('boot', {})
    if (audit.get('schema') != 'h743-rust-elf-platform-audit-v1' or
            report.get('elf_sha256') != sha(elf) or report.get('slot_link_capacity') != SIZE or
            report.get('flash_image_bytes') != len(boot)):
        raise B.Reject('audited release ELF/Bootloader image binding differs')
    source = json.loads(B.bound(c['mcu_source_manifest']))
    source_checked = validate_sources(source, c['repository_root'])
    identity = json.loads(B.bound(c['identity']))
    options = B.validate_identity(identity)
    boot_options = {int(k, 0): int(v, 0) for k, v in identity.get('boot_registers', {}).items()}
    if set(boot_options) != {0x52002040} or boot_options[0x52002040] & 0xffff != 0x0800:
        raise B.Reject('BOOTADD0 must already select the Bootloader origin; options are never written')
    if c.get('temporary_debug_watchdog_freeze') != B.WATCHDOG_AUTH:
        raise B.Reject('bound halt-only watchdog-freeze policy required')
    helper_image = B.validate_helper(c.get('probe_rs'))
    metadata = c['probe_rs']['metadata']
    review = json.loads(B.bound(c['boot_sector_review']))
    if (review.get('schema') != 'h743-probe-rs-boot-sector-review-v1' or review.get('passed') is not True or
            review.get('algorithm_sha256') != metadata['algorithm_sha256'] or
            review.get('helper_sha256') != c['probe_rs']['executable']['sha256'] or
            review.get('erase_sector_calls') != 1 or review.get('erase_chip_calls') != 0 or
            review.get('user_flash_range') != {'base': BASE, 'bytes': SIZE} or
            review.get('skip_erase_on_program') is not True or
            review.get('options_or_otp_or_system_rom_written') is not False):
        raise B.Reject('reviewed probe-rs Boot-sector-only/skip-erase closure required')
    guard = json.loads(B.bound(c['fresh_guard'])) if execute else None
    if execute:
        guard_valid(guard, time.time())
    return {'contract': c, 'contract_sha256': digest, 'image': image,
            'identity': identity, 'options': options, 'boot_options': boot_options,
            'guard': guard, 'source_files_checked': source_checked, 'helper_image': helper_image}


def publish(plan, backend, output, clock=time.time):
    output = Path(output)
    output.mkdir(mode=0o700, exist_ok=False)
    result = {'schema': 'h743-bootloader-result-v1', 'backend': 'probe-rs',
              'contract_sha256': plan['contract_sha256'], 'boot_sector_sha256': sha(plan['image']),
              'scope': SCOPE, 'flash_verified': False, 'boot_protocol_verified': False,
              'dirty': False, 'erase_sector_calls': 0, 'erase_chip_calls': 0,
              'execution_policy': POLICY, 'manual_halted_confirmed': False, 'events': []}
    original, mutation = None, False

    def record(event):
        result['events'].append(event)
        B.persist(output, 'result.json', result)

    def qualify():
        live = backend.identity()
        for key in ('probe_uid', 'mcu_uid', 'device_id', 'flash_size_kib', 'rdp', 'swap_bank'):
            if live[key] != plan['identity'][key]:
                raise B.Reject('actual target differs: ' + key)
        if backend.options() != plan['options'] or backend.boot_options() != plan['boot_options']:
            raise B.Reject('actual protection/boot options differ')
        backend.geometry()

    def freeze():
        backend.set_watchdog_debug_freeze(True)
        if not backend.watchdog_debug_freeze_value() & (1 << 18):
            raise B.Reject('halt-freeze readback failed')

    def restore():
        qualify()
        if mutation and not backend.running():
            raise B.Reject('postwrite restore requires verified RUNNING')
        backend.set_watchdog_debug_freeze(bool(original & (1 << 18)))
        actual = backend.watchdog_debug_freeze_value()
        if bool(actual & (1 << 18)) != bool(original & (1 << 18)):
            raise B.Reject('halt-freeze restore differs')
        result['watchdog_debug_freeze_after'] = hex(actual)

    record('BOOTLOADER_INPUTS_QUALIFIED_NO_DEVICE_WRITE')
    try:
        guard_valid(plan['guard'], clock())
        backend.check_cancellation()
        qualify()
        original = backend.watchdog_debug_freeze_value()
        result['watchdog_debug_freeze_before'] = hex(original)
        guard_valid(plan['guard'], clock())
        backend.check_cancellation()
        freeze()
        guard_valid(plan['guard'], clock())
        qualify()
        backend.mark_mutation_started()
        mutation, result['dirty'] = True, True
        B.persist(output, 'TARGET_DIRTY', (plan['contract_sha256'] + '\n').encode())
        record('DIRTY_BEFORE_BOOT_SECTOR_ERASE')
        try:
            backend.erase_boot_once()
        finally:
            result['erase_sector_calls'] = backend.erase_sector_calls
        if result['erase_sector_calls'] != 1:
            raise B.Reject('exactly one Boot-sector erase required')
        record('ONE_128KIB_BOOT_SECTOR_ERASE_COMPLETE')
        backend.program_image(plan['image'])
        record('BOOTLOADER_WRITE_COMPLETE_APP_REGIONS_OUTSIDE_SCOPE')
        backend.reset_and_run()
        restore()
        actual = backend.read_flash()
        if actual != plan['image'] or not backend.running():
            raise B.Reject('running postreset Boot-sector readback mismatch')
        qualify()
        result.update(flash_verified=True, dirty=False, postreset_verified_at_unix=clock())
        record('BOOTLOADER_128KIB_VERIFIED_BOOT_SERIAL_INFO_PENDING')
    except BaseException as error:
        result['failure'] = type(error).__name__ + ': ' + str(error)
        result['failed_algorithm_phase'] = backend.algorithm_phase
        result['flash_change_possible'] = backend.flash_change_possible
        result['algorithm_diagnostics_before_recovery'] = list(backend.algorithm_diagnostics)
        if not mutation:
            if original is not None:
                try:
                    restore()
                except BaseException as failure:
                    result['debug_freeze_restore_pending'] = str(failure)
            record('REJECTED_BEFORE_FLASH_MUTATION')
            raise
        result.update(dirty=True, flash_verified=False, manual_recovery_owner='root')
        try:
            qualify()
            freeze()
            backend.halt_confirmed()
            freeze()
            result.update(manual_halted_confirmed=True, halt_freeze_retained_for_manual_recovery=True)
        except BaseException as failure:
            result['manual_state_unknown'] = type(failure).__name__ + ': ' + str(failure)
        record('FAILED_NO_AUTOMATIC_ERASE_WRITE_RESET_OR_ROLLBACK')
    return result


def hardware(plan, output):
    c = plan['contract']
    cancelled, previous = {'requested': False}, {}
    backend = B.Backend(plan['helper_image'], c['probe_rs']['metadata'],
                        plan['identity']['probe_uid'], output, lambda: cancelled['requested'],
                        lambda: guard_valid(plan['guard'], time.time()))
    try:
        for sig in (signal.SIGINT, signal.SIGTERM):
            previous[sig] = signal.signal(sig, lambda signum, frame: cancelled.update(requested=True))
        return publish(plan, backend, output)
    finally:
        try:
            backend.close()
        finally:
            for sig, handler in previous.items():
                signal.signal(sig, handler)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--contract', type=Path, required=True)
    parser.add_argument('--contract-sha256', required=True)
    parser.add_argument('--execute', action='store_true')
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    plan = load(args.contract, args.contract_sha256, args.execute)
    if not args.execute:
        print(json.dumps({'offline_validated': True, 'hardware_access': False, 'backend': 'probe-rs',
                          'scope': SCOPE, 'boot_sector_sha256': sha(plan['image']),
                          'source_files_checked': plan['source_files_checked']}))
        return 0
    if args.output is None or not args.output.is_absolute() or args.output.exists():
        raise B.Reject('new absolute execution journal directory required')
    result = hardware(plan, args.output)
    print(json.dumps(result, indent=2))
    return 0 if result['flash_verified'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
