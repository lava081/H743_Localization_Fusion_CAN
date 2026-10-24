"""Reviewed actual publisher, NOT executed by this preparation task.

Default is offline validation, with NO pyOCD import/probe enumeration. Only
--execute --contract-sha256 <trusted root-reviewed hash> enters hardware code.
Canonical contract: protocol/h743/v3/h743.proto. No serial/CAN/service actions. Actual publication temporarily RMWs only
DBGMCU_APB4FZ1 bit18 for watchdog freeze while debugger-halted; it restores
the original bit only after verified reset/RUNNING, never on dirty failure.
Flash success is NOT running-build/paired-collection acceptance: only the sole
native H743 reader may attest HELLO+RUNTIME build after reset.
"""
import argparse
import copy
import hashlib
import json
import os
from pathlib import Path
import re
import signal
import stat
import struct
import sys
import tempfile
import time


BASE, SIZE, SECTOR = 0x08000000, 2 * 1024 * 1024, 128 * 1024
OPTIONS = (0x52002018, 0x5200201c, 0x52002028, 0x52002030,
           0x52002038, 0x52002128, 0x52002130, 0x52002138)
ALGORITHM_AUTH = {'schema': 'h743-private-single-sector-algorithm-v1', 'original_sha256': 'fd8d2fa2542be87e46c4511aa2a1eb83a19713fe31626b662f551518bf35162c', 'patched_sha256': '8ce10c34f48cd20cfe26f0e810308563d523dfb6a7263cf8bcc7d86918243268', 'word_offset': '0x2d0', 'original_word': '0xaf6af67f', 'patched_word': '0xaf6af4ff', 'meaning': 'BLS_to_BCC_exclusive_sector_end', 'root_authorized': True}
WATCHDOG_RUNTIME_EXPECTED = {'prescaler':4,'reload':2000,'status':0}
WATCHDOG_AUTH = {'register':'0x5c001054','mask':'0x00040000','mode':'halt_only',
                 'restore':'after_verified_reset_running','root_authorized':True}
PYOCD_FILES = ('core/helpers.py', 'core/session.py', 'core/options.py', 'core/target.py',
               'coresight/coresight_target.py', 'coresight/cortex_m.py',
               'flash/loader.py', 'flash/builder.py', 'flash/flash.py',
               'target/builtin/target_STM32H743xx.py','coresight/dap.py','coresight/ap.py',
               'probe/stlink_probe.py','probe/stlink/stlink.py','core/memory_map.py','probe/cmsis_dap_probe.py','probe/pydapaccess/dap_access_cmsis_dap.py','probe/pydapaccess/cmsis_dap_core.py','probe/pydapaccess/dap_access_api.py','probe/pydapaccess/dap_settings.py','probe/pydapaccess/interface/__init__.py','probe/pydapaccess/interface/interface.py','probe/pydapaccess/interface/common.py','probe/pydapaccess/interface/hidapi_backend.py')
HEX = re.compile(r'[0-9a-f]{64}\Z')


class Reject(ValueError):
    pass


def sha(data):
    return hashlib.sha256(data).hexdigest()


def read(path, maximum=16 * 1024 * 1024):
    inode = os.open(path, os.O_PATH | os.O_CLOEXEC)
    try:
        info = os.fstat(inode)
        if not stat.S_ISREG(info.st_mode) or not 0 <= info.st_size <= maximum:
            raise Reject('input must be a bounded regular file')
        fd = os.open('/proc/self/fd/' + str(inode), os.O_RDONLY | os.O_CLOEXEC)
        with os.fdopen(fd, 'rb') as stream:
            data = stream.read(maximum + 1)
        if len(data) != info.st_size:
            raise Reject('input changed length during read')
        return data
    finally:
        os.close(inode)


def bound(row):
    if (not isinstance(row, dict) or not isinstance(row.get('sha256'), str)
            or HEX.fullmatch(row['sha256']) is None):
        raise Reject('invalid required SHA256 descriptor')
    path = Path(row['path'])
    if not path.is_absolute() or path.resolve() != path:
        raise Reject('required descriptor must have a canonical absolute path')
    data = read(path)
    if sha(data) != row['sha256'] or ('bytes' in row and row['bytes'] != len(data)):
        raise Reject('bound input changed')
    return data


def guard_valid(guard, now):
    if guard.get('schema') != 'h743-flash-maintenance-guard-v2':
        raise Reject('missing explicit maintenance guard')
    for name in ('parked', 'drive_disabled',
                 'localization_interruption_authorized', 'single_can_sender_verified',
                 'h743_serial_reader_stopped', 'root_reviewed'):
        if guard.get(name) is not True:
            raise Reject('maintenance guard is not qualified: ' + name)
    observed, expiry = guard.get('observed_at_unix'), guard.get('expires_at_unix')
    if (type(observed) not in (int, float) or type(expiry) not in (int, float)
            or not observed <= now <= expiry or not 0 < expiry - observed <= 300):
        raise Reject('maintenance guard expired or exceeds 300second budget')
    mode = guard.get('mode')
    if mode == 'normal_healthy':
        if guard.get('control_healthy') is not True:
            raise Reject('normal maintenance requires healthy control')
    elif mode == 'operator_confirmed_hv_off':
        # This mode preserves all disable/stationary/fault-inhibit gates. It
        # only defers the unavailable powered-actuator health acceptance.
        confirmation = json.loads(bound(guard.get('operator_confirmation')))
        if (confirmation.get('schema') != 'h743-hv-off-operator-confirmation-v1'
                or confirmation.get('source') != 'current_user_instruction'
                or confirmation.get('high_voltage_72v_connected') is not False
                or not isinstance(confirmation.get('user_statement'), str)
                or not 1 <= len(confirmation['user_statement']) <= 4096
                or type(confirmation.get('recorded_at_unix')) not in (int, float)
                or not 0 < confirmation['recorded_at_unix'] <= observed):
            raise Reject('HV-off maintenance lacks bound user confirmation')
        passive = json.loads(bound(guard.get('passive_safety_evidence')))
        if (passive.get('schema') != 'h743-hv-off-passive-safety-v1'
                or type(passive.get('observed_at_unix')) not in (int, float)
                or not 0 <= observed - passive['observed_at_unix'] <= 300
                or not 0 <= now - passive['observed_at_unix'] <= 300):
            raise Reject('HV-off passive safety evidence is not fresh')
        for name in ('eps_disabled', 'seb_safe', 'zla_ready_zero',
                     'actual_feedback_zero', 'single_can_sender_verified',
                     'active_fault_protection_inhibit'):
            if passive.get(name) is not True:
                raise Reject('HV-off passive safety gate failed: ' + name)
        if (passive.get('drive_enabled') is not False
                or type(passive.get('maximum_abs_feedback_rpm')) not in (int, float)
                or passive['maximum_abs_feedback_rpm'] != 0):
            raise Reject('HV-off maintenance is enabled or moving')
    else:
        raise Reject('unknown explicit maintenance mode')


def load(contract_path, trusted_sha, now=None, require_fresh_guard=True):
    raw = read(contract_path)
    if not isinstance(trusted_sha, str) or HEX.fullmatch(trusted_sha) is None or sha(raw) != trusted_sha:
        raise Reject('root-reviewed contract SHA is required')
    contract = json.loads(raw)
    if contract.get('schema') != 'h743-paired-publisher-contract-v1':
        raise Reject('unknown publisher contract')
    if contract.get('temporary_debug_watchdog_freeze') != WATCHDOG_AUTH:
        raise Reject('explicit root-reviewed temporary halt-freeze authorization is required')
    if contract.get('single_sector_algorithm_patch') != ALGORITHM_AUTH:
        raise Reject('explicit bound private single-sector algorithm is required')
    if contract.get('watchdog_runtime_expected') != WATCHDOG_RUNTIME_EXPECTED:
        raise Reject('explicit production watchdog readback contract is required')

    algorithm = contract.get('private_flash_algorithm_artifacts', {})
    if (sha(bound(algorithm.get('original'))) != ALGORITHM_AUTH['original_sha256'] or
            sha(bound(algorithm.get('patched'))) != ALGORITHM_AUTH['patched_sha256']):
        raise Reject('bound original/private algorithm bytes differ')
    thumb = json.loads(bound(algorithm.get('independent_thumb_review')))
    if (thumb.get('schema') != 'h743-real-thumb-erase-boundary-emulation-v1' or
            thumb.get('passed') is not True or thumb.get('cases_per_blob') != 16 or
            thumb.get('original_and_repaired', {}).get('original', {}).get('sha256') != ALGORITHM_AUTH['original_sha256'] or
            thumb.get('original_and_repaired', {}).get('exclusive', {}).get('sha256') != ALGORITHM_AUTH['patched_sha256']):
        raise Reject('bound independent Thumb erase-boundary review differs')

    manifest = json.loads(bound(contract['flash_manifest']))
    bundle = Path(contract['flash_manifest']['path']).parent
    abi = json.loads(bound(contract['abi_pass']))
    if abi.get('passed') is not True or abi.get('finalized') is not True:
        raise Reject('paired installed ABI has not passed')
    stage = Path(contract['abi_pass']['path']).parent
    for name, filename in (('runtime_environment', 'runtime-env.json'),
                           ('install_manifest', 'install-manifest.json'),
                           ('private_profile_plan', 'private-profile-plan.json')):
        if Path(abi[name]['path']) != stage / filename:
            raise Reject('ABI descriptors are not from one fixed stage')
        bound(abi[name])
    if Path(contract['stage_source_manifest']['path']) != stage / 'source-manifest.json':
        raise Reject('stage source manifest is not from the paired ABI prefix')
    source = json.loads(bound(contract['stage_source_manifest']))
    if (abi.get('source_sha256') != contract.get('expected_stage_source_sha256')
            or source.get('source_sha256') != contract.get('expected_stage_source_sha256')
            or not HEX.fullmatch(contract.get('expected_stage_source_sha256', ''))
            or source.get('files', {}).get('protocol/h743/v3/h743.proto') != contract.get('proto_sha256')
            or sha(read(stage / 'source/protocol/h743/v3/h743.proto')) != contract.get('proto_sha256')):
        raise Reject('installed ABI/source digest/canonical proto do not bind the firmware pair')
    packages = abi.get('packages', {})
    for package in ('vehicle_time_msgs', 'h743_localization_msgs', 'h743_localization_native',
                    'vehicle_runtime', 'vehicle_control_native', 'vehicle_collection'):
        if packages.get(package) != str(stage / 'install'):
            raise Reject('paired ABI package resolves outside the fixed prefix')
    review = json.loads(bound(contract['independent_flash_review']))
    if (review.get('offline_integrity_passed') is not True
            or review.get('flash_manifest', {}).get('sha256') != contract['flash_manifest']['sha256']
            or Path(review['flash_manifest']['path']).resolve() != Path(contract['flash_manifest']['path'])):
        raise Reject('independent review is not bound to this exact flash manifest')
    if (manifest.get('flash_base') != BASE or manifest.get('load_address') != BASE
            or manifest.get('flash_size_bytes') != SIZE or manifest.get('geometry', {}).get('bank_swap') is not False):
        raise Reject('unexpected Flash geometry')
    files = {}
    for row in manifest['bundle_artifacts']:
        name = row['path']
        if Path(name).name != name or name in files:
            raise Reject('unsafe/duplicate bundle basename')
        data = read(bundle / name)
        if sha(data) != row['sha256'] or len(data) != row['bytes']:
            raise Reject('bundle artifact changed')
        files[name] = data
    image = files['firmware.bin']
    backup = bound(contract['current_full_backup'])
    identity = json.loads(bound(contract['identity']))
    guard = json.loads(bound(contract['fresh_guard']))
    validation_time = (time.time() if now is None else now) if require_fresh_guard else guard.get('observed_at_unix')
    guard_valid(guard, validation_time)
    if (len(backup) != SIZE or identity.get('backup_bytes') != SIZE
            or identity.get('backup_sha256') != sha(backup)
            or manifest['full_flash_backup']['sha256'] != sha(backup)
            or manifest['inputs']['firmware_bin']['sha256'] != sha(image)
            or contract.get('firmware_sha256') != sha(image)
            or contract.get('proto_sha256') != sha(files['h743.proto'])
            or review.get('firmware_sha256') != sha(image)
            or review.get('proto_sha256') != sha(files['h743.proto'])):
        raise Reject('current backup/firmware/proto/pair binding mismatch')
    if (identity.get('rdp') != '0xaa' or identity.get('swap_bank') is not False
            or identity.get('flash_size_kib') != 2048 or int(identity['device_id'], 0) & 0xfff != 0x450
            or identity.get('mcu_uid') != contract['expected_mcu_uid']
            or identity.get('probe_uid') != contract['expected_probe_uid']):
        raise Reject('expected live identity is not qualified')
    expected_options = {int(key, 0): int(value, 0) for key, value in identity['registers'].items()}
    if set(expected_options) != set(OPTIONS):
        raise Reject('incomplete live option/protection snapshot')
    if ((expected_options[0x5200201c] >> 8) & 255 != 0xaa
            or expected_options[0x5200201c] & (1 << 31)
            or any(expected_options[x] & 255 != 255 for x in OPTIONS[2:])):
        raise Reject('RDP/swap/protection is outside the reviewed unprotected geometry')
    expected_new = image + backup[len(image):]
    if not 0 < len(image) <= SIZE or files['combined-full-flash.bin'] != expected_new or files['restore-full-flash.bin'] != backup:
        raise Reject('full Flash overlay/rollback oracle mismatch')
    sectors = manifest['touched_sectors']
    count = (len(image) + SECTOR - 1) // SECTOR
    if len(sectors) != count or review.get('touched_sector_count') != count:
        raise Reject('touched sector set is incomplete')
    for index, row in enumerate(sectors):
        address = BASE + index * SECTOR
        if (row['index'] != index or row['start_address'] != address or row['length_bytes'] != SECTOR
                or row['bank'] != index // 8 + 1 or row['bank_sector'] != index % 8):
            raise Reject('nonexact sector geometry')
        for kind, oracle in (('new_image', expected_new), ('rollback_image', backup)):
            artifact = row[kind]
            data = files[artifact['path']]
            if (artifact['load_address'] != address or artifact['bytes'] != SECTOR
                    or len(data) != SECTOR or sha(data) != artifact['sha256']
                    or data != oracle[index * SECTOR:(index + 1) * SECTOR]):
                raise Reject('new/rollback whole-sector image is not exact')
    if not re.fullmatch(r'[A-Za-z0-9_.-]{1,96}', contract.get('expected_build', '')):
        raise Reject('missing expected runtime build')
    return {'contract': contract, 'contract_sha256': sha(raw), 'manifest': manifest,
            'files': files, 'backup': backup, 'new': expected_new, 'identity': identity,
            'options': expected_options, 'guard': guard, 'sectors': sectors}


def persist(directory, name, data):
    if Path(name).name != name:
        raise Reject('journal basename required')
    fd, temporary = tempfile.mkstemp(prefix='.journal-', dir=directory)
    try:
        with os.fdopen(fd, 'wb') as stream:
            stream.write(data); stream.flush(); os.fsync(stream.fileno())
        os.replace(temporary, directory / name)
        parent = os.open(directory, os.O_DIRECTORY | os.O_RDONLY)
        try:
            os.fsync(parent)
        finally:
            os.close(parent)
    finally:
        if os.path.exists(temporary):
            os.unlink(temporary)


def algorithm_blob(algo):
    words = algo.get('instructions', [])
    if len(words) != 346 or algo.get('load_address') != 0x20000000 or algo.get('pc_erase_sector') != 0x2000019b:
        raise Reject('unexpected H743 algorithm layout')
    return struct.pack('<'+'I'*len(words), *words)


def install_private_single_sector_algorithm(target):
    """Patch only host-owned per-session algorithm copies; no device write.

    Original EraseSector() loops while address <=start+128KiB and therefore
    erases two sectors. Changing the sole BLS.W condition to BCC.W makes the
    end exclusive. All other1382bytes and metadata remain identical. The
    installed library/module FLASH_ALGO and global source files stay intact.
    """
    regions = [r for r in target.memory_map if r.is_flash]
    if len(regions) != 2: raise Reject('exactly two Flash banks required')
    for region in regions:
        original = region.algo
        if sha(algorithm_blob(original)) != ALGORITHM_AUTH['original_sha256']:
            raise Reject('unreviewed original Flash algorithm')
        if region.flash is None or region.flash.flash_algo != original:
            raise Reject('active Flash object differs from its original region algorithm')
        patched = copy.deepcopy(original)
        patched['instructions'] = list(original['instructions'])
        if patched['instructions'][0x2d0//4] != 0xaf6af67f:
            raise Reject('original BLS word does not match')
        patched['instructions'][0x2d0//4] = 0xaf6af4ff
        if sha(algorithm_blob(patched)) != ALGORITHM_AUTH['patched_sha256']:
            raise Reject('private single-sector algorithm SHA differs')
        region.algo = patched
        region.flash.flash_algo = patched
    verify_private_single_sector_algorithm(target)


def verify_private_single_sector_algorithm(target):
    regions = [r for r in target.memory_map if r.is_flash]
    if len(regions) != 2: raise Reject('exactly two Flash banks required')
    for region in regions:
        if (sha(algorithm_blob(region.algo)) != ALGORITHM_AUTH['patched_sha256'] or
                region.flash is None or region.flash.flash_algo != region.algo):
            raise Reject('active per-session Flash algorithm is not the reviewed single-sector copy')


def transaction(plan, backend, directory, clock=time.time):
    """Temporary IWDG halt-freeze; only a verified running image can unfreeze."""
    directory = Path(directory)
    directory.mkdir(mode=0o700, exist_ok=False)
    result = {'schema':'h743-flash-publication-v2', 'contract_sha256':plan['contract_sha256'],
              'dirty':False, 'flash_verified':False, 'pair_complete':False,
              'runtime_build_verified':False, 'rollback_verified':False, 'events':[],
              'watchdog_debug_freeze_restored':False}
    original_freeze = None
    def record(event):
        result['events'].append(event)
        persist(directory, 'result.json', (json.dumps(result, indent=2)+'\n').encode())
    def qualify():
        live = backend.identity()
        for key in ('probe_uid','mcu_uid','device_id','flash_size_kib','rdp','swap_bank'):
            if live[key] != plan['identity'][key]: raise Reject('live target identity/options mismatch: '+key)
        if backend.options() != plan['options']: raise Reject('live target option/protection registers changed')
        backend.geometry()
    def freeze_for_halt():
        result['watchdog_debug_freeze_restored'] = False
        backend.set_watchdog_debug_freeze(True)
        if not backend.watchdog_debug_freeze_value() & (1 << 18):
            raise Reject('IWDG halt-freeze readback failed')
    def restore_after_running():
        qualify()
        if not backend.running(): raise Reject('refuse unfreeze while target is not confirmed RUNNING')
        backend.set_watchdog_debug_freeze(bool(original_freeze & (1 << 18)))
        result['watchdog_debug_freeze_after'] = hex(backend.watchdog_debug_freeze_value())
        if bool(backend.watchdog_debug_freeze_value() & (1 << 18)) != bool(original_freeze & (1 << 18)):
            raise Reject('original IWDG debug-freeze bit restore failed')
        result['watchdog_debug_freeze_restored'] = True
    record('validated_inputs_no_write')
    backend.check_cancellation()
    qualify()
    if not backend.running(): raise Reject('attach did not find the expected running target')
    original_freeze = backend.watchdog_debug_freeze_value()
    result['watchdog_debug_freeze_before'] = hex(original_freeze)
    try:
        # Our new debug operation touches only bit18 and only affects a halted
        # core. The existing vendor RAM algorithm separately feeds IWDG1/2 KR
        # and sets PR6 in its busy loops; it is unchanged except erase end test.
        # SYSRESETREQ plus production main must restore PR4/RLR2000/SR0, which
        # is explicitly read back after the full running postreset verification.
        freeze_for_halt()
        record('IWDG_DEBUG_HALT_FREEZE_BIT18_READBACK_VERIFIED')
        current = backend.read_flash()
        if current != plan['backup']: raise Reject('current full Flash differs from bound fresh backup; no write allowed')
        guard_valid(plan['guard'], clock())
        qualify()
        persist(directory, 'prewrite-full-flash.bin', current)
        backend.check_cancellation()
        backend.mark_mutation_started()
        result['single_sector_algorithm_patch'] = ALGORITHM_AUTH
        result['dirty'] = True
        record('DIRTY_BEFORE_FIRST_POSSIBLE_ERASE_OR_ALGORITHM_LOAD')
        persist(directory, 'TARGET_DIRTY', (plan['contract_sha256']+'\n').encode())
        backend.program([(s['start_address'],plan['files'][s['new_image']['path']]) for s in plan['sectors']])
        # The Flash algorithm can change debug/reset state; recheck only this
        # permitted freeze bit before any long halted readback.
        freeze_for_halt()
        actual = backend.read_flash()
        persist(directory, 'postwrite-full-flash.bin', actual)
        if actual != plan['new']: raise Reject('full2MiB postwrite oracle mismatch')
        qualify()
        record('full2MiB_new_oracle_and_options_verified')
        backend.reset_and_run()
        restore_after_running()
        actual = backend.read_flash()
        persist(directory, 'postreset-full-flash.bin', actual)
        if actual != plan['new'] or not backend.running(): raise Reject('postreset full Flash/running-state verification failed')
        qualify()
        result['watchdog_runtime_parameters'] = backend.watchdog_runtime_parameters()
        if result['watchdog_runtime_parameters'] != WATCHDOG_RUNTIME_EXPECTED:
            raise Reject('production watchdog parameters not restored after application reset')
        result['watchdog_runtime_verified'] = True
        result['flash_verified'] = True
        result['dirty'] = False
        result['requires_sole_host_hello_runtime_receipt'] = True
        result['expected_build'] = plan['contract']['expected_build']
        result['postreset_verified_at_unix'] = clock()
        result['cancellation_deferred_until_safe_verified_state'] = backend.cancellation_requested()
        record('FLASH_VERIFIED_RUNTIME_BUILD_AND_PAIR_STILL_PENDING')
        return result
    except BaseException as error:
        result['failure'] = type(error).__name__+': '+str(error)
        if not result['dirty']:
            # No algorithm/RAM/Flash entry was permitted. Restore only while
            # still RUNNING; never silently unfreeze an unexpected halted core.
            try: restore_after_running()
            except BaseException as restore_error:
                result['watchdog_freeze_restore_pending'] = str(restore_error)
            record('PREWRITE_REJECTED_NO_FLASH_CHANGE')
            raise
        record('failure_requires_every_touched_sector_rollback')
        failures = []
        try:
            qualify()
            freeze_for_halt()
            backend.halt()
            for sector in plan['sectors']:
                try:
                    backend.program([(sector['start_address'],plan['files'][sector['rollback_image']['path']])])
                except BaseException as rollback_error:
                    failures.append(type(rollback_error).__name__+': '+str(rollback_error))
            freeze_for_halt()
            restored = backend.read_flash()
            persist(directory, 'rollback-full-flash.bin', restored)
            if restored != plan['backup']:
                failures.append('full2MiB rollback differs; outside touched ranges must NOT be erased automatically')
            qualify()
            if not failures:
                backend.reset_and_run()
                restore_after_running()
                if backend.read_flash() != plan['backup'] or not backend.running():
                    failures.append('postreset rollback/running-state verification failed')
                qualify()
                result['rollback_watchdog_runtime_parameters'] = backend.watchdog_runtime_parameters()
                if result['rollback_watchdog_runtime_parameters'] != WATCHDOG_RUNTIME_EXPECTED:
                    failures.append('rollback production watchdog parameters differ')
        except BaseException as recovery_error:
            failures.append(type(recovery_error).__name__+': '+str(recovery_error))
        result['rollback_failures'] = failures
        result['rollback_verified'] = not failures
        result['dirty'] = bool(failures)
        if failures:
            # A dirty/halted target retains the halt-freeze bit; clearing it
            # here could watchdog-reset into an unverified image. Root owns
            # the explicit next recovery action. No automatic target reset.
            try:
                qualify()
                freeze_for_halt()
                result['watchdog_debug_freeze_retained_for_manual_recovery'] = True
            except BaseException as pending:
                result['watchdog_debug_freeze_retention_error'] = str(pending)
            result['watchdog_freeze_restore_pending'] = True
        record('ROLLBACK_VERIFIED' if not failures else 'MANUAL_RECOVERY_REQUIRED_NO_OUTSIDE_ERASE')
        return result


class PyOcdBackend:
    """Hardware adapter constructed ONLY by explicit --execute path."""
    def __init__(self, session, loader, reset_type, read_directory=None, block_bytes=256, transfer_errors=(), cancelled=lambda:False):
        self.session, self.target, self.loader, self.reset_type = session, session.target, loader, reset_type
        self.read_directory, self.block_bytes = Path(read_directory) if read_directory else None, block_bytes
        self.transfer_errors, self.read_number = transfer_errors, 0
        self.cancelled, self.mutation_started = cancelled, False
    def cancellation_requested(self):
        return self.cancelled()
    def check_cancellation(self):
        if not self.mutation_started and self.cancelled():
            raise InterruptedError('cancel requested at safe completed-transfer boundary before DIRTY')
    def mark_mutation_started(self):
        self.check_cancellation()
        self.mutation_started = True
    def watchdog_runtime_parameters(self):
        return {'prescaler':self.target.read32(0x58004804),
                'reload':self.target.read32(0x58004808),'status':self.target.read32(0x5800480c)}
    def watchdog_debug_freeze_value(self):
        return self.target.read32(0x5c001054)
    def set_watchdog_debug_freeze(self, enabled):
        original = self.watchdog_debug_freeze_value()
        expected = (original | (1 << 18)) if enabled else (original & ~(1 << 18))
        if expected != original:
            self.target.write32(0x5c001054, expected)
        if self.watchdog_debug_freeze_value() != expected:
            raise Reject('IWDG debug-freeze bit-only RMW/readback failed')
    def identity(self):
        return {'probe_uid': self.session.probe.unique_id,
                'mcu_uid': bytes(self.target.read_memory_block8(0x1ff1e800, 12)).hex(),
                'device_id': hex(self.target.read32(0x5c001000)),
                'flash_size_kib': self.target.read16(0x1ff1e880),
                'rdp': hex((self.target.read32(0x5200201c) >> 8) & 255),
                'swap_bank': bool(self.target.read32(0x5200201c) & (1 << 31))}
    def options(self):
        return {address: self.target.read32(address) for address in OPTIONS}
    def geometry(self):
        regions = [r for r in self.target.memory_map if r.is_flash]
        if len(regions) != 2 or [(r.start, r.length, r.blocksize) for r in regions] != [(BASE, SIZE//2, SECTOR), (BASE+SIZE//2, SIZE//2, SECTOR)]:
            raise Reject('actual pyOCD Flash memory map mismatch')
        if type(self.target).__module__ != 'pyocd.target.builtin.target_STM32H743xx':
            raise Reject('unexpected target or pack class')
    def running(self):
        return self.target.get_state().name == 'RUNNING'
    def read_flash(self):
        if self.block_bytes not in (128, 256): raise Reject('bounded Flash read block must be128/256')
        self.read_number += 1
        rows, data, start = [], bytearray(), time.monotonic()
        log = {'read_number':self.read_number,'completed_bytes':0,'complete':False,
               'block_bytes':self.block_bytes,'retries':rows}
        partial = self.read_directory / ('read-%03d.partial.bin' % self.read_number) if self.read_directory else None
        stream = partial.open('xb') if partial else None
        def audit():
            log['elapsed_monotonic_seconds'] = time.monotonic()-start
            if stream: stream.flush(); os.fsync(stream.fileno())
            if self.read_directory:
                persist(self.read_directory, 'read-%03d.json' % self.read_number,
                        (json.dumps(log,indent=2)+'\n').encode())
        try:
            for offset in range(0, SIZE, self.block_bytes):
                length = min(self.block_bytes, SIZE-offset)
                for attempt in range(1,4):
                    self.check_cancellation()
                    if time.monotonic()-start > 600: raise Reject('whole Flash read600s deadline exceeded')
                    try:
                        block = bytes(self.target.read_memory_block8(BASE+offset,length))
                        if len(block) != length: raise Reject('short Flash read')
                        break
                    except self.transfer_errors as error:
                        rows.append({'address':hex(BASE+offset),'bytes':length,'attempt':attempt,'error':str(error)})
                        audit()
                        if attempt==3 or len(rows)>=64: raise
                        self.target.dp.clear_sticky_err(); self.target.dp.flush()
                data.extend(block)
                if stream: stream.write(block)
                log['completed_bytes'] = len(data)
                if len(data) % 65536 == 0: audit()
            log['complete'] = True
            return bytes(data)
        except BaseException as error:
            log['failure'] = type(error).__name__+': '+str(error)
            raise
        finally:
            audit()
            if stream: stream.close()
    def halt(self):
        self.target.halt()
    def program(self, rows):
        # Never auto/chip erase, never smart CRC acceptance, never unknown-tail
        # read/merge. The caller supplies COMPLETE already preserved sectors.
        verify_private_single_sector_algorithm(self.target)
        loader = self.loader(self.session, chip_erase='sector', smart_flash=False,
                             trust_crc=False, keep_unwritten=False, progress=lambda _: None)
        for address, data in rows:
            if address % SECTOR or not BASE <= address <= BASE + SIZE - SECTOR or len(data) != SECTOR:
                raise Reject('publisher only accepts complete aligned sectors')
            loader.add_data(address, data)
        loader.commit()
    def reset_and_run(self):
        self.target.reset(self.reset_type)
        end = time.monotonic() + 5
        while time.monotonic() < end:
            if self.running():
                return
            time.sleep(.05)
        raise Reject('target did not return RUNNING after explicit system reset')


def select_system_reset_type(target_class):
    """Require this reviewed pyOCD API before any probe/session access.

    core/target.py defines SYSRESETREQ as the AIRCR.SYSRESETREQ software system
    reset. CortexM._perform_reset() writes VECTKEY|SYSRESETREQ and performs DP
    recovery. No default/core/emulated reset fallback is accepted.
    """
    try:
        reset_type = target_class.ResetType.SYSRESETREQ
    except AttributeError as error:
        raise Reject('reviewed pyOCD API lacks explicit SYSRESETREQ') from error
    if reset_type.name != 'SYSRESETREQ':
        raise Reject('unexpected pyOCD SYSRESETREQ enum identity')
    return reset_type


def hardware(plan, output, frequency=500000, block_bytes=256):
    contract = plan['contract']
    root = Path(contract['pyocd_root']).resolve()
    rows = contract['pyocd_source_hashes']
    if set(rows) != set(PYOCD_FILES):
        raise Reject('incomplete reviewed pyOCD source hash closure')
    for relative, digest in rows.items():
        if sha(read(root / 'pyocd' / relative)) != digest:
            raise Reject('reviewed pyOCD source changed')
    sys.path.insert(0, str(root))
    # Deliberately deferred imports: even --help/offline validation must never
    # import pyOCD, enumerate probes or load a user project configuration.
    from pyocd.core.helpers import ConnectHelper
    from pyocd.core.session import Session
    from pyocd.core.target import Target
    from pyocd.flash.loader import FlashLoader
    from pyocd.core import exceptions
    reset_type = select_system_reset_type(Target)
    probes = [p for p in ConnectHelper.get_all_connected_probes(blocking=False)
              if p.unique_id == contract['expected_probe_uid']]
    if len(probes) != 1:
        raise Reject('exactly one exact matching probe is required')
    # no_config alone does not disable pyOCD user-script auto-discovery. Use an
    # empty fresh private project directory and an explicit known empty script.
    project = Path(tempfile.mkdtemp(prefix='pyocd-publisher-', dir=Path(output).parent))
    empty = project / 'no_user_script.py'
    empty.write_bytes(b'')
    session = Session(probes[0], auto_open=False, options={
        'target_override': 'stm32h743xx', 'connect_mode': 'attach', 'auto_unlock': False,
        'no_config': True, 'project_dir': str(project), 'user_script': str(empty),
        'pack': None, 'pack.debug_sequences.enable': False,
        'resume_on_disconnect': False, 'frequency': frequency,
        'cache.enable_memory': False, 'cache.enable_register': False,
        'cache.read_code_from_elf': False, 'hide_programming_progress': True,
        'chip_erase': 'sector', 'smart_flash': False, 'fast_program': False,
        'keep_unwritten': False})
    previous = {}
    cancel = {'requested':False}
    def interrupted(signum, frame):
        # Never unwind a CMSIS-DAP HID command with a pending response. The
        # read loop admits cancellation only after a completed256B transaction;
        # after DIRTY it is deferred until verified new image or rollback.
        cancel['requested'] = True
    try:
        for sig in (signal.SIGINT, signal.SIGTERM):
            previous[sig] = signal.signal(sig, interrupted)
        session.open()
        for name, value in (('connect_mode', 'attach'), ('auto_unlock', False), ('no_config', True),
                            ('resume_on_disconnect', False), ('chip_erase', 'sector')):
            if session.options.get(name) != value:
                raise Reject('pyOCD session safety option mismatch')
        install_private_single_sector_algorithm(session.target)
        return transaction(plan, PyOcdBackend(session, FlashLoader, reset_type, output, block_bytes,
            (exceptions.TransferFaultError, exceptions.TransferTimeoutError), lambda:cancel['requested']), output)
    finally:
        for sig, handler in previous.items():
            signal.signal(sig, handler)
        session.close()


def verify_runtime_receipt(plan, publication, receipt, now=None):
    """Offline attestation check; receipt must be captured by sole native owner.

    A trusted receipt binds actual HELLO and RUNTIME observations. It does not
    turn a root-authored JSON assertion into independent hardware evidence.
    """
    current = time.time() if now is None else now
    if (publication.get('contract_sha256') != plan['contract_sha256']
            or publication.get('flash_verified') is not True
            or receipt.get('schema') != 'h743-runtime-build-receipt-v1'
            or receipt.get('source') != 'sole_h743_native'
            or receipt.get('flash_manifest_sha256') != plan['contract']['flash_manifest']['sha256']
            or receipt.get('abi_pass_sha256') != plan['contract']['abi_pass']['sha256']
            or receipt.get('hello_build') != plan['contract']['expected_build']
            or receipt.get('runtime_build') != plan['contract']['expected_build']
            or type(receipt.get('host_pid')) is not int or receipt['host_pid'] <= 1):
        raise Reject('running build receipt does not bind this pair/publication')
    nonce = receipt.get('hello_boot_nonce', '')
    if (not re.fullmatch(r'[0-9a-f]{32}', nonce) or nonce == '0' * 32
            or nonce != receipt.get('runtime_boot_nonce')):
        raise Reject('HELLO/RUNTIME must attest the same valid fresh MCU session')
    observed = receipt.get('observed_at_unix')
    if (type(observed) not in (int, float)
            or not publication['postreset_verified_at_unix'] <= observed <= current
            or current - observed > 300):
        raise Reject('runtime receipt predates reset or is stale')
    return {'runtime_build_verified': True, 'pair_complete': False,
            'scope': 'trusted sole-owner HELLO/RUNTIME build/session receipt; end-to-end sensor/load acceptance remains separate'}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--contract', type=Path, required=True)
    parser.add_argument('--contract-sha256', required=True)
    parser.add_argument('--execute', action='store_true')
    parser.add_argument('--swd-frequency', type=int, choices=(100000,200000,500000,1000000), default=500000)
    parser.add_argument('--read-block-bytes', type=int, choices=(128,256), default=256)
    parser.add_argument('--output', type=Path)
    parser.add_argument('--runtime-receipt', type=Path)
    parser.add_argument('--runtime-receipt-sha256')
    parser.add_argument('--publication-result', type=Path)
    parser.add_argument('--publication-result-sha256')
    args = parser.parse_args()
    plan = load(args.contract, args.contract_sha256, require_fresh_guard=args.runtime_receipt is None)
    if args.runtime_receipt is not None:
        if args.execute or args.publication_result is None:
            raise Reject('runtime receipt verification is offline and needs publication result')
        publication = json.loads(bound({'path': str(args.publication_result), 'sha256': args.publication_result_sha256}))
        receipt = json.loads(bound({'path': str(args.runtime_receipt), 'sha256': args.runtime_receipt_sha256}))
        print(json.dumps(verify_runtime_receipt(plan, publication, receipt)))
        return 0
    if not args.execute:
        print(json.dumps({'offline_contract_validated': True, 'device_access': False,
                          'sectors': len(plan['sectors']), 'runtime_build_verified': False}))
        return 0
    if args.output is None or args.output.exists() or not args.output.is_absolute():
        raise Reject('execution requires a new absolute journal directory')
    result = hardware(plan, args.output, args.swd_frequency, args.read_block_bytes)
    print(json.dumps(result, indent=2))
    return 0 if result['flash_verified'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
