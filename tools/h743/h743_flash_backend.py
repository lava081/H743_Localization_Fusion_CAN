"""Hash-bound probe-rs backend for the reviewed H743 factory entrypoint.

Import and contract validation never enumerate probes or open a device. A single
helper process owns the ST-Link session from qualification through readback.
"""
import fcntl
import hashlib
import json
import os
from pathlib import Path
import re
import selectors
import stat
import subprocess
import tempfile
import time

BASE, FLASH_BYTES, SIZE, SECTOR = 0x08000000, 2 * 1024 * 1024, 128 * 1024, 128 * 1024
OPTIONS = (0x52002018, 0x5200201c, 0x52002028, 0x52002030,
           0x52002038, 0x52002128, 0x52002130, 0x52002138)
WATCHDOG_AUTH = {'register': '0x5c001054', 'mask': '0x00040000', 'mode': 'halt_only',
                 'restore': 'after_verified_reset_running', 'root_authorized': True}
HEX = re.compile(r'[0-9a-f]{64}\Z')
PROBE_RS_VERSION = '0.31.0'
CHIP = 'STM32H743ZITx'
HELPER_FILES = ('Cargo.toml', 'Cargo.lock', 'rust-toolchain.toml', 'src/main.rs')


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


def bound(row, maximum=16 * 1024 * 1024):
    if (not isinstance(row, dict) or not isinstance(row.get('sha256'), str)
            or HEX.fullmatch(row['sha256']) is None):
        raise Reject('invalid required SHA256 descriptor')
    path = Path(row['path'])
    if not path.is_absolute() or path.resolve() != path:
        raise Reject('required descriptor must have a canonical absolute path')
    data = read(path, maximum)
    if sha(data) != row['sha256'] or ('bytes' in row and row['bytes'] != len(data)):
        raise Reject('bound input changed')
    return data


def persist(directory, name, data):
    directory = Path(directory)
    if isinstance(data, dict):
        data = (json.dumps(data, indent=2) + '\n').encode()
    if Path(name).name != name:
        raise Reject('journal basename required')
    fd, temporary = tempfile.mkstemp(prefix='.journal-', dir=directory)
    try:
        with os.fdopen(fd, 'wb') as stream:
            stream.write(data)
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(temporary, directory / name)
        parent = os.open(directory, os.O_DIRECTORY | os.O_RDONLY)
        try:
            os.fsync(parent)
        finally:
            os.close(parent)
    finally:
        if os.path.exists(temporary):
            os.unlink(temporary)


def validate_identity(identity):
    options = {int(a, 0): int(v, 0) for a, v in identity['registers'].items()}
    if (not re.fullmatch(r'[0-9a-f]{24}', identity.get('mcu_uid', '')) or
        not re.fullmatch(r'[A-Za-z0-9_-]{1,128}', identity.get('probe_uid', '')) or
        identity.get('flash_size_kib') != 2048 or identity.get('rdp') != '0xaa' or
        identity.get('swap_bank') is not False or int(identity['device_id'], 0) & 0xfff != 0x450 or
        set(options) != set(OPTIONS) or (options[0x5200201c] >> 8) & 255 != 0xaa or
        options[0x5200201c] & (1 << 31) or not options[0x5200201c] & (1 << 4) or
        any(options[x] & 255 != 255 for x in OPTIONS[2:])):
        raise Reject('unsupported H743 identity/RDP/swap/protected Flash geometry')
    return options


def validate_helper(binding):
    """Validate local inputs only; --describe is deferred until --execute."""
    if not isinstance(binding, dict):
        raise Reject('reviewed probe-rs helper binding required')
    sources = binding.get('source_sha256', {})
    if set(sources) != set(HELPER_FILES):
        raise Reject('complete reviewed probe-rs helper source closure required')
    for name, digest in sources.items():
        if not HEX.fullmatch(digest or '') or sha(read(Path(__file__).parent / 'probe_rs' / name)) != digest:
            raise Reject('reviewed probe-rs helper source changed: ' + name)
    metadata = binding.get('metadata', {})
    if (metadata.get('schema') != 'h743-probe-rs-backend-v1' or
        metadata.get('probe_rs_version') != PROBE_RS_VERSION or metadata.get('chip') != CHIP or
        metadata.get('erase_all_supported') is not False or
        metadata.get('erase_policy') != 'boot_sector_only' or
        metadata.get('erase_sector_count_per_operation') != 1 or
        metadata.get('program_scope') != {'base': BASE, 'bytes': SIZE} or
        not HEX.fullmatch(metadata.get('algorithm_sha256', ''))):
        raise Reject('reviewed probe-rs target/algorithm metadata required')
    regions = metadata.get('flash_regions', [])
    geometry = [(r['start'], r['length'], r['sector_size']) for r in regions]
    if geometry not in ([(BASE, FLASH_BYTES, SECTOR)],
                        [(BASE, FLASH_BYTES // 2, SECTOR), (BASE + FLASH_BYTES // 2, FLASH_BYTES // 2, SECTOR)]):
        raise Reject('probe-rs must describe exactly the two-bank 2MiB user Flash')
    executable = bound(binding['executable'], 128 * 1024 * 1024)
    if not executable.startswith(b'\x7fELF'):
        raise Reject('probe-rs helper must be the reviewed host ELF executable')
    return executable


class Backend:
    def __init__(self, executable, metadata, probe_uid, read_directory,
                 cancelled=lambda: False, before_connect=lambda: None):
        self.executable, self.metadata, self.probe_uid = executable, metadata, probe_uid
        self.read_directory = Path(read_directory)
        self.cancelled, self.mutation_started = cancelled, False
        self.before_connect = before_connect
        self.process, self.helper_fd, self.log_stream = None, None, None
        self.request_number, self.read_number, self.erase_sector_calls = 0, 0, 0
        self.algorithm_phase, self.algorithm_diagnostics = 'idle', []
        self.flash_change_possible = False

    def _start(self):
        # Execute authenticated bytes even if the original path was replaced.
        self.check_cancellation()
        self.helper_fd = os.memfd_create('h743-probe-rs', os.MFD_CLOEXEC | os.MFD_ALLOW_SEALING)
        with os.fdopen(os.dup(self.helper_fd), 'wb') as stream:
            stream.write(self.executable)
        os.fchmod(self.helper_fd, 0o500)
        fcntl.fcntl(self.helper_fd, fcntl.F_ADD_SEALS,
                    fcntl.F_SEAL_WRITE | fcntl.F_SEAL_GROW | fcntl.F_SEAL_SHRINK | fcntl.F_SEAL_SEAL)
        command = ['/proc/self/fd/' + str(self.helper_fd)]
        described = subprocess.run(command + ['--describe'], pass_fds=(self.helper_fd,),
                                   stdin=subprocess.DEVNULL, capture_output=True, timeout=15, check=True)
        if json.loads(described.stdout) != self.metadata:
            raise Reject('executable probe-rs metadata differs from reviewed contract')
        self.check_cancellation()
        self.before_connect()
        self.log_stream = (self.read_directory / 'probe-rs.log').open('xb')
        self.process = subprocess.Popen(command + ['--probe', self.probe_uid],
                                        pass_fds=(self.helper_fd,), stdin=subprocess.PIPE,
                                        stdout=subprocess.PIPE, stderr=self.log_stream,
                                        start_new_session=True)

    def rpc(self, operation, timeout=30, **arguments):
        if self.process is None:
            self._start()
        self.request_number += 1
        request = dict(arguments, id=self.request_number, op=operation)
        self.process.stdin.write((json.dumps(request) + '\n').encode())
        self.process.stdin.flush()
        # Responses are bounded (largest read is 256B). Never retry a timed-out
        # command: its mutation state is unknown.
        raw = bytearray()
        end = time.monotonic() + timeout
        with selectors.DefaultSelector() as selector:
            selector.register(self.process.stdout, selectors.EVENT_READ)
            while not raw.endswith(b'\n') and len(raw) <= 16384:
                remaining = end - time.monotonic()
                if remaining <= 0 or not selector.select(remaining):
                    raise Reject('probe-rs command deadline exceeded: ' + operation)
                block = os.read(self.process.stdout.fileno(), 16385 - len(raw))
                if not block:
                    break
                raw.extend(block)
        if not raw.endswith(b'\n'):
            raise Reject('probe-rs disconnected or returned an oversized response')
        response = json.loads(raw)
        if response.get('id') != self.request_number:
            raise Reject('probe-rs response does not match the pending command')
        if response.get('ok') is not True:
            if 'diagnostics' in response:
                self.algorithm_diagnostics.append(response['diagnostics'])
                persist(self.read_directory, 'probe-rs-diagnostics.json', response['diagnostics'])
            raise Reject('probe-rs ' + operation + ': ' + str(response.get('error')))
        return response['result']

    def close(self):
        if self.process is not None:
            # EOF closes the session without a reset or automatic resume.
            self.process.stdin.close()
            try:
                self.process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait()
            self.process.stdout.close()
        if self.log_stream is not None:
            self.log_stream.close()
        if self.helper_fd is not None:
            os.close(self.helper_fd)

    def check_cancellation(self):
        if not self.mutation_started and self.cancelled():
            raise InterruptedError('cancel requested before DIRTY at a completed transfer boundary')

    def mark_mutation_started(self):
        self.check_cancellation()
        self.mutation_started = True

    def identity(self):
        return self.rpc('identity')

    def options(self):
        return {int(k, 0): int(v, 0) for k, v in self.rpc('options').items()}

    def boot_options(self):
        return {int(k, 0): int(v, 0) for k, v in self.rpc('boot_options').items()}

    def geometry(self):
        if self.rpc('describe') != self.metadata:
            raise Reject('active probe-rs target/algorithm differs')

    def running(self):
        return self.rpc('running') is True

    def watchdog_debug_freeze_value(self):
        return self.rpc('read32', address=0x5c001054)

    def set_watchdog_debug_freeze(self, enabled):
        original = self.watchdog_debug_freeze_value()
        expected = original | (1 << 18) if enabled else original & ~(1 << 18)
        if self.rpc('freeze', enabled=bool(enabled)) != expected:
            raise Reject('IWDG halt-freeze bit-only RMW/readback failed')

    def halt_confirmed(self):
        self.rpc('halt')
        if self.running():
            raise Reject('target remained running after maintenance halt')

    def reset_and_run(self):
        self.rpc('reset_run')
        if not self.running():
            raise Reject('target did not return RUNNING after system reset')

    def _mutate(self, phase, operation, **arguments):
        self.algorithm_phase = phase
        try:
            return self.rpc(operation, timeout=600, **arguments)
        except BaseException as error:
            row = {'phase': phase, 'error': str(error), 'observed_at_unix': time.time()}
            self.algorithm_diagnostics.append(row)
            persist(self.read_directory, 'algorithm-failure.json', row)
            raise

    def erase_boot_once(self):
        if not self.mutation_started or self.erase_sector_calls:
            raise Reject('exactly one authorized Boot-sector erase is required')
        self.flash_change_possible = True
        self.erase_sector_calls += 1
        persist(self.read_directory, 'erase-intent.json', {'base': BASE, 'bytes': SIZE, 'erase_sector_calls': 1, 'erase_chip_calls': 0})
        self._mutate('erase.boot_sector', 'erase')

    def program_image(self, blob):
        if self.erase_sector_calls != 1 or len(blob) != SIZE:
            raise Reject('one Boot-sector erase and an exact padded 128KiB Boot image required')
        self._mutate('program.boot_image', 'program', hex=blob.hex())

    def read_flash(self):
        self.read_number += 1
        data, start = bytearray(), time.monotonic()
        log = {'read_number': self.read_number, 'completed_bytes': 0, 'complete': False, 'block_bytes': 256}
        try:
            for offset in range(0, SIZE, 256):
                self.check_cancellation()
                if time.monotonic() - start > 600:
                    raise Reject('Boot-sector read 600s deadline exceeded')
                block = bytes.fromhex(self.rpc('read_flash', offset=offset, bytes=256)['hex'])
                if len(block) != 256:
                    raise Reject('short Flash read')
                data.extend(block)
                log['completed_bytes'] = len(data)
                if len(data) % 65536 == 0:
                    persist(self.read_directory, 'read-%03d.json' % self.read_number, log)
            log['complete'] = True
            return bytes(data)
        except BaseException as error:
            log['failure'] = str(error)
            raise
        finally:
            log['elapsed_monotonic_seconds'] = time.monotonic() - start
            persist(self.read_directory, 'read-%03d.json' % self.read_number, log)
