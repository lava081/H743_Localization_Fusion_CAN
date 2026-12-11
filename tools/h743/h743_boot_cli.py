#!/usr/bin/env python3
"""Bounded Jetson serial client for the H743 partition bootloader (H7BL v1).

The plan and manifest commands never open a device. flash only erases the
explicitly selected application slot; it never updates the bootloader. The
normal H743 serial owner must release the device before direct serial use.
"""
from __future__ import annotations

import argparse
import dataclasses
import errno
import fcntl
import hashlib
import json
import math
import os
from pathlib import Path
import select
import socket
import struct
import tarfile
import sys
import termios
import time
from typing import Callable

# Confirmed Jetson onboard RS-232 route to USART1 PB14/PB15. A native
# maintenance owner supplies its own actual device; never scan USB fallbacks.
DEFAULT_DEVICE = '/dev/ttyTHS1'

MAGIC = b'H7BL'
VERSION = 1
LAYOUT = 1
HEADER = struct.Struct('<4sBBBBIHHI')
MAX_PAYLOAD = 256
MAX_FRAME = HEADER.size + MAX_PAYLOAD + 4
CHUNK = 224
INFO, BEGIN, DATA, COMMIT, RUN, ABORT = range(1, 7)
BOOT_FAIL, RETRY = 0xF0, 0xFE
SLOTS = {'A': (1, 0x08020000, 0x001A0000 - 32),
         'B': (2, 0x081C0000, 0x00040000 - 32)}
RAM = ((0x20000000, 0x20020000), (0x24000000, 0x24080000),
       (0x30000000, 0x30048000), (0x38000000, 0x38010000))
STATUS_NAMES = dict(enumerate(('ok', 'frame', 'session', 'sequence', 'slot',
                              'length', 'state', 'range', 'flash', 'crc',
                              'vector', 'invalid_image')))


class BootError(Exception):
    """The requested operation did not finish with a verified acknowledgement."""


class BootTimeout(BootError):
    """A transport deadline expired before a complete response arrived."""


class TransferRetry(BootError):
    """The same exact request may be sent again, without advancing sequence."""


def _crc_table() -> tuple[int, ...]:
    table = []
    for value in range(256):
        for _ in range(8):
            value = (value >> 1) ^ (0x82F63B78 if value & 1 else 0)
        table.append(value)
    return tuple(table)


CRC_TABLE = _crc_table()


def crc32c(data: bytes, previous: int = 0) -> int:
    value = previous ^ 0xFFFFFFFF
    for byte in data:
        value = CRC_TABLE[(value ^ byte) & 255] ^ (value >> 8)
    return value ^ 0xFFFFFFFF


@dataclasses.dataclass(frozen=True)
class Frame:
    opcode: int
    slot: int = 0
    status: int = 0
    sequence: int = 0
    session: int = 0
    payload: bytes = b''


def encode(frame: Frame) -> bytes:
    if len(frame.payload) > MAX_PAYLOAD:
        raise BootError('boot frame payload exceeds 256 bytes')
    try:
        raw = HEADER.pack(MAGIC, VERSION, frame.opcode, frame.slot,
                          frame.status, frame.sequence, len(frame.payload),
                          0, frame.session) + frame.payload
    except struct.error as exc:
        raise BootError(f'invalid frame fields: {exc}') from exc
    return raw + struct.pack('<I', crc32c(raw))


def decode(raw: bytes) -> Frame:
    if not HEADER.size + 4 <= len(raw) <= MAX_FRAME:
        raise BootError('invalid boot frame length')
    magic, version, op, slot, status, seq, length, reserved, session = HEADER.unpack_from(raw)
    if magic != MAGIC or version != VERSION or reserved or length > MAX_PAYLOAD:
        raise BootError('invalid boot frame header')
    if len(raw) != HEADER.size + length + 4:
        raise BootError('boot frame length mismatch')
    if struct.unpack_from('<I', raw, len(raw) - 4)[0] != crc32c(raw[:-4]):
        raise BootError('boot frame CRC32C mismatch')
    return Frame(op, slot, status, seq, session, raw[HEADER.size:-4])


class Framer:
    """Resynchronize a bounded byte stream without retaining old UART output."""
    def __init__(self):
        self.buffer = bytearray()
        self.rejected = 0
        self.discarded = 0

    def feed(self, data: bytes) -> list[Frame]:
        frames = []
        # read() is capped too; retain at most one possible frame prefix.
        for byte in data:
            self.buffer.append(byte)
            while self.buffer:
                start = self.buffer.find(MAGIC)
                if start < 0:
                    keep = min(len(self.buffer), len(MAGIC) - 1)
                    self.discarded += len(self.buffer) - keep
                    del self.buffer[:len(self.buffer) - keep]
                    break
                if start:
                    self.discarded += start
                    del self.buffer[:start]
                if len(self.buffer) < HEADER.size:
                    break
                h = HEADER.unpack_from(self.buffer)
                if h[1] != VERSION or h[7] or h[6] > MAX_PAYLOAD:
                    self.rejected += 1
                    del self.buffer[0]
                    continue
                length = HEADER.size + h[6] + 4
                if len(self.buffer) < length:
                    break
                raw = bytes(self.buffer[:length])
                try:
                    frames.append(decode(raw))
                except BootError:
                    self.rejected += 1
                    del self.buffer[0]
                else:
                    del self.buffer[:length]
        return frames


class SerialTransport:
    """POSIX 8N1 transport with exclusive open and monotonic IO deadlines."""
    def __init__(self, device: str, baud: int = 460800):
        self.device, self.baud, self.fd = device, baud, -1
        self.exclusive = False

    def __enter__(self):
        flag = getattr(termios, 'B' + str(self.baud), None)
        if flag is None:
            raise BootError(f'unsupported serial baud {self.baud}')
        try:
            self.fd = os.open(self.device, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK | os.O_CLOEXEC)
            fcntl.flock(self.fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
            fcntl.ioctl(self.fd, termios.TIOCEXCL)
            self.exclusive = True
            self.set_baud(self.baud)
            termios.tcflush(self.fd, termios.TCIFLUSH)
            return self
        except (OSError, termios.error, BootError) as exc:
            self.close()
            raise BootError(f'cannot exclusively open {self.device}: {exc}') from exc

    def set_baud(self, baud: int):
        flag = getattr(termios, 'B' + str(baud), None)
        if type(baud) is not int or baud <= 0 or flag is None:
            raise BootError(f'unsupported serial baud {baud}')
        if self.fd < 0:
            raise BootError('serial transport is not open')
        cfg = termios.tcgetattr(self.fd)
        cfg[0] = cfg[1] = cfg[3] = 0
        cfg[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
        cfg[4] = cfg[5] = flag
        cfg[6][termios.VMIN] = cfg[6][termios.VTIME] = 0
        termios.tcsetattr(self.fd, termios.TCSANOW, cfg)
        actual = termios.tcgetattr(self.fd)
        if actual[4] != flag or actual[5] != flag or (
                actual[2] & (termios.CSIZE | termios.PARENB | termios.CSTOPB |
                             getattr(termios, 'CRTSCTS', 0))) != termios.CS8:
            raise BootError('serial baud/8N1 readback mismatch')
        self.baud = baud

    def close(self):
        if self.fd >= 0:
            if self.exclusive:
                try:
                    fcntl.ioctl(self.fd, termios.TIOCNXCL)
                except OSError:
                    pass
            os.close(self.fd)
            self.fd = -1
            self.exclusive = False

    def __exit__(self, *_):
        self.close()

    @staticmethod
    def _remaining(deadline: float) -> float:
        left = deadline - time.monotonic()
        if left <= 0:
            raise BootTimeout('bootloader IO deadline exceeded')
        return left

    def write_all(self, data: bytes, deadline: float):
        view = memoryview(data)
        while view:
            _, writable, _ = select.select([], [self.fd], [], self._remaining(deadline))
            if not writable:
                raise BootTimeout('bootloader write timed out')
            try:
                count = os.write(self.fd, view)
            except OSError as exc:
                if exc.errno in (errno.EAGAIN, errno.EINTR):
                    continue
                raise BootError(f'bootloader write failed: {exc}') from exc
            if count <= 0:
                raise BootError('bootloader write made no progress')
            view = view[count:]

    def read(self, deadline: float) -> bytes:
        while True:
            readable, _, _ = select.select([self.fd], [], [], self._remaining(deadline))
            if not readable:
                raise BootTimeout('bootloader response timed out')
            try:
                data = os.read(self.fd, MAX_FRAME)
            except OSError as exc:
                if exc.errno in (errno.EAGAIN, errno.EINTR):
                    continue
                raise BootError(f'bootloader read failed: {exc}') from exc
            if not data:
                raise BootError('bootloader serial stream closed')
            return data


@dataclasses.dataclass(frozen=True)
class Image:
    slot: str
    data: bytes
    sha256: str
    crc: int
    msp: int
    reset: int

    def manifest(self) -> dict:
        _, origin, capacity = SLOTS[self.slot]
        return {'schema': 'h743-slot-image-v1', 'layout': LAYOUT,
                'slot': self.slot, 'origin': origin, 'capacity': capacity,
                'length': len(self.data), 'crc32c': f'{self.crc:08x}',
                'sha256': self.sha256, 'initial_msp': self.msp,
                'reset_vector': self.reset}


def _validate_image_bytes(data: bytes, slot: str, expected_sha256: str | None = None,
                          supplied_manifest: dict | None = None) -> Image:
    _, origin, capacity = SLOTS[slot]
    if not 8 <= len(data) <= capacity:
        raise BootError(f'image must contain 8..{capacity} bytes for APP_{slot}')
    msp, reset = struct.unpack_from('<II', data)
    if msp & 7 or not any(start < msp <= end for start, end in RAM):
        raise BootError('initial MSP is not aligned H743 RAM')
    if not reset & 1 or not origin + 8 <= reset & ~1 < origin + len(data):
        raise BootError(f'reset vector is outside APP_{slot} image; build for this slot')
    digest = hashlib.sha256(data).hexdigest()
    if expected_sha256 is not None and digest != expected_sha256.lower():
        raise BootError('image SHA256 differs from expected SHA256')
    image = Image(slot, data, digest, crc32c(data), msp, reset)
    if supplied_manifest is not None:
        if not isinstance(supplied_manifest, dict) or any(
                type(supplied_manifest.get(key)) is not type(value) or supplied_manifest.get(key) != value
                for key, value in image.manifest().items()):
            raise BootError('image manifest slot/origin/size/vector/hash mismatch')
    return image


def load_image(path: Path, slot: str, expected_sha256: str | None = None,
               manifest_path: Path | None = None) -> Image:
    _, _, capacity = SLOTS[slot]
    # Refuse oversize inputs before loading. The immutable bytes are reused for
    # preflight, hashing and transfer, avoiding a pathname re-read after erase.
    with path.open('rb') as stream:
        data = stream.read(capacity + 1)
    supplied = None
    if manifest_path is not None:
        if manifest_path.stat().st_size > 4096:
            raise BootError('image manifest exceeds 4096 bytes')
        supplied = json.loads(manifest_path.read_text())
    return _validate_image_bytes(data, slot, expected_sha256, supplied)


def load_release_bundle_image(bundle: Path, profile: str, slot: str,
                              expected_sha256: str | None = None) -> tuple[Image, dict]:
    _, _, capacity = SLOTS[slot]
    if bundle.is_dir():
        def read_entry(rel: str, limit: int) -> bytes:
            target = (bundle / rel).resolve()
            if not target.is_relative_to(bundle.resolve()) or not target.is_file():
                raise BootError(f'release bundle lacks regular file {rel}')
            with target.open('rb') as fp:
                raw = fp.read(limit + 1)
            if len(raw) > limit:
                raise BootError(f'release bundle member {rel} exceeds {limit} bytes')
            return raw
        meta = json.loads(read_entry('release-manifest.json', 262144))
        if meta.get('schema') != 'h743-firmware-release-v1':
            raise BootError('unsupported release bundle schema')
        prof_entry = (meta.get('profiles') or {}).get(profile)
        if not isinstance(prof_entry, dict):
            raise BootError(f'release bundle has no profile {profile!r}')
        slot_entry = (prof_entry.get('slots') or {}).get(slot)
        if not isinstance(slot_entry, dict):
            raise BootError(f'release bundle profile {profile!r} lacks slot {slot}')
        data = read_entry(slot_entry['image'], capacity)
        supplied = json.loads(read_entry(slot_entry['manifest'], 4096))
    elif bundle.is_file():
        with tarfile.open(bundle, 'r:gz') as tf:
            members = {m.name.lstrip('./'): m for m in tf.getmembers() if m.isfile()}
            if 'release-manifest.json' not in members or members['release-manifest.json'].size > 262144:
                raise BootError('release bundle lacks valid release-manifest.json')
            meta = json.loads(tf.extractfile(members['release-manifest.json']).read())
            if meta.get('schema') != 'h743-firmware-release-v1':
                raise BootError('unsupported release bundle schema')
            prof_entry = (meta.get('profiles') or {}).get(profile)
            if not isinstance(prof_entry, dict):
                raise BootError(f'release bundle has no profile {profile!r}')
            slot_entry = (prof_entry.get('slots') or {}).get(slot)
            if not isinstance(slot_entry, dict):
                raise BootError(f'release bundle profile {profile!r} lacks slot {slot}')
            img_rel, man_rel = slot_entry.get('image', ''), slot_entry.get('manifest', '')
            if img_rel not in members or man_rel not in members:
                raise BootError('release bundle missing slot image or manifest member')
            if members[img_rel].size > capacity or members[man_rel].size > 4096:
                raise BootError('release bundle slot image or manifest exceeds bounds')
            data = tf.extractfile(members[img_rel]).read(capacity + 1)
            supplied = json.loads(tf.extractfile(members[man_rel]).read(4097))
    else:
        raise BootError(f'release bundle not found: {bundle}')

    bundle_sha = slot_entry.get('sha256')
    if not isinstance(bundle_sha, str):
        raise BootError('release bundle slot entry lacks sha256')
    if expected_sha256 is not None and expected_sha256.lower() != bundle_sha.lower():
        raise BootError('image SHA256 differs from --sha256')
    image = _validate_image_bytes(data, slot, bundle_sha, supplied)
    return image, {
        'release_tag': meta.get('release_tag'),
        'release_commit': meta.get('commit'),
        'profile': profile,
        'profile_sha256': prof_entry.get('profile_sha256'),
    }


class BootClient:
    def __init__(self, transport, timeout: float = 5.0, erase_timeout: float = 180.0,
                 overall_deadline: float | None = None, retries: int = 3,
                 commit_timeout: float = 30.0):
        self.transport = transport
        self.timeout, self.erase_timeout = timeout, erase_timeout
        self.framer = Framer()
        self.session = 0
        self.sequence = 0
        self.poisoned = False
        self.overall_deadline = overall_deadline
        if type(retries) is not int or not 0 <= retries <= 8:
            raise BootError('retries must be in 0..8')
        self.retries = retries
        self.retransmissions = 0
        self.boot_fail_reports = 0
        self.last_response = None
        self.commit_timeout = commit_timeout

    def _asynchronous(self, response: Frame, request: Frame) -> bool:
        if response.opcode == BOOT_FAIL:
            if (response.slot, response.status, response.sequence, response.session, response.payload) != (1, 11, 0, 0, b''):
                raise BootError('invalid fixed BOOT_FAIL status frame')
            self.boot_fail_reports += 1
            return True
        if response.opcode != RETRY:
            return False
        if (response.status != 9 or response.slot not in (0, 1, 2) or
                not response.session or len(response.payload) != 8):
            raise BootError('invalid RETRY status frame')
        sequence, offset = struct.unpack('<II', response.payload)
        if sequence != response.sequence or offset > SLOTS['A'][2]:
            raise BootError('invalid RETRY sequence/offset')
        if request.opcode != INFO and (response.session != self.session or
                sequence not in (request.sequence, request.sequence + 1)):
            raise BootError('RETRY belongs to a different boot session/request')
        # next_offset is diagnostic. Never skip DATA or create a new sequence
        # from an asynchronous message: retransmit exactly the pending frame.
        raise TransferRetry(f'bootloader requested CRC retransmission at offset {offset}')

    def _exchange(self, opcode: int, slot: int = 0, payload: bytes = b'',
                  timeout: float | None = None) -> Frame:
        if self.poisoned:
            raise BootError('client retired after an uncertain command; reconnect explicitly')
        if opcode != INFO and (not self.session or self.sequence == 0xFFFFFFFF):
            raise BootError('INFO session is required before an application command')
        seq = 0 if opcode == INFO else self.sequence + 1
        request = Frame(opcode, slot, 0, seq, 0 if opcode == INFO else self.session, payload)
        wire = encode(request)
        command_timeout = self.timeout if timeout is None else timeout
        try:
            for attempt in range(self.retries + 1):
                deadline = time.monotonic() + command_timeout
                if self.overall_deadline is not None:
                    deadline = min(deadline, self.overall_deadline)
                if deadline <= time.monotonic():
                    raise BootError('overall operation/UART lease deadline exceeded; no further command sent')
                try:
                    self.transport.write_all(wire, deadline)
                    while True:
                        previous_rejected = self.framer.rejected
                        responses = self.framer.feed(self.transport.read(deadline))
                        answer = None
                        for response in responses:
                            if self._asynchronous(response, request):
                                continue
                            if response == self.last_response and response.sequence != seq:
                                # A delayed duplicate from the preceding stop-
                                # and-wait request cannot acknowledge this one.
                                continue
                            if (response.opcode != opcode | 0x80 or response.slot != slot or
                                    response.sequence != seq or not response.session or
                                    (opcode != INFO and response.session != self.session)):
                                raise BootError('bootloader response opcode/slot/sequence/session mismatch')
                            if response.status:
                                name = STATUS_NAMES.get(response.status, 'unknown')
                                raise BootError(f'bootloader rejected command {opcode}: status={response.status} ({name})')
                            if opcode != INFO and response.payload:
                                raise BootError('unexpected bootloader acknowledgement payload')
                            if answer is not None and response != answer:
                                raise BootError('conflicting duplicate bootloader acknowledgements')
                            answer = response
                        if answer is not None:
                            if opcode != INFO:
                                self.sequence = seq
                            self.last_response = answer
                            return answer
                        if self.framer.rejected != previous_rejected:
                            raise TransferRetry('corrupt bootloader response CRC/header')
                except (BootTimeout, TransferRetry) as exc:
                    if attempt == self.retries:
                        raise BootError(f'{exc}; retransmission budget exhausted') from exc
                    self.retransmissions += 1
        except (BootError, OSError) as exc:
            self.poisoned = True
            raise BootError(f'{exc}; session retired, no new erase/write/commit command') from exc
        raise AssertionError('unreachable retry loop')

    def info(self) -> dict:
        response = self._exchange(INFO)
        if len(response.payload) != 44:
            raise BootError('bootloader INFO payload must contain eleven uint32 values; matching recovery-capable Bootloader required')
        layout, session, aorigin, acap, borigin, bcap, chunk, next_sequence, flags, selected, offset = struct.unpack('<11I', response.payload)
        if (layout != LAYOUT or session != response.session or
                (aorigin, acap) != SLOTS['A'][1:] or (borigin, bcap) != SLOTS['B'][1:] or chunk != CHUNK or
                not next_sequence or flags & ~7 or selected not in (0, 1, 2) or
                (selected == 0 and (offset or flags & 1)) or
                (selected != 0 and offset > SLOTS['AB'[selected - 1]][2])):
            self.poisoned = True
            raise BootError('bootloader layout/session/state capability mismatch; no erase made')
        # INFO observes live state without mutating the server's sequence. A
        # new host process joins at its reported next sequence, never at1.
        self.sequence = next_sequence - 1
        self.session = session
        return {'protocol': VERSION, 'layout': layout, 'session': session,
                'app_a_origin': aorigin, 'app_a_capacity': acap,
                'app_b_origin': borigin, 'app_b_capacity': bcap,
                'chunk_data_max': chunk, 'boot_fail_reports': self.boot_fail_reports,
                'retransmissions': self.retransmissions,
                'next_sequence': next_sequence, 'state_flags': flags,
                'receiving': bool(flags & 1), 'faulted': bool(flags & 2),
                'run_pending': bool(flags & 4), 'selected_slot_id': selected,
                'selected_slot': 'AB'[selected - 1] if selected else None,
                'accepted_offset': offset}

    def flash(self, image: Image, progress: Callable[[int, int], None] | None = None,
              abort_incomplete: bool = False) -> dict:
        state = self.info()
        busy = state['state_flags'] or state['selected_slot_id']
        if busy:
            if not abort_incomplete:
                raise BootError('Bootloader has an existing selected/receiving/faulted task; use explicit abort or flash --abort-incomplete')
            self._exchange(ABORT)
        slot = SLOTS[image.slot][0]
        self._exchange(BEGIN, slot, struct.pack('<II', len(image.data), image.crc), self.erase_timeout)
        for offset in range(0, len(image.data), CHUNK):
            block = image.data[offset:offset + CHUNK]
            self._exchange(DATA, slot, struct.pack('<I', offset) + block)
            if progress is not None:
                progress(offset + len(block), len(image.data))
        self._exchange(COMMIT, slot, timeout=max(self.commit_timeout, self.timeout))
        # COMMIT remains in the loader, so a lost ACK can safely retrieve the
        # cached response. RUN is the distinct final execution request.
        try:
            self._exchange(RUN, slot)
        except BootError as exc:
            raise BootError(f'APP_{image.slot} image committed and verified; RUN acknowledgement uncertain: {exc}') from exc
        return {**image.manifest(), 'commit_acknowledged': True,
                'run_acknowledged': True,
                'requested_execution_slot': image.slot,
                'application_running_verified': False,
                'next_normal_boot_slot': 'A', 'retransmissions': self.retransmissions,
                'boot_fail_reports': self.boot_fail_reports}

    def run(self, slot: str) -> dict:
        state = self.info()
        if state['state_flags']:
            raise BootError('Bootloader has an incomplete/faulted/pending-run task; explicitly abort before run')
        self._exchange(RUN, SLOTS[slot][0])
        return {'requested_execution_slot': slot, 'run_acknowledged': True,
                'application_running_verified': False, 'next_normal_boot_slot': 'A',
                'retransmissions': self.retransmissions, 'boot_fail_reports': self.boot_fail_reports}

    def abort(self) -> dict:
        state = self.info()
        self._exchange(ABORT)
        return {'abort_acknowledged': True, 'previous_selected_slot': state['selected_slot'],
                'previous_state_flags': state['state_flags'], 'previous_accepted_offset': state['accepted_offset'],
                'flash_modified': False, 'session': self.session,
                'next_sequence': self.sequence + 1, 'retransmissions': self.retransmissions}


class MaintenanceLease:
    """Ask the running native owner to enter boot and release its UART lease."""
    def __init__(self, path: str, timeout: float = 5.0, lease_ms: int = 300000,
                 operation: str = 'enter'):
        self.path, self.timeout, self.lease_ms = path, timeout, lease_ms
        self.token = os.urandom(16).hex()
        self.socket = None
        self.ready = None
        self.deadline = None
        if operation not in ('enter', 'acquire_bootloader'):
            raise BootError('invalid explicit maintenance operation')
        self.operation = operation

    def _message(self, value: dict) -> dict:
        data = json.dumps(value, separators=(',', ':')).encode()
        count = self.socket.send(data)
        if count != len(data):
            raise BootError('maintenance request was truncated')
        data, _, flags, _ = self.socket.recvmsg(4096)
        if not data or flags & socket.MSG_TRUNC:
            raise BootError('maintenance response was closed or oversized')
        response = json.loads(data)
        if not isinstance(response, dict):
            raise BootError('maintenance response must be an object')
        if response.get('op') == 'error':
            raise BootError('maintenance owner rejected request: ' + str(response.get('reason', 'unknown')))
        return response

    def __enter__(self):
        self.socket = socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET)
        self.socket.settimeout(self.timeout)
        try:
            self.socket.connect(self.path)
            self.deadline = time.monotonic() + self.lease_ms / 1000.0 - 1.0
            response = self._message({'op': self.operation, 'token': self.token, 'lease_ms': self.lease_ms})
            if (response.get('op') != 'ready' or response.get('token') != self.token or
                    type(response.get('device')) is not str or not response['device'].startswith('/') or
                    type(response.get('baud')) is not int or response['baud'] <= 0 or
                    getattr(termios, 'B' + str(response['baud']), None) is None or
                    type(response.get('lease_ms')) is not int or response['lease_ms'] < self.lease_ms or
                    (self.operation == 'acquire_bootloader' and response.get('mode') != 'bootloader')):
                raise BootError('maintenance owner did not grant the requested UART lease')
            self.ready = response
            return self
        except (OSError, ValueError, BootError):
            self.socket.close()
            self.socket = None
            raise

    def __exit__(self, exc_type, *_):
        try:
            response = self._message({'op': 'release', 'token': self.token})
            if response.get('op') != 'released':
                raise BootError('maintenance owner did not acknowledge UART release')
        except (OSError, ValueError, BootError) as error:
            # Preserve the original flash failure while still making recovery
            # uncertainty visible. Peer disconnect makes the owner retire it.
            if exc_type is None:
                raise BootError(f'maintenance release failed: {error}') from error
            print(f'h743_boot_cli: maintenance release failed: {error}', file=sys.stderr)
        finally:
            self.socket.close()
            self.socket = None


def _write_manifest(path: Path, image: Image):
    if path.exists():
        if path.stat().st_size > 4096:
            raise BootError('refusing to replace a non-manifest output')
        previous = json.loads(path.read_text())
        if not isinstance(previous, dict) or previous.get('schema') != 'h743-slot-image-v1':
            raise BootError('refusing to replace a non-manifest output')
    data = json.dumps(image.manifest(), indent=2, sort_keys=True) + '\n'
    temporary = path.with_name(path.name + f'.{os.getpid()}.tmp')
    created = False
    try:
        with temporary.open('x') as stream:
            created = True
            stream.write(data)
        os.replace(temporary, path)
    finally:
        if created and temporary.exists():
            temporary.unlink()


def parser() -> argparse.ArgumentParser:
    cli = argparse.ArgumentParser(description=__doc__)
    commands = cli.add_subparsers(dest='command', required=True)
    for name in ('plan', 'package', 'flash'):
        command = commands.add_parser(name, aliases=['manifest'] if name == 'package' else [])
        command.add_argument('--slot', choices=tuple(SLOTS), required=True)
        if name == 'package':
            command.add_argument('--image', type=Path, required=True)
        else:
            source = command.add_mutually_exclusive_group(required=True)
            source.add_argument('--image', type=Path, help='raw slot .bin image path')
            source.add_argument('--release-bundle', type=Path,
                                help='GitHub Actions Release h743-firmware-*.tar.gz archive or unpacked directory')
            command.add_argument('--profile', help='vehicle geometry profile inside --release-bundle (e.g. sd8, sd9)')
        command.add_argument('--sha256', help='expected image SHA256, checked before opening the serial device')
        command.add_argument('--image-manifest', type=Path, help='optional h743-slot-image-v1 JSON sidecar')
        if name == 'flash':
            command.add_argument('--abort-incomplete', action='store_true',
                                 help='explicitly ABORT an existing Bootloader task before erasing the selected slot')
        if name == 'package':
            command.add_argument('--output', type=Path, required=True)
    for name in ('info', 'run', 'abort'):
        command = commands.add_parser(name)
        if name == 'run':
            command.add_argument('--slot', choices=tuple(SLOTS), required=True)
    for command in (commands.choices[name] for name in ('info', 'flash', 'run', 'abort')):
        command.add_argument('--device',
                             help=f'released H743 host RS-232 UART (direct default: {DEFAULT_DEVICE}; maintenance uses owner device)')
        command.add_argument('--maintenance-socket', help='native-owner boot maintenance SOCK_SEQPACKET path')
        entry = command.add_mutually_exclusive_group()
        entry.add_argument('--direct-enter', action='store_true', help='request boot from APP over an already released UART')
        entry.add_argument('--already-in-boot', action='store_true',
                           help='explicitly acquire the native-owner UART without APP handshake; requires --maintenance-socket and real Bootloader INFO')
        command.add_argument('--baud', type=int, default=460800,
                             help='Bootloader target baud (default: 460800)')
        command.add_argument('--app-baud', type=int,
                             help='APP baud for --direct-enter (defaults to --baud; native maintenance uses owner readback)')
        command.add_argument('--timeout', type=float, default=5.0)
        command.add_argument('--erase-timeout', type=float, default=180.0)
        command.add_argument('--lease-ms', type=int, default=300000)
        command.add_argument('--retries', type=int, default=3,
                             help='maximum identical-frame retransmissions after CRC RETRY or lost ACK (0..8)')
    return cli


def main(argv: list[str] | None = None) -> int:
    args = parser().parse_args(argv)
    try:
        image = None
        release_meta = None
        if args.command in ('plan', 'manifest', 'package', 'flash'):
            if getattr(args, 'release_bundle', None) is not None:
                if not args.profile:
                    raise BootError('--release-bundle requires --profile (e.g. --profile sd8)')
                if args.image_manifest is not None:
                    raise BootError('--image-manifest cannot be combined with --release-bundle')
                image, release_meta = load_release_bundle_image(
                    args.release_bundle, args.profile, args.slot, args.sha256)
            else:
                if getattr(args, 'profile', None):
                    raise BootError('--profile requires --release-bundle')
                image = load_image(args.image, args.slot, args.sha256, args.image_manifest)
        if args.command == 'plan':
            result = {**image.manifest(), 'device_opened': False,
                      'data_frames': math.ceil(len(image.data) / CHUNK),
                      'erase_scope': f'APP_{args.slot}_only',
                      'bootloader_modified': False, 'other_application_modified': False}
        elif args.command in ('manifest', 'package'):
            result = image.manifest()
            if args.output.resolve() == args.image.resolve():
                raise BootError('manifest output must differ from the input image')
            _write_manifest(args.output, image)
        else:
            if not all(math.isfinite(t) and 0 < t <= 600 for t in (args.timeout, args.erase_timeout)):
                raise BootError('timeouts must be finite and in (0, 600] seconds')
            if not 1000 <= args.lease_ms <= 600000:
                raise BootError('maintenance lease must be in 1000..600000 milliseconds')
            if not 0 <= args.retries <= 8:
                raise BootError('retries must be in 0..8')
            if args.direct_enter and args.maintenance_socket:
                raise BootError('--direct-enter requires a released direct UART, not --maintenance-socket')
            if args.already_in_boot and not args.maintenance_socket:
                raise BootError('--already-in-boot requires --maintenance-socket')

            if args.app_baud is not None and not args.direct_enter:
                raise BootError('--app-baud requires --direct-enter')
            for baud in (args.baud, args.app_baud):
                if baud is not None and (baud <= 0 or getattr(termios, 'B' + str(baud), None) is None):
                    raise BootError(f'unsupported serial baud {baud}')

            def operate(device, app_baud=None, overall_deadline=None):
                initial_baud = app_baud if args.direct_enter else args.baud
                with SerialTransport(device, initial_baud) as serial:
                    if args.direct_enter:
                        from app_boot_wire import enter_bootloader
                        enter_bootloader(serial, timeout_s=min(args.timeout, 30.0), expected_baud=initial_baud)
                        if serial.baud != args.baud:
                            serial.set_baud(args.baud)
                    client = BootClient(serial, args.timeout, args.erase_timeout, overall_deadline, args.retries)
                    if args.command == 'info':
                        result = client.info()
                    elif args.command == 'run':
                        result = client.run(args.slot)
                    elif args.command == 'abort':
                        result = client.abort()
                    else:
                        result = client.flash(image, abort_incomplete=args.abort_incomplete)
                    result['device'] = device
                    return result

            if args.maintenance_socket:
                if args.lease_ms < int((args.erase_timeout + 30 + args.timeout + 5) * 1000):
                    raise BootError('maintenance lease is shorter than erase/commit deadlines')
                operation = 'acquire_bootloader' if args.already_in_boot else 'enter'
                with MaintenanceLease(args.maintenance_socket, args.timeout, args.lease_ms, operation) as lease:
                    if args.device is not None and args.device != lease.ready['device']:
                        raise BootError('--device differs from native-owner released UART')
                    result = operate(lease.ready['device'], lease.ready['baud'], lease.deadline)
                    result['owner_uart_baud'] = lease.ready['baud']
                    result['app_baud'] = lease.ready['baud'] if operation == 'enter' else None
                    result['maintenance_operation'] = operation
            else:
                device = args.device if args.device is not None else DEFAULT_DEVICE
                result = operate(device, args.app_baud or args.baud)
        if release_meta is not None:
            result.update(release_meta)
        if args.command in ('info', 'flash', 'run', 'abort'):
            result['boot_baud'] = args.baud
            if args.direct_enter:
                result['app_baud'] = args.app_baud or args.baud
        print(json.dumps(result, indent=2, sort_keys=True))
        return 0
    except (BootError, OSError, ValueError, struct.error) as exc:
        print(f'h743_boot_cli: {exc}', file=sys.stderr)
        return 1


if __name__ == '__main__':
    raise SystemExit(main())
