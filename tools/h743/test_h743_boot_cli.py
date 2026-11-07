"""Offline H7BL host verification: real PTY/termios, no physical device access."""
import contextlib
import hashlib
import io
import json
import os
from pathlib import Path
import select
import shutil
import socket
import struct
import subprocess
import sys
import tempfile
import threading
import termios
import time
import tty
import unittest
from unittest import mock

import h743_boot_cli as boot
import app_boot_wire as appwire


def reference_crc(data):
    result = 0xFFFFFFFF
    for byte in data:
        result ^= byte
        for _ in range(8):
            result = result >> 1 ^ (0x82F63B78 if result & 1 else 0)
    return result ^ 0xFFFFFFFF


def image_bytes(slot='B', length=673):
    origin = boot.SLOTS[slot][1]
    return struct.pack('<II', 0x24080000, origin + 9) + bytes(i % 251 for i in range(length - 8))


class Device:
    """Independent bounded H7BL peer; does not use the production frame decoder."""
    def __init__(self, failure=None):
        self.master, self.slave = os.openpty()
        self.path = os.ttyname(self.slave)
        self.failure = failure
        self.stop = threading.Event()
        self.errors = []
        self.commands = []
        self.slot_data = {1: bytearray(b'A-prior-image'), 2: bytearray(b'B-prior-image')}
        self.valid = {1: True, 2: True}
        self.executed = None
        self.session = 0x1ABC2345
        self.expected_seq = 1
        self.active_slot = 0
        self.receiving = self.faulted = self.run_pending = False
        self.thread = threading.Thread(target=self.serve)

    def __enter__(self):
        self.thread.start()
        return self

    def __exit__(self, *_):
        self.stop.set()
        self.thread.join(timeout=2)
        os.close(self.master)
        os.close(self.slave)
        if self.thread.is_alive():
            raise AssertionError('PTY peer did not terminate')
        if self.errors:
            raise AssertionError(self.errors)

    def reply(self, op, slot, seq, status=0, payload=b''):
        session = self.session + (self.failure == 'session' and op == boot.DATA)
        if self.failure == 'sequence' and op == boot.BEGIN:
            seq += 1
        raw = struct.pack('<4sBBBBIHHI', b'H7BL', 1, op | 0x80, slot,
                          status, seq, len(payload), 0, session) + payload
        raw += struct.pack('<I', reference_crc(raw))
        if self.failure == 'crc' and op == boot.DATA:
            raw = raw[:-1] + bytes([raw[-1] ^ 128])
        # Deliberately divide frames across arbitrary OS reads.
        os.write(self.master, raw[:3])
        os.write(self.master, raw[3:19])
        os.write(self.master, raw[19:])

    def command(self, raw):
        magic, version, op, slot, status, seq, length, reserved, session = struct.unpack_from('<4sBBBBIHHI', raw)
        assert magic == b'H7BL' and version == 1 and reserved == status == 0
        assert length <= 256 and reference_crc(raw[:-4]) == struct.unpack_from('<I', raw, len(raw) - 4)[0]
        payload = raw[20:-4]
        self.commands.append((op, slot, payload))
        if op == boot.INFO:
            assert slot == seq == session == 0 and not payload
            a, b = boot.SLOTS['A'], boot.SLOTS['B']
            flags = int(self.receiving) | (int(self.faulted) << 1) | (int(self.run_pending) << 2)
            self.reply(op, slot, seq, payload=struct.pack('<11I', 1, self.session,
                       a[1], a[2], b[1], b[2], 224, self.expected_seq, flags,
                       self.active_slot, len(self.slot_data[self.active_slot]) if self.active_slot else 0))
            return
        assert session == self.session and seq == self.expected_seq
        assert slot == 0 if op == boot.ABORT else slot in (1, 2)
        self.expected_seq += 1
        if op == boot.BEGIN:
            assert len(payload) == 8
            self.length, self.crc = struct.unpack('<II', payload)
            self.active_slot = slot
            self.valid[slot] = False
            self.slot_data[slot] = bytearray()
            self.receiving = True
        elif op == boot.DATA:
            assert slot == self.active_slot and len(payload) <= 228
            offset = struct.unpack_from('<I', payload)[0]
            block = payload[4:]
            assert offset == len(self.slot_data[slot]) and offset % 32 == 0
            assert block and (len(block) % 32 == 0 or offset + len(block) == self.length)
            self.slot_data[slot].extend(block)
            if self.failure == 'timeout':
                return
        elif op == boot.COMMIT:
            assert not payload and slot == self.active_slot
            assert len(self.slot_data[slot]) == self.length
            if self.failure == 'readback':
                self.faulted = True
                self.reply(op, slot, seq, status=9)
                return
            assert reference_crc(self.slot_data[slot]) == self.crc
            self.valid[slot] = True
            self.receiving = False
        elif op == boot.RUN:
            assert not payload
            if not self.valid[slot]:
                self.reply(op, slot, seq, status=11)
                return
            self.executed = slot
            self.run_pending = True
        elif op == boot.ABORT:
            assert not payload
            self.receiving = self.faulted = self.run_pending = False
            self.active_slot = 0
        else:
            raise AssertionError('unknown opcode')
        self.reply(op, slot, seq)

    def serve(self):
        pending = bytearray()
        try:
            while not self.stop.is_set():
                readable, _, _ = select.select([self.master], [], [], 0.02)
                if not readable:
                    continue
                pending.extend(os.read(self.master, 280))
                while len(pending) >= 20:
                    size = 24 + struct.unpack_from('<H', pending, 12)[0]
                    assert size <= 280
                    if len(pending) < size:
                        break
                    raw = bytes(pending[:size])
                    del pending[:size]
                    self.command(raw)
        except BaseException as exc:
            self.errors.append(repr(exc))


class CodecTests(unittest.TestCase):
    def test_crc_known_answer_and_incremental(self):
        self.assertEqual(boot.crc32c(b'123456789'), 0xE3069283)
        self.assertEqual(boot.crc32c(b'456789', boot.crc32c(b'123')), 0xE3069283)
        self.assertEqual(boot.crc32c(bytes(range(256))), reference_crc(bytes(range(256))))

    def test_bytewise_noise_crc_recovery_is_bounded(self):
        frame = boot.Frame(0x81, session=17, payload=b'hello')
        raw = boot.encode(frame)
        bad = bytearray(raw)
        bad[-1] ^= 1
        parser = boot.Framer()
        result = []
        for byte in b'x' * 5000 + bytes(bad) + raw:
            result += parser.feed(bytes([byte]))
            self.assertLessEqual(len(parser.buffer), boot.MAX_FRAME)
        self.assertEqual(result, [frame])
        self.assertEqual(parser.rejected, 1)

    def test_reserved_and_oversize_rejected(self):
        raw = bytearray(boot.encode(boot.Frame(1)))
        raw[14] = 1
        with self.assertRaises(boot.BootError):
            boot.decode(raw)
        with self.assertRaises(boot.BootError):
            boot.encode(boot.Frame(1, payload=bytes(257)))


class ImageTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.path = Path(self.temp.name) / 'image.bin'
        self.path.write_bytes(image_bytes())

    def test_plan_and_sidecar_do_not_open_serial(self):
        sidecar = self.path.with_suffix('.image.json')
        with mock.patch.object(boot, 'SerialTransport', side_effect=AssertionError('device opened')):
            with contextlib.redirect_stdout(io.StringIO()) as output:
                self.assertEqual(boot.main(['plan', '--slot', 'B', '--image', str(self.path)]), 0)
            self.assertFalse(json.loads(output.getvalue())['device_opened'])
            for _ in range(2):
                with contextlib.redirect_stdout(io.StringIO()):
                    self.assertEqual(boot.main(['package', '--slot', 'B', '--image', str(self.path),
                                                '--output', str(sidecar)]), 0)
        image = boot.load_image(self.path, 'B', manifest_path=sidecar)
        self.assertEqual(image.sha256, hashlib.sha256(self.path.read_bytes()).hexdigest())
        data = json.loads(sidecar.read_text())
        data['slot'] = 'A'
        sidecar.write_text(json.dumps(data))
        with self.assertRaisesRegex(boot.BootError, 'manifest'):
            boot.load_image(self.path, 'B', manifest_path=sidecar)

    def test_wrong_slot_vector_size_hash_rejected_before_device(self):
        with mock.patch.object(boot, 'SerialTransport', side_effect=AssertionError('device opened')):
            with contextlib.redirect_stderr(io.StringIO()):
                self.assertEqual(boot.main(['flash', '--slot', 'A', '--image', str(self.path),
                                            '--device', '/not/a/device']), 1)
        with self.assertRaisesRegex(boot.BootError, 'SHA256'):
            boot.load_image(self.path, 'B', expected_sha256='0' * 64)
        for msp, reset in ((0x24080001, 0x081C0009), (0x08000000, 0x081C0009),
                           (0x38000000, 0x081C0009), (0x24080000, 0x081C0001),
                           (0x24080000, 0x081C0008), (0x24080000, 0x081CFFFF)):
            self.path.write_bytes(struct.pack('<II', msp, reset) + bytes(24))
            with self.assertRaises(boot.BootError):
                boot.load_image(self.path, 'B')
        self.path.write_bytes(bytes(boot.SLOTS['B'][2] + 1))
        with self.assertRaisesRegex(boot.BootError, '8..'):
            boot.load_image(self.path, 'B')

    def test_manifest_never_deletes_existing_temporary_or_image(self):
        output = self.path.with_suffix('.image.json')
        temporary = output.with_name(output.name + f'.{os.getpid()}.tmp')
        temporary.write_text('preserve existing user work')
        image = boot.load_image(self.path, 'B')
        with self.assertRaises(FileExistsError):
            boot._write_manifest(output, image)
        self.assertEqual(temporary.read_text(), 'preserve existing user work')
        before = self.path.read_bytes()
        with contextlib.redirect_stderr(io.StringIO()):
            self.assertEqual(boot.main(['package', '--slot', 'B', '--image', str(self.path),
                                        '--output', str(self.path)]), 1)
        self.assertEqual(self.path.read_bytes(), before)


class PtyTests(unittest.TestCase):
    def make_image(self, slot='B', length=673):
        raw = image_bytes(slot, length)
        return boot.Image(slot, raw, hashlib.sha256(raw).hexdigest(), boot.crc32c(raw),
                          *struct.unpack_from('<II', raw))

    def test_real_pty_flash_b_preserves_a_and_uses_last_partial_chunk(self):
        image = self.make_image()
        with Device() as peer:
            with boot.SerialTransport(peer.path) as serial:
                client = boot.BootClient(serial, timeout=0.3, erase_timeout=0.3)
                result = client.flash(image)
            self.assertTrue(result['commit_acknowledged'])
            self.assertFalse(result['application_running_verified'])
            self.assertEqual(peer.slot_data[2], image.data)
            self.assertEqual(peer.slot_data[1], b'A-prior-image')
            self.assertEqual(peer.executed, 2)
            self.assertEqual([op for op, _, _ in peer.commands], [1, 2, 3, 3, 3, 3, 4, 5])
            self.assertEqual(peer.commands[-3][2][4:], image.data[-1:])

    def test_real_pty_flash_a_and_run(self):
        for slot, sid in (('A', 1), ('B', 2)):
            with self.subTest(slot=slot), Device() as peer:
                with boot.SerialTransport(peer.path) as serial:
                    client = boot.BootClient(serial, timeout=0.3)
                    result = client.run(slot)
                self.assertEqual(result['requested_execution_slot'], slot)
                self.assertEqual(peer.executed, sid)
        with Device() as peer:
            with boot.SerialTransport(peer.path) as serial:
                boot.BootClient(serial, timeout=0.3).flash(self.make_image('A', 448))
            self.assertEqual(peer.executed, 1)
            self.assertEqual(peer.slot_data[2], b'B-prior-image')

    def test_corrupt_or_false_ack_timeout_never_advances_or_commits(self):
        for failure in ('sequence', 'session', 'crc', 'timeout', 'readback'):
            with self.subTest(failure=failure), Device(failure) as peer:
                with boot.SerialTransport(peer.path) as serial:
                    client = boot.BootClient(serial, timeout=0.08, retries=0)
                    with self.assertRaises(boot.BootError):
                        client.flash(self.make_image())
                    before = len(peer.commands)
                    with self.assertRaisesRegex(boot.BootError, 'retired'):
                        client.run('A')
                    self.assertEqual(len(peer.commands), before)
                self.assertEqual(peer.slot_data[1], b'A-prior-image')
                self.assertFalse(peer.valid[2])
                self.assertIsNone(peer.executed)
                ops = [op for op, _, _ in peer.commands]
                self.assertEqual(ops.count(boot.BEGIN), 1)
                if failure != 'readback':
                    self.assertNotIn(boot.COMMIT, ops)
                    self.assertLessEqual(ops.count(boot.DATA), 1)

    def test_overall_deadline_prevents_late_command(self):
        class Unused:
            def write_all(self, *_):
                raise AssertionError('late write')
        client = boot.BootClient(Unused(), overall_deadline=time.monotonic() - 1)
        client.session = 17
        with self.assertRaisesRegex(boot.BootError, 'overall'):
            client.run('B')

    def test_serial_exclusivity(self):
        with Device() as peer:
            with boot.SerialTransport(peer.path):
                with self.assertRaises(boot.BootError):
                    with boot.SerialTransport(peer.path):
                        self.fail('second serial open succeeded')


class MaintenanceTests(unittest.TestCase):
    def test_release_same_socket_even_when_flash_fails(self):
        for fail, baud in ((False, 460800), (False, 1000000), (True, 460800)):
            with self.subTest(fail=fail, baud=baud), tempfile.TemporaryDirectory() as directory:
                path = str(Path(directory) / 'maintenance.sock')
                listener = socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET)
                listener.bind(path)
                listener.listen(1)
                messages, errors = [], []

                def owner():
                    try:
                        connection, _ = listener.accept()
                        with connection:
                            request = json.loads(connection.recv(4096))
                            messages.append(request)
                            connection.send(json.dumps({'op': 'ready', 'token': request['token'],
                                                        'device': '/dev/mock', 'baud': baud,
                                                        'lease_ms': request['lease_ms']}).encode())
                            request = json.loads(connection.recv(4096))
                            messages.append(request)
                            connection.send(b'{"op":"released"}')
                    except BaseException as exc:
                        errors.append(repr(exc))

                thread = threading.Thread(target=owner)
                thread.start()
                try:
                    with self.assertRaises(boot.BootError) if fail else contextlib.nullcontext():
                        with boot.MaintenanceLease(path, timeout=0.5) as lease:
                            self.assertEqual(lease.ready['device'], '/dev/mock')
                            if fail:
                                raise boot.BootError('simulated UART failure')
                finally:
                    thread.join(2)
                    listener.close()
                self.assertFalse(thread.is_alive())
                self.assertFalse(errors, errors)
                self.assertEqual([m['op'] for m in messages], ['enter', 'release'])
                self.assertEqual(messages[0]['token'], messages[1]['token'])


class DirectEntryTests(unittest.TestCase):
    def test_cli_direct_app_protobuf_handshake_then_flash_b(self):
        class AppDevice(Device):
            def __init__(self, app_baud):
                super().__init__()
                tty.setraw(self.slave)
                self.app_baud = app_baud
                self.entered = False
                self.app_resync = True

            def serve(self):
                pending = bytearray()
                boot_nonce = bytes(range(1, 17))
                def varint(value):
                    data = bytearray()
                    while value > 127:
                        data.append((value & 127) | 128)
                        value >>= 7
                    return bytes(data) + bytes([value])
                hello = (b'\x08\x01\x12\x0c' + b'U' * 12 + b'\x1a\x04test\x20' +
                         varint(self.app_baud) + b'\x28\xc0\x84\x3d\x30\x00\x38\x00\x40\x00')
                header = struct.pack('<BB16sIQ', 3, 1, boot_nonce, 1, 0)
                hello_frame = appwire.cobs_encode(header + hello + struct.pack('<I', reference_crc(header + hello)))
                try:
                    while not self.stop.is_set():
                        if not self.entered:
                            os.write(self.master, hello_frame)
                        readable, _, _ = select.select([self.master], [], [], 0.02)
                        if not readable:
                            continue
                        pending.extend(os.read(self.master, 280))
                        if not self.entered:
                            if self.app_resync:
                                if 0 not in pending:
                                    continue
                                del pending[:pending.index(0) + 1]
                                self.app_resync = False
                            if 0 not in pending:
                                continue
                            end = pending.index(0)
                            packet = bytes(pending[:end])
                            del pending[:end + 1]
                            kind, identity, sequence, payload = appwire.decode_frame(packet)
                            assert kind == 249 and identity == boot_nonce and sequence == 1
                            nonce = appwire.fields(payload, {1: 2})[1]
                            assert len(nonce) == 16
                            header = struct.pack('<BB16sI', 3, 250, boot_nonce, sequence)
                            response = header + b'\x0a\x10' + nonce + b'\x10\x00'
                            os.write(self.master, appwire.cobs_encode(response + struct.pack('<I', reference_crc(response))))
                            self.entered = True
                        while len(pending) >= 20:
                            size = 24 + struct.unpack_from('<H', pending, 12)[0]
                            assert size <= 280
                            if len(pending) < size:
                                break
                            raw = bytes(pending[:size])
                            del pending[:size]
                            self.command(raw)
                except BaseException as exc:
                    self.errors.append(repr(exc))

        for app_baud in (460800, 1000000):
            with self.subTest(app_baud=app_baud), tempfile.TemporaryDirectory() as directory, AppDevice(app_baud) as peer:
                image = Path(directory) / 'b.bin'
                image.write_bytes(image_bytes())
                with contextlib.redirect_stdout(io.StringIO()) as output:
                    self.assertEqual(boot.main(['flash', '--slot', 'B', '--image', str(image),
                                                '--device', peer.path, '--direct-enter',
                                                '--app-baud', str(app_baud), '--timeout', '0.5']), 0)
                self.assertTrue(peer.entered)
                result = json.loads(output.getvalue())
                self.assertTrue(result['commit_acknowledged'])
                self.assertEqual(result['boot_baud'], 460800)
                self.assertEqual(result['app_baud'], app_baud)
                self.assertEqual(termios.tcgetattr(peer.slave)[4:6], [termios.B460800] * 2)
                self.assertEqual(peer.executed, 2)


class ProductionRustCoreTests(unittest.TestCase):
    """CLI transport -> real PTY -> the actual Rust Boot parser/core."""
    @classmethod
    def setUpClass(cls):
        provided = os.environ.get('H743_BOOT_PTY_PEER')
        if provided:
            cls.binary = Path(provided).resolve()
            if not cls.binary.is_file():
                raise AssertionError('H743_BOOT_PTY_PEER does not name a built Rust peer')
            return
        project = Path(__file__).resolve().parents[2]
        repository = project.parent
        cargo_home = repository / '.runtime/toolchains/cargo'
        cargo = cargo_home / 'bin/cargo'
        env = dict(os.environ)
        if cargo.is_file():
            env.update(CARGO_HOME=str(cargo_home),
                       RUSTUP_HOME=str(repository / '.runtime/toolchains/rustup'))
            env['PATH'] = str(cargo_home / 'bin') + os.pathsep + env.get('PATH', '')
        else:
            selected = shutil.which('cargo')
            if not selected:
                raise unittest.SkipTest('pinned Rust host toolchain unavailable')
            cargo = Path(selected)
        import platform
        machine = platform.machine()
        targets = {'aarch64': 'aarch64-unknown-linux-gnu', 'x86_64': 'x86_64-unknown-linux-gnu'}
        if machine not in targets:
            raise unittest.SkipTest('unsupported Linux host architecture for PTY peer')
        target = targets[machine]
        output = repository / '.runtime/build/h743-boot-cli-tests'
        env['CARGO_TARGET_DIR'] = str(output)
        built = subprocess.run([str(cargo), 'build', '--locked', '--target', target,
                                '-p', 'h743-boot-contract', '--example', 'boot_pty_peer'],
                               cwd=project / 'rust', env=env,
                               capture_output=True, text=True)
        if built.returncode:
            raise AssertionError('production Rust PTY peer build failed:\n' + built.stdout + built.stderr)
        cls.binary = output / target / 'debug/examples/boot_pty_peer'

    @contextlib.contextmanager
    def peer(self, directory, failure=None):
        report = Path(directory) / 'report.json'
        master, slave = os.openpty()
        path = os.ttyname(slave)
        args = [str(self.binary), str(report)] + ([failure] if failure else [])
        process = subprocess.Popen(args, stdin=master, stdout=master, stderr=subprocess.PIPE)
        os.close(master)
        try:
            deadline = time.monotonic() + 3
            while not report.exists():
                self.assertIsNone(process.poll(), 'production Rust peer terminated before ready')
                if time.monotonic() >= deadline:
                    self.fail('production Rust peer startup timed out')
                time.sleep(0.005)
            yield path, report
        finally:
            if process.poll() is None:
                process.terminate()
            _, error = process.communicate(timeout=3)
            os.close(slave)
            self.assertIn(process.returncode, (0, -15), error.decode())
            self.assertFalse(error, error.decode())

    def test_flash_b_against_production_rust_commit_manifest_and_preserve_a(self):
        with tempfile.TemporaryDirectory() as directory:
            raw = image_bytes('B', 899)
            image = boot.Image('B', raw, hashlib.sha256(raw).hexdigest(), boot.crc32c(raw),
                               *struct.unpack_from('<II', raw))
            with self.peer(directory) as (path, report):
                with boot.SerialTransport(path) as serial:
                    result = boot.BootClient(serial, timeout=2).flash(image)
                state = json.loads(report.read_text())
            self.assertTrue(result['commit_acknowledged'])
            self.assertTrue(state['a_valid'])
            self.assertTrue(state['b_valid'])
            self.assertEqual(state['a_before'], state['a_after'])
            self.assertEqual(state['erase_a'], 0)
            self.assertEqual(state['program_a'], 0)
            self.assertEqual(state['erase_b'], 2)
            self.assertEqual(state['begin'], 1)
            self.assertEqual(state['data'], 5)
            self.assertEqual(state['commit'], 1)
            self.assertEqual(state['run_slot'], 2)

    def test_production_rust_errors_cannot_commit_or_destroy_a(self):
        for failure in ('timeout', 'crc', 'readback', 'erase', 'program'):
            with self.subTest(failure=failure), tempfile.TemporaryDirectory() as directory:
                raw = image_bytes('B', 448)
                image = boot.Image('B', raw, hashlib.sha256(raw).hexdigest(), boot.crc32c(raw),
                                   *struct.unpack_from('<II', raw))
                with self.peer(directory, failure) as (path, report):
                    with boot.SerialTransport(path) as serial:
                        with self.assertRaises(boot.BootError):
                            boot.BootClient(serial, timeout=0.3, retries=0).flash(image)
                    state = json.loads(report.read_text())
                self.assertTrue(state['a_valid'])
                self.assertEqual(state['a_before'], state['a_after'])
                self.assertFalse(state['b_valid'])
                self.assertEqual(state['erase_a'], 0)
                self.assertEqual(state['program_a'], 0)
                self.assertEqual(state['run_slot'], 0)
                self.assertEqual(state['begin'], 1)
                if failure != 'readback':
                    self.assertEqual(state['commit'], 0)

    def test_info_does_not_reset_live_command_sequence(self):
        with tempfile.TemporaryDirectory() as directory:
            raw = image_bytes('B', 64)
            with self.peer(directory) as (path, _):
                with boot.SerialTransport(path) as serial:
                    client = boot.BootClient(serial, timeout=2)
                    client.info()
                    client._exchange(boot.BEGIN, 2, struct.pack('<II', len(raw), boot.crc32c(raw)))
                    client.info()  # read-only INFO must not consume/reset DATA sequence.
                    client._exchange(boot.DATA, 2, struct.pack('<I', 0) + raw)
                    client._exchange(boot.COMMIT, 2)

    def test_production_rust_retries_same_frame_without_duplicate_flashword(self):
        for failure in ('drop-once', 'begin-drop-once', 'commit-drop-once', 'crc-once', 'duplicate'):
            with self.subTest(failure=failure), tempfile.TemporaryDirectory() as directory:
                raw = image_bytes('B', 449)
                image = boot.Image('B', raw, hashlib.sha256(raw).hexdigest(), boot.crc32c(raw),
                                   *struct.unpack_from('<II', raw))
                with self.peer(directory, failure) as (path, report):
                    with boot.SerialTransport(path) as serial:
                        client = boot.BootClient(serial, timeout=0.2, erase_timeout=0.2, commit_timeout=0.2)
                        result = client.flash(image)
                    state = json.loads(report.read_text())
                self.assertTrue(result['commit_acknowledged'])
                self.assertTrue(state['b_valid'])
                self.assertEqual(state['run_slot'], 2)
                self.assertEqual(state['erase_b'], 2)
                self.assertEqual(state['program_b'], 16)  # ceil449/32 + one manifest
                self.assertEqual(state['a_before'], state['a_after'])
                self.assertEqual(client.retransmissions, 0 if failure == 'duplicate' else 1)

    def test_corrupt_host_data_gets_explicit_crc_retry_without_offset_skip(self):
        class CorruptingWire:
            def __init__(self, serial, always=False):
                self.serial, self.always, self.corrupted = serial, always, False
                self.data_attempts = []

            def read(self, deadline):
                return self.serial.read(deadline)

            def write_all(self, data, deadline):
                frame = boot.decode(data)
                if frame.opcode == boot.DATA:
                    self.data_attempts.append(data)
                    if self.always or not self.corrupted:
                        self.corrupted = True
                        data = data[:-1] + bytes([data[-1] ^ 1])
                self.serial.write_all(data, deadline)

        for exhausted in (False, True):
            with self.subTest(exhausted=exhausted), tempfile.TemporaryDirectory() as directory:
                raw = image_bytes('B', 448)
                image = boot.Image('B', raw, hashlib.sha256(raw).hexdigest(), boot.crc32c(raw),
                                   *struct.unpack_from('<II', raw))
                with self.peer(directory) as (path, report):
                    with boot.SerialTransport(path) as serial:
                        link = CorruptingWire(serial, exhausted)
                        client = boot.BootClient(link, timeout=0.3, retries=3)
                        if exhausted:
                            with self.assertRaisesRegex(boot.BootError, 'budget exhausted'):
                                client.flash(image)
                        else:
                            result = client.flash(image)
                            self.assertTrue(result['run_acknowledged'])
                    state = json.loads(report.read_text())
                self.assertEqual(link.data_attempts[0], link.data_attempts[1])
                self.assertEqual(state['a_before'], state['a_after'])
                self.assertEqual(state['erase_b'], 2)
                if exhausted:
                    self.assertEqual(state['crc_rejects'], 4)
                    self.assertEqual(state['data'], 0)
                    self.assertEqual(state['program_b'], 0)
                    self.assertEqual(state['commit'], 0)
                    self.assertFalse(state['b_valid'])
                else:
                    self.assertEqual(client.retransmissions, 1)
                    self.assertEqual(state['crc_rejects'], 1)
                    self.assertEqual(state['data'], 2)
                    self.assertEqual(state['run_slot'], 2)

    def test_fixed_async_boot_fail_is_recorded_before_info_ack(self):
        with tempfile.TemporaryDirectory() as directory:
            with self.peer(directory, 'boot-fail') as (path, _):
                with boot.SerialTransport(path) as serial:
                    result = boot.BootClient(serial, timeout=0.3).info()
                self.assertEqual(result['boot_fail_reports'], 1)

    @staticmethod
    def cli(path, *arguments):
        return subprocess.run([sys.executable, str(Path(__file__).with_name('h743_boot_cli.py')),
                               *arguments, '--device', path, '--timeout', '0.5'],
                              capture_output=True, text=True, timeout=8)

    @staticmethod
    def partial_b(serial, length=448):
        raw = image_bytes('B', length)
        client = boot.BootClient(serial, timeout=0.5)
        state = client.info()
        client._exchange(boot.BEGIN, 2, struct.pack('<II', len(raw), boot.crc32c(raw)))
        client._exchange(boot.DATA, 2, struct.pack('<I', 0) + raw[:224])
        return client, raw, state['session']

    def test_new_cli_process_refuses_incomplete_then_explicitly_aborts_and_reflashes(self):
        with tempfile.TemporaryDirectory() as directory:
            image = Path(directory) / 'b.bin'
            with self.peer(directory) as (path, report):
                with boot.SerialTransport(path) as serial:
                    _, raw, session = self.partial_b(serial)
                image.write_bytes(raw)
                first_state = json.loads(report.read_text())
                self.assertEqual(first_state['next_sequence'], 3)
                self.assertEqual(first_state['offset'], 224)

                refused = self.cli(path, 'flash', '--slot', 'B', '--image', str(image))
                self.assertEqual(refused.returncode, 1, refused.stderr)
                self.assertIn('explicit abort', refused.stderr)
                state = json.loads(report.read_text())
                self.assertEqual(state['begin'], first_state['begin'])
                self.assertEqual(state['erase_b'], first_state['erase_b'])
                self.assertEqual(state['next_sequence'], 3)

                result = self.cli(path, 'flash', '--slot', 'B', '--image', str(image), '--abort-incomplete')
                self.assertEqual(result.returncode, 0, result.stderr)
                self.assertTrue(json.loads(result.stdout)['commit_acknowledged'])
                state = json.loads(report.read_text())
                self.assertEqual(state['abort'], 1)
                self.assertEqual(state['erase_b'], 4)
                self.assertEqual(state['program_b'], 22)  # 7 interrupted +14 image +1 manifest
                self.assertTrue(state['a_valid'])
                self.assertTrue(state['b_valid'])
                self.assertEqual(state['a_before'], state['a_after'])
                with boot.SerialTransport(path) as serial:
                    self.assertEqual(boot.BootClient(serial).info()['session'], session)

    def test_partial_b_abort_command_then_run_intact_a_from_new_processes(self):
        with tempfile.TemporaryDirectory() as directory:
            with self.peer(directory) as (path, report):
                with boot.SerialTransport(path) as serial:
                    self.partial_b(serial)
                before = json.loads(report.read_text())
                result = self.cli(path, 'abort')
                self.assertEqual(result.returncode, 0, result.stderr)
                self.assertFalse(json.loads(result.stdout)['flash_modified'])
                aborted = json.loads(report.read_text())
                self.assertEqual(aborted['erase_b'], before['erase_b'])
                self.assertEqual(aborted['program_b'], before['program_b'])
                self.assertEqual(aborted['selected'], 0)
                self.assertFalse(aborted['receiving'])
                result = self.cli(path, 'run', '--slot', 'A')
                self.assertEqual(result.returncode, 0, result.stderr)
                state = json.loads(report.read_text())
                self.assertEqual(state['run_slot'], 1)
                self.assertTrue(state['a_valid'])
                self.assertFalse(state['b_valid'])
                self.assertEqual(state['a_before'], state['a_after'])

    def test_reconnect_after_commit_runs_valid_b_without_reflash(self):
        with tempfile.TemporaryDirectory() as directory:
            raw = image_bytes('B', 64)
            with self.peer(directory) as (path, report):
                with boot.SerialTransport(path) as serial:
                    client = boot.BootClient(serial)
                    client.info()
                    client._exchange(boot.BEGIN, 2, struct.pack('<II', len(raw), boot.crc32c(raw)))
                    client._exchange(boot.DATA, 2, struct.pack('<I', 0) + raw)
                    client._exchange(boot.COMMIT, 2)
                before = json.loads(report.read_text())
                self.assertTrue(before['b_valid'])
                self.assertEqual(before['run_slot'], 0)
                result = self.cli(path, 'run', '--slot', 'B')
                self.assertEqual(result.returncode, 0, result.stderr)
                state = json.loads(report.read_text())
                self.assertEqual(state['run_slot'], 2)
                self.assertEqual(state['erase_b'], before['erase_b'])
                self.assertEqual(state['program_b'], before['program_b'])

    def test_lost_abort_ack_and_old_abort_cannot_cancel_new_transfer(self):
        with tempfile.TemporaryDirectory() as directory:
            with self.peer(directory, 'abort-drop-once') as (path, report):
                with boot.SerialTransport(path) as serial:
                    client, raw, session = self.partial_b(serial)
                    old_abort = boot.Frame(boot.ABORT, sequence=client.sequence + 1, session=session)
                    result = client.abort()
                    self.assertTrue(result['abort_acknowledged'])
                    self.assertEqual(client.retransmissions, 1)
                    after_abort = json.loads(report.read_text())
                    self.assertEqual(after_abort['abort'], 2)  # one accepted request, one cache ACK
                    self.assertEqual(after_abort['next_sequence'], 4)
                    self.assertEqual(after_abort['erase_b'], 2)
                    client._exchange(boot.BEGIN, 2, struct.pack('<II', len(raw), boot.crc32c(raw)))
                    deadline = time.monotonic() + 0.5
                    serial.write_all(boot.encode(old_abort), deadline)
                    parser = boot.Framer()
                    rejected = []
                    while not rejected:
                        rejected += parser.feed(serial.read(deadline))
                    self.assertEqual(rejected[0].status, 3)  # stale sequence, state unchanged
                    state = json.loads(report.read_text())
                    self.assertTrue(state['receiving'])
                    self.assertEqual(state['selected'], 2)
                    self.assertEqual(state['next_sequence'], 5)
                    self.assertEqual(state['offset'], 0)
                    client._exchange(boot.DATA, 2, struct.pack('<I', 0) + raw[:224])
                    client._exchange(boot.DATA, 2, struct.pack('<I', 224) + raw[224:])
                    client._exchange(boot.COMMIT, 2)
                    client._exchange(boot.RUN, 2)
                state = json.loads(report.read_text())
                self.assertTrue(state['b_valid'])
                self.assertEqual(state['run_slot'], 2)
                self.assertEqual(state['a_before'], state['a_after'])

    def test_faulted_b_can_abort_without_flash_then_run_a(self):
        with tempfile.TemporaryDirectory() as directory:
            with self.peer(directory, 'program') as (path, report):
                with boot.SerialTransport(path) as serial:
                    client = boot.BootClient(serial)
                    client.info()
                    raw = image_bytes('B', 32)
                    client._exchange(boot.BEGIN, 2, struct.pack('<II', len(raw), boot.crc32c(raw)))
                    with self.assertRaisesRegex(boot.BootError, 'flash'):
                        client._exchange(boot.DATA, 2, struct.pack('<I', 0) + raw)
                before = json.loads(report.read_text())
                self.assertTrue(before['faulted'])
                result = self.cli(path, 'abort')
                self.assertEqual(result.returncode, 0, result.stderr)
                result = self.cli(path, 'run', '--slot', 'A')
                self.assertEqual(result.returncode, 0, result.stderr)
                state = json.loads(report.read_text())
                self.assertFalse(state['faulted'])
                self.assertEqual(state['run_slot'], 1)
                self.assertEqual(state['erase_b'], before['erase_b'])
                self.assertEqual(state['program_b'], before['program_b'])

    @contextlib.contextmanager
    def maintenance_owner(self, directory, device):
        path = str(Path(directory) / 'recovery-owner.sock')
        listener = socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET)
        listener.bind(path)
        listener.listen(1)
        messages, errors = [], []

        def serve():
            try:
                connection, _ = listener.accept()
                with connection:
                    connection.settimeout(3)
                    request = json.loads(connection.recv(4096))
                    messages.append(request)
                    assert request['op'] == 'acquire_bootloader'
                    connection.send(json.dumps({'op': 'ready', 'token': request['token'],
                                                'mode': 'bootloader', 'application_acknowledged': False,
                                                'device': device, 'baud': 1000000,
                                                'lease_ms': request['lease_ms']}).encode())
                    release = json.loads(connection.recv(4096))
                    messages.append(release)
                    assert release['op'] == 'release' and release['token'] == request['token']
                    connection.send(b'{"op":"released"}')
            except BaseException as exc:
                errors.append(repr(exc))

        thread = threading.Thread(target=serve)
        thread.start()
        try:
            yield path, messages
        finally:
            thread.join(4)
            listener.close()
            Path(path).unlink()
            self.assertFalse(thread.is_alive())
            self.assertFalse(errors, errors)

    def test_maintenance_reacquire_boot_abort_partial_b_then_run_a(self):
        with tempfile.TemporaryDirectory() as directory:
            with self.peer(directory) as (device, report):
                with boot.SerialTransport(device) as serial:
                    self.partial_b(serial)
                for command in (['abort'], ['run', '--slot', 'A']):
                    with self.maintenance_owner(directory, device) as (path, messages):
                        with contextlib.redirect_stdout(io.StringIO()) as output:
                            result = boot.main(command + ['--maintenance-socket', path, '--already-in-boot'])
                        self.assertEqual(result, 0)
                        self.assertEqual([m['op'] for m in messages], ['acquire_bootloader', 'release'])
                    value = json.loads(output.getvalue())
                    self.assertEqual(value['owner_uart_baud'], 1000000)
                    self.assertEqual(value['boot_baud'], 460800)
                    self.assertIsNone(value['app_baud'])
                    self.assertTrue(value.get('abort_acknowledged') or value.get('run_acknowledged'))
                state = json.loads(report.read_text())
                self.assertTrue(state['a_valid'])
                self.assertFalse(state['b_valid'])
                self.assertEqual(state['run_slot'], 1)
                self.assertEqual(state['erase_b'], 2)

    def test_maintenance_reacquire_invalid_a_then_info_and_reflash_a(self):
        with tempfile.TemporaryDirectory() as directory:
            image = Path(directory) / 'a.bin'
            image.write_bytes(image_bytes('A', 64))
            with self.peer(directory, 'a-invalid') as (device, report):
                with self.maintenance_owner(directory, device) as (path, _):
                    with contextlib.redirect_stdout(io.StringIO()) as output:
                        result = boot.main(['info', '--maintenance-socket', path, '--already-in-boot'])
                    self.assertEqual(result, 0)
                    self.assertGreaterEqual(json.loads(output.getvalue())['boot_fail_reports'], 1)
                with self.maintenance_owner(directory, device) as (path, _):
                    with contextlib.redirect_stdout(io.StringIO()):
                        result = boot.main(['flash', '--slot', 'A', '--image', str(image),
                                            '--maintenance-socket', path, '--already-in-boot'])
                    self.assertEqual(result, 0)
                state = json.loads(report.read_text())
                self.assertTrue(state['a_valid'])
                self.assertEqual(state['run_slot'], 1)
                self.assertEqual(state['erase_a'], 13)
                self.assertEqual(state['erase_b'], 0)

    def test_explicit_boot_acquire_wrong_mode_releases_without_app_reset(self):
        with tempfile.TemporaryDirectory() as directory:
            with self.peer(directory, 'silent-info') as (device, report):
                with self.maintenance_owner(directory, device) as (path, messages):
                    with mock.patch.object(appwire, 'enter_bootloader', side_effect=AssertionError('must not send APP reset')):
                        with contextlib.redirect_stderr(io.StringIO()):
                            result = boot.main(['abort', '--maintenance-socket', path, '--already-in-boot',
                                                '--timeout', '0.05', '--retries', '0'])
                    self.assertEqual(result, 1)
                    self.assertEqual([m['op'] for m in messages], ['acquire_bootloader', 'release'])
                state = json.loads(report.read_text())
                self.assertEqual(state['abort'], 0)
                self.assertEqual(state['begin'], 0)
                self.assertEqual(state['erase_a'] + state['erase_b'], 0)

    def test_failed_run_tc_then_info_does_not_execute_pending_intent(self):
        with tempfile.TemporaryDirectory() as directory:
            with self.peer(directory, 'run-tc-fail') as (device, report):
                with boot.SerialTransport(device) as serial:
                    client = boot.BootClient(serial)
                    client.run('A')
                    state = client.info()
                    self.assertTrue(state['run_pending'])
                    self.assertEqual(json.loads(report.read_text())['executed_slot'], 0)
                    with self.assertRaisesRegex(boot.BootError, 'abort'):
                        client.run('A')
                    client.abort()
                    self.assertFalse(client.info()['run_pending'])


if __name__ == '__main__':
    unittest.main()
