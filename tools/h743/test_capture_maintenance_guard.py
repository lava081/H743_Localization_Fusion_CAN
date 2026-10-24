"""Offline boundary tests: no CAN/TCP/HTTP/device/service access."""
import copy
import hashlib
import importlib.util
import json
import os
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

spec = importlib.util.spec_from_file_location('guard', Path(__file__).with_name('capture_maintenance_guard.py'))
guard = importlib.util.module_from_spec(spec)
spec.loader.exec_module(guard)


def checksum(payload):
    value = bytearray(payload)
    value[7] = ((sum(value[:7]) & 255) ^ 255)
    return bytes(value)


def payloads():
    # Actual zero-motion bytes observed by root, plus fault frames with no faults.
    return {0x169: bytes.fromhex('0275300048d3003d'),
            0x7B9: bytes.fromhex('020258000000d3d0'),
            0x140: bytes.fromhex('018813983a00b0e1'),
            0x151: bytes.fromhex('52983a3d88130003'),
            0x201: bytes.fromhex('0375230000788369'),
            0x202: bytes(8), 0x722: bytes.fromhex('030258000000534f'),
            0x731: bytes(8), 0x520: checksum(bytes(8))}


def window():
    return {i: [(n * .05, p) for n in range(61)] for i, p in payloads().items()}


def status():
    p = payloads()
    def row(i):
        return {'availability': 'received', 'dlc': 8, 'last_rx': 100., 'raw_hex': p[i].hex()}
    return {'timestamp': 100.,
            'eps': {'online': True, 'fault_level': 0, 'checksum_valid': True, 'decode_error': None,
                    'status_frame': row(0x201), 'fault_frame': row(0x202),
                    'fault': {'fault_active': False, 'decode_error': None}},
            'seb': {'online': True, 'checksum_valid': True, 'decode_error': None,
                    'status_travel_frame': row(0x722), 'fault_frame': row(0x731),
                    'fault': {'fault_active': False, 'decode_error': None}},
            'motor': {'online': True, 'rpm': 0, 'fault_level': 0, 'decode_error_151': None,
                      'status_151_frame': row(0x151)}}


class FramesTest(unittest.TestCase):
    def test_eps_hold_and_disabled_both_allow_zero_traction(self):
        rows = window()
        result = guard.validate_frames(rows, 0., 3., 0)
        self.assertEqual(result['0x169']['decoded_unique_values'], [(2, 30000)])
        self.assertEqual(result['0x201']['decoded_unique_values'], [(0, 29987)])  # -1.3deg, stable
        p = bytearray(payloads()[0x169]); p[0] = 0
        rows[0x169] = [(t, checksum(p)) for t, _ in rows[0x169]]
        guard.validate_frames(rows, 0., 3., 0)

    def test_every_fault_lane_rejects_one_bad_frame(self):
        for can_id, index, bits in ((0x201, 0, 0x40), (0x722, 0, 0x40),
                                    (0x151, 6, 1), (0x202, 7, 0x80),
                                    (0x731, 3, 0x80), (0x520, 4, 0x20)):
            with self.subTest(can_id=can_id):
                rows = window(); p = bytearray(payloads()[can_id]); p[index] |= bits
                if can_id not in (0x202, 0x731): p = checksum(p)
                rows[can_id][30] = (1.5, bytes(p))
                with self.assertRaises(guard.Reject): guard.validate_frames(rows, 0., 3., 0)

    def test_520_reserved_bits_match_native_mask(self):
        rows = window(); p = bytearray(payloads()[0x520]); p[4] = 0xC0; p[6] = 0xFC
        rows[0x520][30] = (1.5, checksum(p))
        guard.validate_frames(rows, 0., 3., 0)

    def test_nonzero_targets_speed_mode_and_actual_motion_reject(self):
        for can_id, index, value in ((0x169, 2, 0x31), (0x7B9, 2, 0x59),
                                     (0x140, 0, 2), (0x140, 1, 0x89),
                                     (0x140, 3, 0x99), (0x151, 1, 0x99),
                                     (0x722, 2, 0x63), (0x722, 3, 2)):
            with self.subTest(can_id=can_id, index=index):
                rows = window(); p = bytearray(payloads()[can_id]); p[index] = value
                rows[can_id][30] = (1.5, checksum(p))
                with self.assertRaises(guard.Reject): guard.validate_frames(rows, 0., 3., 0)

    def test_steering_range_two_lsb_accept_three_reject(self):
        for delta in (2, 3):
            rows = window(); p = bytearray(payloads()[0x201]); p[2] += delta
            rows[0x201][30] = (1.5, checksum(p))
            if delta == 2: guard.validate_frames(rows, 0., 3., 0)
            else:
                with self.assertRaises(guard.Reject): guard.validate_frames(rows, 0., 3., 0)

    def test_each_id_missing_expired_gapped_or_wrong_checksum_rejects(self):
        for i in guard.IDS:
            for cause in ('missing', 'expired', 'gap', 'leading', 'short'):
                with self.subTest(can_id=i, cause=cause):
                    rows = window()
                    if cause == 'missing': rows[i] = []
                    elif cause == 'expired': rows[i] = rows[i][:10]
                    elif cause == 'gap': rows[i] = rows[i][:10] + rows[i][51:]
                    elif cause == 'leading': rows[i] = rows[i][30:]
                    else: rows[i] = rows[i][:(9 if i in guard.FAST else 2)]
                    with self.assertRaises(guard.Reject): guard.validate_frames(rows, 0., 3., 0)
        rows = window(); p = bytearray(payloads()[0x201]); p[7] ^= 1
        rows[0x201][30] = (1.5, bytes(p))
        with self.assertRaises(guard.Reject): guard.validate_frames(rows, 0., 3., 0)
        with self.assertRaises(guard.Reject): guard.validate_frames(window(), 0., 3., 1)

    def test_native_one_second_fault_freshness_does_not_require_fast_frame_rate(self):
        rows = window()
        for i in set(guard.IDS)-guard.FAST:
            rows[i] = [(t, payloads()[i]) for t in (.3, 1.3, 2.3)]
        result = guard.validate_frames(rows, 0., 3., 0)
        self.assertEqual(result['0x520']['valid_frames'], 3)


class StatusAndClockTest(unittest.TestCase):
    def test_tcp_fault_decode_and_freshness(self):
        guard.validate_status(status(), 100.)
        cases = (('eps', 'fault_level', 1), ('eps', 'decode_error', 'checksum'),
                 ('seb', 'checksum_valid', False), ('motor', 'rpm', 1),
                 ('motor', 'fault_level', 1))
        for group, key, value in cases:
            s = status(); s[group][key] = value
            with self.subTest(group=group, key=key), self.assertRaises(guard.Reject):
                guard.validate_status(s, 100.)
        for group, field in (('eps', 'status_frame'), ('eps', 'fault_frame'),
                              ('seb', 'status_travel_frame'), ('seb', 'fault_frame'),
                              ('motor', 'status_151_frame')):
            s = status(); s[group][field]['last_rx'] = 98.
            with self.subTest(group=group, field=field), self.assertRaises(guard.Reject):
                guard.validate_status(s, 100.)
        for group in ('eps', 'seb'):
            s = status(); s[group]['fault']['fault_active'] = True
            with self.assertRaises(guard.Reject): guard.validate_status(s, 100.)
        # A lying summary cannot hide an EPS202 high-byte fault.
        s = status(); s['eps']['fault_frame']['raw_hex'] = '0000000000000080'
        with self.assertRaises(guard.Reject): guard.validate_status(s, 100.)

    def test_idle_rejects_recording_follow_and_teaching(self):
        s = {'recording': {'state': 'completed'}, 'lane_follow': {'enabled': False, 'eligible_for_control': False}}
        guard.validate_idle(s)
        for phase in ('starting', 'recording', 'stopping', 'saving_mapping'):
            value = copy.deepcopy(s); value['recording']['state'] = phase
            with self.assertRaises(guard.Reject): guard.validate_idle(value)
        for key in ('enabled', 'eligible_for_control'):
            value = copy.deepcopy(s); value['lane_follow'][key] = True
            with self.assertRaises(guard.Reject): guard.validate_idle(value)
        value = copy.deepcopy(s); value['recording']['route'] = {'teaching': True}
        with self.assertRaises(guard.Reject): guard.validate_idle(value)

    def test_clock_steps_and_identity_changes_reject(self):
        guard.validate_clock((100., 10.), (103., 13.))
        for end in ((104., 13.), (102., 13.), (103., 10.)):
            with self.assertRaises(guard.Reject): guard.validate_clock((100., 10.), end)
        with self.assertRaises(guard.Reject): guard.validate_process_pair({'start': 1}, {'start': 2})


class FilesAndProcessTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory(); self.root = Path(self.tmp.name)
        self.proc = self.root / 'proc'; self.proc.mkdir()
        self.expected = {}
        for name in (guard.CONTROL, guard.H743):
            p = self.root / 'install' / name; p.parent.mkdir(parents=True); p.write_bytes(name.encode())
            self.expected[name] = {'exe': str(p), 'sha256': hashlib.sha256(p.read_bytes()).hexdigest()}
        self.make_process(10, guard.CONTROL)

    def tearDown(self): self.tmp.cleanup()

    def make_process(self, pid, name, thread_state='T', reader=False):
        p = self.proc / str(pid); p.mkdir()
        (p / 'exe').symlink_to(self.expected[name]['exe'])
        line = f'{pid} (test process) ' + ' '.join([thread_state] + ['0'] * 18 + ['123'] + ['0'] * 3)
        (p / 'stat').write_text(line)
        (p / 'cgroup').write_text('0::/system.slice/vehicle-bringup.service\n')
        (p / 'fd').mkdir(); (p / 'task' / str(pid)).mkdir(parents=True)
        (p / 'task' / str(pid) / 'stat').write_text(line)
        if reader: (p / 'fd' / '26').symlink_to('/dev/null')
        return p

    def snapshot(self, paused=None):
        return guard.process_snapshot(self.expected, '/dev/null', 'vehicle-bringup.service', paused, self.proc)

    def test_absent_and_exact_all_stopped_reader(self):
        self.assertIsNone(self.snapshot()['paused_reader'])
        self.make_process(20, guard.H743, reader=True)
        snap = self.snapshot(20)
        self.assertTrue(snap['paused_reader']['serial_fd_held_but_reader_stopped'])
        guard.validate_process_pair(snap, self.snapshot(20))

    def test_unpaused_multireader_extra_sender_and_changed_elf(self):
        p = self.make_process(20, guard.H743, thread_state='S', reader=True)
        with self.assertRaises(guard.Reject): self.snapshot(20)
        (p / 'task' / '20' / 'stat').write_text((p / 'stat').read_text().replace(') S', ') T'))
        with self.assertRaises(guard.Reject): self.snapshot()
        self.make_process(30, guard.H743, reader=True)
        with self.assertRaises(guard.Reject): self.snapshot(20)
        self.make_process(40, guard.CONTROL)
        with self.assertRaises(guard.Reject): self.snapshot(20)

    def test_group_boundary_and_changed_native_hash(self):
        self.assertFalse(guard.group_matches('0::/system.slice/vehicle-bringup.service-other', 'vehicle-bringup.service'))
        Path(self.expected[guard.CONTROL]['exe']).write_bytes(b'changed')
        with self.assertRaises(guard.Reject): self.snapshot()

    def test_deleted_executable_cannot_hide_a_live_serial_reader(self):
        self.make_process(20, guard.H743, reader=True)
        other = self.make_process(30, guard.H743, reader=True)
        (other / 'exe').unlink()
        (other / 'exe').symlink_to(self.root / 'deleted_program')
        with self.assertRaises(guard.Reject): self.snapshot(20)
        (other / 'fd' / '26').unlink()
        guard.validate_process_pair(self.snapshot(20), self.snapshot(20))

    def make_stage(self):
        inventory = {name: {'size': Path(row['exe']).stat().st_size, 'sha256': row['sha256']}
                     for name, row in self.expected.items()}
        profile = self.root / 'profile.json'
        profile.write_text(json.dumps({'bind_host': '127.0.0.1', 'status_port': 1,
                                       'can_interface': 'mockcan',
                                       'units': {'bringup': 'vehicle-bringup.service'},
                                       'sensors': {'ins': {'device': '/dev/null'}}}))
        profile.chmod(0o600)
        manifest = self.root / 'install-manifest.json'
        manifest.write_text(json.dumps(inventory))
        plan = self.root / 'private-profile-plan.json'
        plan.write_text(json.dumps({'schema': 'time-pair-private-profile-plan-v1',
                                    'expected_sha256': hashlib.sha256(profile.read_bytes()).hexdigest(),
                                    'expected_bytes': profile.stat().st_size}))
        abi = self.root / 'ABI-PASS.json'
        abi.write_text(json.dumps({'passed': True, 'finalized': True,
                                  'install_manifest': guard.descriptor(manifest),
                                  'private_profile_plan': guard.descriptor(plan)}))
        return abi, guard.descriptor(abi)['sha256'], profile

    def test_abi_profile_and_native_bytes_are_actually_bound(self):
        abi, trusted, profile = self.make_stage()
        guard.load_stage(abi, trusted, profile)
        with self.assertRaises(guard.Reject): guard.load_stage(abi, '0'*64, profile)
        profile.chmod(0o644)
        with self.assertRaises(guard.Reject): guard.load_stage(abi, trusted, profile)
        profile.chmod(0o600); profile.write_bytes(profile.read_bytes()+b' ')
        with self.assertRaises(guard.Reject): guard.load_stage(abi, trusted, profile)

    def test_cli_orchestration_writes_bound_normal_guard_only_after_all_checks(self):
        abi, trusted, profile = self.make_stage()
        out = self.root / 'observation'
        observed = guard.validate_frames(window(), 0., 3., 0)
        args = ['--profile', str(profile), '--abi', str(abi), '--abi-sha256', trusted,
                '--output', str(out), '--execute-observe', '--operator-maintains-parking']
        with patch.object(guard.os, 'geteuid', return_value=0), \
             patch.object(guard, 'process_snapshot', return_value=self.snapshot()), \
             patch.object(guard, 'tcp_status', return_value={'healthy': True}), \
             patch.object(guard, 'idle_http', return_value={'recording_state': 'completed'}), \
             patch.object(guard, 'observe_can', return_value={'frames': observed, 'sample_seconds': 3.}), \
             patch('builtins.print'):
            guard.main(args)
            result = json.loads((out / 'fresh-flash-guard.json').read_bytes())
            self.assertEqual(result['mode'], 'normal_healthy')
            self.assertTrue(result['drive_disabled'])
            self.assertEqual(result['expires_at_unix']-result['observed_at_unix'], 300)
            self.assertEqual(result['passive_safety_evidence'], guard.descriptor(out / 'fresh-passive-safety.json'))
            with self.assertRaises(guard.Reject): guard.main(args)  # Never reuse earlier evidence.
        # Explicit execution is required before any process or network observation.
        with patch.object(guard, 'process_snapshot') as observe:
            with self.assertRaises(guard.Reject): guard.main(args[:-2])
            observe.assert_not_called()

    def test_bounded_inputs_and_new_output_only(self):
        fifo = self.root / 'fifo'; os.mkfifo(fifo)
        with self.assertRaises(guard.Reject): guard.regular(fifo)
        p = self.root / 'report.json'; guard.write_new(p, {'ok': True})
        self.assertEqual(p.stat().st_mode & 0o777, 0o600)
        with self.assertRaises(FileExistsError): guard.write_new(p, {'ok': False})
        with self.assertRaises(guard.Reject): guard.read_json(b'{"x":1,"x":2}')
        with self.assertRaises(guard.Reject): guard.read_json(b'{"x":NaN}')


if __name__ == '__main__':
    unittest.main()
