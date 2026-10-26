#!/usr/bin/env python3
"""Read-only normal_healthy maintenance observation; never sends CAN/control.

Run explicitly as root with --execute-observe and --operator-maintains-parking.
The operator must keep the vehicle parked throughout maintenance. READY/zero is
an observed traction command, not a persistent hardware interlock. EPS mode 2
holds zero steering independently. A <=2 raw-LSB angle range is an observation
tolerance (0.2 degrees), not proof of physically motionless steering.

Only /api/state without a preview query is read. No private profile contents,
HTTP CSRF token, credentials, images or telemetry payloads are saved or printed.
Native command/health definitions: ros2/vehicle_control_native/include/
vehicle_control_native/control.hpp; manual input policy:
ros2/vehicle_runtime/vehicle_runtime/control/manual.py. No control code changes.
"""
import argparse
import hashlib
import http.client
import json
import os
from pathlib import Path
import re
import socket
import stat
import struct
import time
from urllib.parse import urlsplit


class Reject(RuntimeError):
    pass


IDS = (0x169, 0x7B9, 0x140, 0x151, 0x201, 0x202, 0x722, 0x731, 0x520)
FAST = frozenset((0x169, 0x7B9, 0x140, 0x151, 0x201, 0x722))
CONTROL = 'lib/vehicle_control_native/vehicle_control_native'
H743 = 'lib/h743_localization_native/h743_localization_node'
MAX_JSON = 4 * 1024 * 1024


def require(ok, reason):
    if not ok:
        raise Reject(reason)


def sha(data):
    return hashlib.sha256(data).hexdigest()


def read_json(raw):
    require(len(raw) <= MAX_JSON, 'JSON exceeds observation budget')
    def pairs(rows):
        out = {}
        for key, value in rows:
            require(key not in out, 'duplicate JSON key')
            out[key] = value
        return out
    return json.loads(raw, object_pairs_hook=pairs,
                      parse_constant=lambda _: (_ for _ in ()).throw(Reject('nonfinite JSON')))


def regular(path):
    path = Path(path)
    require(path.is_absolute() and path.resolve() == path, 'canonical absolute path required')
    fd = os.open(path, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK)
    try:
        st = os.fstat(fd)
        require(stat.S_ISREG(st.st_mode) and st.st_size <= MAX_JSON, 'invalid regular input')
        with os.fdopen(fd, 'rb', closefd=False) as stream:
            data = stream.read(MAX_JSON + 1)
        require(len(data) <= MAX_JSON, 'input exceeds budget')
        return data
    finally:
        os.close(fd)


def descriptor(path):
    data = Path(path).read_bytes()
    return {'path': str(path), 'sha256': sha(data), 'bytes': len(data)}


def load_stage(abi_path, trusted_sha, profile_path, names=(CONTROL, H743)):
    """Bind only the roles owned by this stage; default retains strict single ABI."""
    raw = regular(abi_path)
    require(re.fullmatch('[0-9a-f]{64}', trusted_sha or '') and sha(raw) == trusted_sha,
            'ABI trusted SHA differs')
    abi = read_json(raw)
    require(abi.get('passed') is True and abi.get('finalized') is True, 'ABI not finalized PASS')
    root = Path(abi_path).parent
    def bound(name, expected):
        row = abi[name]
        require(Path(row['path']) == root / expected, 'ABI descriptor escaped stage')
        data = regular(row['path'])
        require(sha(data) == row['sha256'], 'ABI descriptor hash differs')
        return read_json(data)
    inventory = bound('install_manifest', 'install-manifest.json')
    plan = bound('private_profile_plan', 'private-profile-plan.json')
    profile_raw = regular(profile_path)
    require(plan.get('schema') == 'time-pair-private-profile-plan-v1' and
            sha(profile_raw) == plan.get('expected_sha256') and
            len(profile_raw) == plan.get('expected_bytes'), 'profile differs from ABI')
    require(stat.S_IMODE(Path(profile_path).stat().st_mode) == 0o600, 'profile must be mode 0600')
    expected = {}
    for name in names:
        path = root / 'install' / name
        require(path.resolve() == path and path.is_file(), 'native path is not canonical')
        row = inventory[name]
        data = path.read_bytes()
        require(len(data) == row.get('size', row.get('bytes')) and sha(data) == row['sha256'],
                'native differs from trusted ABI inventory')
        expected[name] = {'exe': str(path), 'sha256': sha(data)}
    return read_json(profile_raw), expected


def split_compatibility(abi_path, trusted_sha):
    """Bound host wire decoder and ROS layouts, not a fusion/firmware acceptance."""
    raw = regular(abi_path)
    require(sha(raw) == trusted_sha, 'ABI changed during role binding')
    abi = read_json(raw)
    root = Path(abi_path).parent
    inventory_path = root / 'install-manifest.json'
    require(Path(abi['install_manifest']['path']) == inventory_path, 'inventory escaped stage')
    inventory_raw = regular(inventory_path)
    require(sha(inventory_raw) == abi['install_manifest']['sha256'], 'inventory changed during role binding')
    inventory = read_json(inventory_raw)
    source_path = root / 'source-manifest.json'
    source_raw = regular(source_path)
    source = read_json(source_raw)
    if 'source_manifest' in abi:
        require(Path(abi['source_manifest']['path']) == source_path and
                sha(source_raw) == abi['source_manifest']['sha256'], 'source descriptor differs')
    source_inputs = {key: source.get(field) for key, field in (
        ('files', 'files'), ('ntrip_public', 'ntrip_public_configuration'),
        ('runtime_public', 'runtime_public_configuration'),
        ('private_configuration', 'private_configuration_evidence'),
        ('external_python_sources', 'external_python_sources'),
        ('external_native_artifacts', 'external_native_artifacts'),
        ('direct_gnss_enabled', 'retired_usb_gnss_enabled'))}
    source_digest = sha(json.dumps(source_inputs, sort_keys=True, separators=(',', ':')).encode())
    require(source.get('schema') == 1 and source_digest == source.get('source_sha256') ==
            abi['source_sha256'], 'source freeze differs from ABI')
    proto_path = root / 'source/protocol/h743/v3/h743.proto'
    proto_sha = sha(regular(proto_path))
    require(proto_sha == source['files']['protocol/h743/v3/h743.proto'],
            'public proto differs from source freeze')
    if 'public_protocol' in abi:
        require(Path(abi['public_protocol']['path']) == proto_path and
                abi['public_protocol']['sha256'] == proto_sha, 'public proto descriptor differs')
    protocol = abi['imports']['h743_localization_node.protocol']
    protocol_path = root / 'install/lib/python3.10/site-packages/h743_localization_node/protocol.py'
    require(Path(protocol['path']) == protocol_path, 'host protocol escaped stage')
    require(sha(regular(protocol_path)) == protocol['sha256'] ==
            inventory[str(protocol_path.relative_to(root / 'install'))]['sha256'],
            'host protocol differs from ABI/inventory')
    required_types = ('h743_localization_msgs__Localization', 'h743_localization_msgs__VehicleSpeed',
                      'h743_localization_msgs__WheelSpeed', 'vehicle_time_msgs__ClockMap',
                      'vehicle_time_msgs__MeasurementTime')
    types = abi['types']
    require(all(name in types for name in required_types), 'required ROS layout absent')
    layouts = {}
    for name, row in types.items():
        require(isinstance(row['fields'], dict) and row['fields'] and
                isinstance(row['constants'], dict), 'invalid ROS layout')
        generated = row['generated']
        # The original full-stage gate stores path + sibling sha256; nested
        # component gates store a descriptor. Both remain inventory-bound.
        if isinstance(generated, str):
            generated = {'path': generated, 'sha256': row['sha256']}
        path = Path(generated['path'])
        require(path.is_relative_to(root / 'install'), 'generated type escaped stage')
        actual = sha(regular(path))
        require(actual == generated['sha256'] ==
                inventory[str(path.relative_to(root / 'install'))]['sha256'],
                'generated type differs from ABI/inventory')
        layouts[name] = {'fields': row['fields'], 'constants': row['constants']}
    return {'host_protocol_sha256': protocol['sha256'], 'public_proto_sha256': proto_sha,
            'source_manifest': descriptor(source_path), 'ros_layouts': layouts}


def control_overlay(manifest_path, trusted_sha, abi_path, abi_sha, profile_path):
    """Bind a deployed executor overlay without pretending it is a full ABI stage.

    The format/closure follows the reviewed control-status overlay verifier.
    Its launch drop-in is inventoried, but never loaded or executed here.
    """
    raw = regular(manifest_path)
    require(re.fullmatch('[0-9a-f]{64}', trusted_sha or '') and sha(raw) == trusted_sha,
            'control overlay trusted SHA differs')
    manifest = read_json(raw)
    root = Path(manifest_path).parent
    require(Path(manifest_path) == root / 'manifest.json' and root.resolve() == root,
            'control overlay manifest/root is not canonical')
    require(manifest.get('schema') == 'control-status-runtime-overlay-v1',
            'unsupported control overlay schema')
    files = manifest.get('files')
    require(isinstance(files, dict) and 1 <= len(files) <= 512,
            'control overlay file inventory budget')
    total = 0
    for name, row in files.items():
        require(isinstance(name, str) and name and not Path(name).is_absolute() and
                all(part not in ('', '.', '..') for part in name.split('/')),
                'control overlay file escaped root')
        path = root / name
        require(path.resolve() == path and path.is_relative_to(root),
                'control overlay file is not canonical')
        data = regular(path)
        require(len(data) == row.get('bytes') and sha(data) == row.get('sha256') and
                not path.stat().st_mode & 0o022, 'control overlay artifact differs')
        total += len(data)
        require(total <= 64 * 1024 * 1024, 'control overlay total byte budget')
    # These two control-plane files are excluded by the existing manifest
    # format: the manifest is trusted by the caller's SHA; the drop-in is not
    # an input to this observer. Reject all other unlisted entries and links.
    allowed = set(files) | {'manifest.json', 'zzz-control-status-overlay.conf'}
    actual = set()
    for count, path in enumerate(root.rglob('*'), 1):
        require(count <= 1024, 'control overlay entry budget')
        require(not path.is_symlink(), 'control overlay contains a symlink')
        if path.is_file():
            actual.add(str(path.relative_to(root)))
    require(actual == allowed, 'control overlay closure differs')
    dependencies = manifest.get('dependencies')
    require(isinstance(dependencies, list) and 2 <= len(dependencies) <= 64,
            'control overlay dependency budget')
    seen = set()
    for row in dependencies:
        path = Path(row['path'])
        require(str(path) not in seen, 'duplicate control overlay dependency')
        seen.add(str(path))
        data = regular(path)
        require(len(data) == row.get('bytes') and sha(data) == row.get('sha256'),
                'control overlay dependency differs')
    for path, digest in ((Path(abi_path), abi_sha), (Path(profile_path), sha(regular(profile_path)))):
        matches = [row for row in dependencies if row['path'] == str(path)]
        require(len(matches) == 1 and matches[0] ==
                {'path': str(path), 'bytes': len(regular(path)), 'sha256': digest},
                'control overlay base ABI/current profile binding differs')
    name = 'install/' + CONTROL
    require(name in files, 'control overlay executor absent')
    data = regular(root / name)
    require(data.startswith(b'\x7fELF') and manifest.get('native_sha256') == sha(data),
            'control overlay native ELF identity differs')
    return {'exe': str(root / name), 'sha256': sha(data)}


def load_roles(abi_path, trusted_sha, profile_path, ins_abi=None, ins_sha=None,
               control_overlay_manifest=None, control_overlay_sha=None):
    require((ins_abi is None) == (ins_sha is None), 'INS ABI path and SHA must be paired')
    require((control_overlay_manifest is None) == (control_overlay_sha is None),
            'control overlay manifest and SHA must be paired')
    profile, expected = load_stage(abi_path, trusted_sha, profile_path,
                                   (CONTROL,) if ins_abi is not None else (CONTROL, H743))
    bindings = {'mode': 'single_abi', 'control_abi': descriptor(abi_path),
                'ins_abi': descriptor(abi_path), 'profile': descriptor(profile_path),
                'native_artifacts': expected.copy()}
    if ins_abi is not None:
        ins_profile, ins_expected = load_stage(ins_abi, ins_sha, profile_path, (H743,))
        require(ins_profile == profile, 'INS/current profile differs')
        base_compat = split_compatibility(abi_path, trusted_sha)
        ins_compat = split_compatibility(ins_abi, ins_sha)
        require(ins_compat['ros_layouts'] == base_compat['ros_layouts'],
                'INS ROS field layout differs')
        expected.update(ins_expected)
        bindings.update(mode='split_abi', ins_abi=descriptor(ins_abi),
                        native_artifacts=expected.copy(),
                        compatibility={'control_source': {k: v for k, v in base_compat.items() if k != 'ros_layouts'},
                                       'ins_source': {k: v for k, v in ins_compat.items() if k != 'ros_layouts'},
                                       'ros_layout_sha256': sha(json.dumps(base_compat['ros_layouts'],
                                                                          sort_keys=True).encode()),
                                       'scope': 'maintenance health only; no fusion or firmware acceptance'})
    if control_overlay_manifest is not None:
        expected[CONTROL] = control_overlay(control_overlay_manifest, control_overlay_sha,
                                            abi_path, trusted_sha, profile_path)
        bindings.update(mode=bindings['mode'] + '_with_control_overlay',
                        control_overlay_manifest=descriptor(control_overlay_manifest),
                        control_abi_scope='reused base dependencies; actual executor bound by control overlay',
                        native_artifacts=expected.copy())
    return profile, expected, bindings


def decode(can_id, payload):
    require(can_id in IDS and len(payload) == 8, 'invalid frame identity or DLC')
    if can_id not in (0x202, 0x731):
        require(payload[7] == ((sum(payload[:7]) & 255) ^ 255), 'invalid CAN checksum')
    be = int.from_bytes(payload[1:3], 'big')
    if can_id in (0x169, 0x7B9):
        return (payload[0], be)
    if can_id == 0x140:
        return (payload[0], int.from_bytes(payload[3:5], 'little') - 15000,
                int.from_bytes(payload[1:3], 'little') - 5000)
    if can_id == 0x151:
        return (int.from_bytes(payload[1:3], 'little') - 15000, payload[6] & 7)
    if can_id == 0x201:
        require(26850 <= be <= 33150, 'invalid EPS feedback angle')
        return (payload[0] >> 6, be)
    if can_id == 0x722:
        require(500 <= be <= 1140 and payload[3] <= 100, 'invalid SEB feedback')
        return (payload[0] >> 6, be, payload[3])
    if can_id == 0x202:
        return (not any(payload),)
    if can_id == 0x731:
        return (not any(payload[:4]),)
    return (not (payload[0] | payload[1] | payload[2] | payload[3] |
                 (payload[4] & 0x3F) | payload[5] | (payload[6] & 3)),)


def validate_frames(frames, start, end, bad):
    require(bad == 0 and 3 <= end - start <= 4, 'bad frames or observation duration')
    summaries = {}
    for can_id in IDS:
        rows = frames.get(can_id, [])
        # Fault frames may be 1 Hz. Three independent arrivals cover this
        # window; imposing a command-frame rate on them would be fictitious.
        require(len(rows) >= (10 if can_id in FAST else 3), f'insufficient valid frames {can_id:#x}')
        stamps = [r[0] for r in rows]
        limit = .1 if can_id in FAST else 1.
        gaps = [b-a for a, b in zip(stamps, stamps[1:])]
        require(all(start <= t <= end for t in stamps) and all(g >= 0 for g in gaps) and
                stamps[0]-start <= limit and end-stamps[-1] <= limit and max(gaps, default=0) <= limit,
                f'feedback gap or expiry {can_id:#x}')
        values = [decode(can_id, r[1]) for r in rows]
        if can_id == 0x169:
            ok = all(mode in (0, 2) and angle == 30000 for mode, angle in values)
        elif can_id == 0x7B9:
            ok = all(mode in (0, 2) and travel == 600 for mode, travel in values)
        elif can_id == 0x140:
            ok = all(v == (1, 0, 0) for v in values)
        elif can_id == 0x151:
            ok = all(v == (0, 0) for v in values)
        elif can_id == 0x201:
            ok = all(v[0] == 0 for v in values) and max(v[1] for v in values)-min(v[1] for v in values) <= 2
        elif can_id == 0x722:
            ok = all(level == 0 and abs(travel-600) <= 10 and pressure <= 1
                     for level, travel, pressure in values)
        else:
            ok = all(v == (True,) for v in values)
        require(ok, f'unsafe command, movement or active fault {can_id:#x}')
        summaries[hex(can_id)] = {'valid_frames': len(rows), 'last_age_s': end-stamps[-1],
                                  'maximum_gap_s': max(gaps, default=0),
                                  'decoded_unique_values': sorted(set(values)),
                                  'last_payload': rows[-1][1].hex()}
    return summaries


def validate_status(status, observed_wall):
    require(abs(status['timestamp'] - observed_wall) <= .25, 'status response clock/staleness')
    checks = (('eps', 'status_frame', .1, 0x201), ('eps', 'fault_frame', 1., 0x202),
              ('seb', 'status_travel_frame', .1, 0x722), ('seb', 'fault_frame', 1., 0x731),
              ('motor', 'status_151_frame', .1, 0x151))
    for subsystem, field, limit, can_id in checks:
        row = status[subsystem][field]
        require(row['availability'] == 'received' and row['dlc'] == 8 and
                0 <= observed_wall - row['last_rx'] <= limit, 'stale TCP health feedback')
        value = decode(can_id, bytes.fromhex(row['raw_hex']))
        require((can_id not in (0x202, 0x731) or value == (True,)) and
                (can_id not in (0x201, 0x722) or value[0] == 0) and
                (can_id != 0x722 or abs(value[1]-600) <= 10 and value[2] <= 1) and
                (can_id != 0x151 or value == (0, 0)), 'TCP raw health disagrees or reports a fault')
    require(status['eps']['online'] is True and status['seb']['online'] is True and
            status['motor']['online'] is True and status['eps']['fault_level'] == 0 and
            status['eps']['fault']['fault_active'] is False and
            status['seb']['fault']['fault_active'] is False and status['motor']['fault_level'] == 0 and
            status['eps']['checksum_valid'] is True and status['seb']['checksum_valid'] is True and
            status['motor']['rpm'] == 0 and status['eps']['decode_error'] is None and
            status['eps']['fault']['decode_error'] is None and status['seb']['decode_error'] is None and
            status['seb']['fault']['decode_error'] is None and status['motor']['decode_error_151'] is None,
            'TCP feedback fault or decode failure')
    return {'timestamp': status['timestamp'], 'eps_level': 0, 'eps_fault_active': False,
            'seb_fault_active': False, 'motor_level': 0, 'motor_rpm': 0,
            'feedback_last_rx': {f'{subsystem}.{field}': status[subsystem][field]['last_rx']
                                 for subsystem, field, _, _ in checks},
            'motor_520_health_source': 'independent passive CAN window; status TCP does not expose 0x520'}


def validate_idle(state):
    recording, lane = state['recording'], state['lane_follow']
    require(recording['state'] in ('idle', 'completed', 'interrupted', 'failed') and
            lane['enabled'] is False and lane['eligible_for_control'] is False,
            'recording or autonomous follow is active')
    require(not recording.get('route', {}).get('teaching', False), 'route teaching active')
    return {'recording_state': recording['state'], 'lane_follow_enabled': False,
            'eligible_for_control': False, 'route_teaching': False}


def group_matches(raw, unit):
    wanted = '/system.slice/' + unit
    return any(len(p := line.split(':', 2)) == 3 and
               (p[2] == wanted or p[2].startswith(wanted + '/')) for line in raw.splitlines())


def process_snapshot(expected, device, unit, paused_pid, proc_root=Path('/proc')):
    rdev = os.stat(device).st_rdev
    require(stat.S_ISCHR(os.stat(device).st_mode), 'H743 path is not character device')
    controls, readers = [], []
    for proc in proc_root.iterdir():
        if not proc.name.isdigit():
            continue
        try:
            # An unlinked executable can still own a live serial FD. Inspect
            # its name without following it, and scan FDs independently.
            exe_name = Path(os.readlink(proc / 'exe').removesuffix(' (deleted)')).name
        except (FileNotFoundError, ProcessLookupError):
            # A missing exe must never suppress FD inspection below.
            exe_name = None
        if exe_name == 'vehicle_control_native':
            try:
                controls.append(process_identity(proc, expected[CONTROL], unit))
            except (FileNotFoundError, ProcessLookupError):
                raise Reject('native control executable disappeared')
        try:
            for fd in (proc / 'fd').iterdir():
                try:
                    info = fd.stat()
                    if stat.S_ISCHR(info.st_mode) and info.st_rdev == rdev:
                        readers.append({'pid': int(proc.name), 'fd': fd.name})
                except FileNotFoundError:
                    pass
        except (FileNotFoundError, ProcessLookupError):
            continue
    require(len(controls) == 1, 'not exactly one trusted native control process')
    paused = None
    if readers:
        require(paused_pid is not None and {r['pid'] for r in readers} == {paused_pid},
                'unpaused or multiple H743 serial readers')
        proc = proc_root / str(paused_pid)
        paused = process_identity(proc, expected[H743], unit)
        tasks = sorted((int(t.name), (t / 'stat').read_text().rsplit(')', 1)[1].split()[0])
                       for t in (proc / 'task').iterdir())
        require(tasks and all(state == 'T' for _, state in tasks), 'H743 threads not all stopped')
        paused.update(tasks=tasks, serial_fd_held_but_reader_stopped=True)
    else:
        require(paused_pid is None, 'requested paused reader holds no H743 FD')
    return {'control': controls[0], 'serial_readers': sorted(readers, key=lambda r: (r['pid'], r['fd'])),
            'paused_reader': paused}


def process_identity(proc, expected, unit):
    before = (proc / 'stat').read_text().rsplit(')', 1)[1].split()[19]
    exe = (proc / 'exe').resolve(strict=True)
    require(str(exe) == expected['exe'] and sha((proc / 'exe').read_bytes()) == expected['sha256'],
            'process executable differs from trusted ABI')
    group = (proc / 'cgroup').read_text()
    require(group_matches(group, unit), 'process cgroup differs')
    require((proc / 'stat').read_text().rsplit(')', 1)[1].split()[19] == before, 'PID was reused')
    return {'pid': int(proc.name), 'start_ticks': before, 'exe': str(exe),
            'sha256': expected['sha256'], 'cgroup': group.strip()}


def validate_process_pair(before, after):
    require(before == after, 'control/reader process identity, FD or thread set changed')


def validate_clock(before, after):
    wall_delta, mono_delta = after[0]-before[0], after[1]-before[1]
    require(mono_delta > 0 and abs(wall_delta-mono_delta) <= .05, 'wall clock stepped during observation')


def tcp_status(profile):
    host = profile['bind_host']
    require(host in ('0.0.0.0', '127.0.0.1', '::', '::1', 'localhost'), 'status must be loopback')
    with socket.create_connection(('127.0.0.1' if host in ('0.0.0.0', 'localhost') else '::1' if host == '::' else host,
                                  profile['status_port']), timeout=2) as stream:
        deadline = time.monotonic() + 2
        stream.sendall(b'{"op":"status","protocol":1}\n')
        data = b''
        while b'\n' not in data:
            remaining = deadline - time.monotonic()
            require(remaining > 0, 'status response exceeded time budget')
            stream.settimeout(remaining)
            part = stream.recv(min(65536, MAX_JSON+1-len(data)))
            require(part and len(data)+len(part) <= MAX_JSON, 'invalid/big status response')
            data += part
    response = read_json(data)
    require(response.get('ok') is True, 'status request failed')
    return validate_status(response['status'], time.time())


def idle_http(url):
    parsed = urlsplit(url)
    require(parsed.scheme == 'http' and parsed.hostname in ('127.0.0.1', '::1', 'localhost') and
            parsed.path == '/api/state' and not parsed.query and not parsed.fragment and
            parsed.username is None and parsed.password is None, 'only loopback non-preview /api/state is allowed')
    connection = http.client.HTTPConnection(parsed.hostname, parsed.port or 80, timeout=2)
    try:
        deadline = time.monotonic() + 2
        connection.request('GET', '/api/state')
        response = connection.getresponse()
        require(response.status == 200, 'collection status unavailable')
        data = bytearray()
        while True:
            require(time.monotonic() < deadline, 'collection response exceeded time budget')
            part = response.read1(min(65536, MAX_JSON+1-len(data)))
            if not part:
                break
            data.extend(part)
            require(len(data) <= MAX_JSON, 'collection response exceeds budget')
        return validate_idle(read_json(data))
    finally:
        connection.close()


def observe_can(interface):
    frames = {i: [] for i in IDS}
    bad = 0
    with socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW) as bus:
        bus.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FILTER,
                       b''.join(struct.pack('=II', i, 0x7FF) for i in IDS))
        bus.bind((interface,))
        bus.settimeout(.01)
        start = time.monotonic()
        while time.monotonic() - start < 3:
            try:
                raw = bus.recv(17)
            except socket.timeout:
                continue
            stamp = time.monotonic()
            if len(raw) != 16:
                bad += 1
                continue
            can_id, dlc, payload = struct.unpack('=IB3x8s', raw)
            if can_id not in IDS or dlc != 8:
                bad += 1
                continue
            try:
                decode(can_id, payload)
            except Reject:
                bad += 1
                continue
            frames[can_id].append((stamp, payload))
            require(sum(map(len, frames.values())) <= 20000, 'CAN observation frame budget exceeded')
        end = time.monotonic()
    return {'frames': validate_frames(frames, start, end, bad),
            'sample_seconds': end-start, 'captured_at_unix': time.time()}


def write_new(path, value):
    data = (json.dumps(value, indent=2, sort_keys=True) + '\n').encode()
    fd = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_EXCL | os.O_NOFOLLOW, 0o600)
    with os.fdopen(fd, 'wb') as stream:
        stream.write(data)
        stream.flush()
        os.fsync(stream.fileno())


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--profile', type=Path, required=True)
    parser.add_argument('--abi', type=Path, required=True)
    parser.add_argument('--abi-sha256', required=True)
    parser.add_argument('--ins-abi', type=Path)
    parser.add_argument('--ins-abi-sha256')
    parser.add_argument('--control-overlay-manifest', type=Path,
                        help='optional reviewed deployed control-status overlay; base ABI remains required')
    parser.add_argument('--control-overlay-sha256', help='trusted SHA256 paired with control overlay manifest')
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--paused-pid', type=int)
    parser.add_argument('--collection-url', default='http://127.0.0.1:4911/api/state')
    parser.add_argument('--execute-observe', action='store_true')
    parser.add_argument('--operator-maintains-parking', action='store_true')
    args = parser.parse_args(argv)
    require(args.execute_observe and args.operator_maintains_parking and os.geteuid() == 0,
            'explicit root observation and operator-maintained parking required')
    profile, expected, bindings = load_roles(args.abi, args.abi_sha256, args.profile,
                                             args.ins_abi, args.ins_abi_sha256,
                                             args.control_overlay_manifest, args.control_overlay_sha256)
    require(args.output.is_absolute() and args.output.resolve() == args.output,
            'canonical output directory required')
    args.output.mkdir(mode=0o700, parents=True, exist_ok=True)
    require(not any((args.output / name).exists() for name in
                    ('fresh-passive-safety.json', 'fresh-flash-guard.json')),
            'use a fresh output directory; old evidence must not be replaced')
    first = (time.time(), time.monotonic())
    unit = profile['units']['bringup']
    device = profile['sensors']['ins']['device']
    process_before = process_snapshot(expected, device, unit, args.paused_pid)
    status_before, idle_before = tcp_status(profile), idle_http(args.collection_url)
    can_observation = observe_can(profile['can_interface'])
    status_after, idle_after = tcp_status(profile), idle_http(args.collection_url)
    process_after = process_snapshot(expected, device, unit, args.paused_pid)
    last = (time.time(), time.monotonic())
    validate_clock(first, last)
    validate_process_pair(process_before, process_after)
    # Detect changed trust inputs during the observation without printing them.
    _, expected_after, bindings_after = load_roles(args.abi, args.abi_sha256, args.profile,
                                                    args.ins_abi, args.ins_abi_sha256,
                                                    args.control_overlay_manifest, args.control_overlay_sha256)
    require(expected_after == expected and bindings_after == bindings, 'trusted native artifacts changed')
    observed = last[0]
    evidence = {'schema': 'h743-normal-stationary-passive-safety-v1', 'observed_at_unix': observed,
                **can_observation, 'invalid_frames_or_checksums': 0,
                'status_before': status_before, 'status_after': status_after,
                'collection_before': idle_before, 'collection_after': idle_after,
                'process_before': process_before, 'process_after': process_after,
                'abi': bindings['control_abi'], 'profile': bindings['profile'],
                'abi_bindings': bindings,
                'traction_disabled_observed': True, 'steering_disabled_or_zero_hold': True,
                'maximum_abs_feedback_rpm': 0, 'drive_enabled': False,
                'angle_observation_tolerance_raw_lsb': 2, 'angle_lsb_degrees': .1,
                'stationary_observation_is_hardware_interlock': False,
                'operator_maintains_parking': True, 'can_tx_calls': 0, 'control_operations_sent': 0}
    evidence_path = args.output / 'fresh-passive-safety.json'
    write_new(evidence_path, evidence)
    guard = {'schema': 'h743-flash-maintenance-guard-v2', 'mode': 'normal_healthy',
             'observed_at_unix': observed, 'expires_at_unix': observed+300,
             'parked': True, 'drive_disabled': True, 'localization_interruption_authorized': True,
             'single_can_sender_verified': True, 'h743_serial_reader_stopped': True,
             'root_reviewed': True, 'control_healthy': True,
             'abi_bindings': bindings,
             'passive_safety_evidence': descriptor(evidence_path),
             'control_health_evidence': descriptor(evidence_path)}
    guard_path = args.output / 'fresh-flash-guard.json'
    write_new(guard_path, guard)
    print(json.dumps({'guard': descriptor(guard_path), 'evidence': descriptor(evidence_path)}))


if __name__ == '__main__':
    try:
        main()
    except (Reject, OSError, ValueError, KeyError, TypeError) as exc:
        # Never print raw remote JSON or the private profile.
        print(json.dumps({'accepted': False, 'error_type': type(exc).__name__,
                          'reason': str(exc) if isinstance(exc, Reject) else 'invalid or unavailable observation input'}))
        raise SystemExit(1)
