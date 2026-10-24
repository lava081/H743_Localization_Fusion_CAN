#!/usr/bin/env python3
"""Bounded read-only DDS observer for the frozen v2 pair.

Canonical payload contract: protocol/h743/v3/h743.proto.
No sensor devices, control messages, public network requests or service actions.
This observer stores only small status/clock/localization metadata; it never
subscribes to image, cloud or full IMU data. Run only by the deploying root agent.
"""
import argparse
from collections import Counter, deque
import hashlib
import json
import math
import numbers
import os
from pathlib import Path
import re
import stat
import sys
import time

ABI_SHA256 = '266f150618680ec45f41d20e0a33474282a28d5d55b4de85cf5aa04fa3fc78d7'
MAX_JSON_BYTES = 65536
MAX_RECORD_BYTES = 131072
TOTAL_STORED_BYTES = 16 * 1024 * 1024
SAMPLES_PER_TOPIC = 128


def sha(data):
    return hashlib.sha256(data).hexdigest()


def read_regular(path, maximum=16 * 1024 * 1024):
    path = Path(path)
    if not path.is_absolute() or path.resolve() != path:
        raise ValueError('input must be a canonical absolute file path')
    inode = os.open(path, os.O_PATH | os.O_NOFOLLOW | os.O_CLOEXEC)
    try:
        info = os.fstat(inode)
        if not stat.S_ISREG(info.st_mode) or not 0 <= info.st_size <= maximum:
            raise ValueError('input is not a bounded regular file')
        fd = os.open('/proc/self/fd/' + str(inode), os.O_RDONLY | os.O_CLOEXEC)
        with os.fdopen(fd, 'rb') as stream:
            data = stream.read(maximum + 1)
        if len(data) != info.st_size:
            raise ValueError('input changed during read')
        return data
    finally:
        os.close(inode)


def load_json(path, maximum=16 * 1024 * 1024):
    def pairs(rows):
        result = {}
        for key, value in rows:
            if key in result:
                raise ValueError('duplicate JSON key')
            result[key] = value
        return result
    return json.loads(read_regular(path, maximum), object_pairs_hook=pairs,
                      parse_constant=lambda _: (_ for _ in ()).throw(ValueError('nonfinite JSON')))


def descriptor(path):
    data = read_regular(path, 128 * 1024 * 1024)
    return dict(path=str(Path(path).resolve()), sha256=sha(data), bytes=len(data))


def bound_json(row, expected_path=None):
    path = Path(row['path'])
    if (not path.is_absolute() or path.resolve() != path
            or (expected_path is not None and path != Path(expected_path))
            or not re.fullmatch('[0-9a-f]{64}', row.get('sha256', ''))):
        raise ValueError('invalid bound descriptor path/hash')
    data = read_regular(path)
    if sha(data) != row['sha256'] or ('bytes' in row and len(data) != row['bytes']):
        raise ValueError('bound descriptor content changed')
    return json.loads(data)


def logging_environment(env, output_dir):
    # Logging is a cold observer-only addition, never a bound release override.
    if 'ROS_LOG_DIR' in env:
        raise ValueError('frozen environment already binds ROS_LOG_DIR')
    output = Path(output_dir).absolute()
    if output.resolve() != output:
        raise ValueError('observer output directory must be canonical')
    result = dict(env)
    result['ROS_LOG_DIR'] = str(output/'ros-log')
    return result


def json_text(text):
    if not isinstance(text, str) or len(text) > MAX_JSON_BYTES or len(text.encode()) > MAX_JSON_BYTES:
        raise ValueError('status JSON exceeds observer bound')
    def pairs(rows):
        data = {}
        for key, value in rows:
            if key in data:
                raise ValueError('duplicate status JSON key')
            data[key] = value
        return data
    value = json.loads(text, object_pairs_hook=pairs,
                       parse_constant=lambda _: (_ for _ in ()).throw(ValueError('nonfinite status JSON')))
    if not isinstance(value, dict):
        raise ValueError('status JSON is not an object')
    return value


def ros_data(value):
    if hasattr(value, 'get_fields_and_field_types'):
        return {key: ros_data(getattr(value, key)) for key in value.get_fields_and_field_types()}
    if isinstance(value, (str, bool)) or value is None:
        return value
    if isinstance(value, numbers.Integral):
        return int(value)
    if isinstance(value, numbers.Real):
        return float(value) if math.isfinite(value) else None
    return [ros_data(item) for item in value]


def nonce(value):
    return isinstance(value, str) and re.fullmatch('[0-9a-f]{32}', value) is not None and value != '0' * 32


def sole_host(prefix, inventory, requested_pid=None):
    expected = prefix / 'lib/h743_localization_native/h743_localization_node'
    row = inventory[str(expected.relative_to(prefix))]
    if descriptor(expected)['sha256'] != row['sha256']:
        raise ValueError('installed native host hash differs from ABI inventory')
    candidates = []
    for directory in Path('/proc').iterdir():
        if not directory.name.isdecimal():
            continue
        try:
            if (directory / 'exe').resolve() != expected:
                continue
            argv = (directory / 'cmdline').read_bytes().split(b'\0')
            if not argv or Path(os.fsdecode(argv[0])).name != expected.name:
                continue
            cgroup = (directory / 'cgroup').read_text()
            if not any(line.split(':', 2)[-1] == '/system.slice/vehicle-bringup.service'
                       or line.split(':', 2)[-1].startswith('/system.slice/vehicle-bringup.service/')
                       for line in cgroup.splitlines()):
                raise ValueError('matching native host is outside canonical bringup')
            candidates.append(dict(pid=int(directory.name), executable=str(expected),
                                   executable_sha256=row['sha256'], cgroup=cgroup,
                                   process_start_ticks=(directory / 'stat').read_text().rsplit(')', 1)[1].split()[19]))
        except (FileNotFoundError, PermissionError, ProcessLookupError):
            continue
    if len(candidates) != 1 or (requested_pid is not None and candidates[0]['pid'] != requested_pid):
        raise ValueError('exactly one expected canonical native host process is required')
    return candidates[0]


WHOLE_SCHEMAS = ('h743-whole-application-publication-v1', 'h743-whole-application-publication-v2')
WHOLE_POLICY = dict(prewrite_flash_backup=False, automatic_rollback=False,
                    failure_action='root_owned_halt_or_unknown')

WHOLE_SCOPE = dict(base=0x08000000, bytes=2 * 1024 * 1024,
                   purpose='application_only', tail='ff', erase_authorized=True)


def bound_bytes(row, maximum=16 * 1024 * 1024):
    if (not isinstance(row, dict) or not re.fullmatch('[0-9a-f]{64}', row.get('sha256', ''))):
        raise ValueError('invalid publication artifact descriptor')
    raw = read_regular(row['path'], maximum)
    if sha(raw) != row['sha256'] or ('bytes' in row and len(raw) != row['bytes']):
        raise ValueError('publication artifact bytes differ from descriptor')
    return raw


def whole_binding(contract, publication, abi_sha):
    """Cold, read-only validation of a whole application publication and oracle."""
    if (contract.get('schema') not in WHOLE_SCHEMAS
            or contract.get('template_not_executable') is True
            or contract.get('user_flash_scope') != WHOLE_SCOPE
            or publication.get('schema') != contract.get('schema', '').replace('publication', 'result')
            or publication.get('flash_verified') is not True or publication.get('dirty') is not False):
        raise ValueError('whole application scope/result is not verified')
    if contract['schema'].endswith('-v2') and (contract.get('execution_policy') != WHOLE_POLICY
            or publication.get('execution_policy') != WHOLE_POLICY):
        raise ValueError('whole no-backup publication policy differs')
    image = bound_bytes(contract['firmware_bin'], WHOLE_SCOPE['bytes'])
    if not 8 <= len(image) <= WHOLE_SCOPE['bytes']:
        raise ValueError('whole firmware BIN size is invalid')
    stack, entry = int.from_bytes(image[:4], 'little'), int.from_bytes(image[4:8], 'little')
    if not (0x24000000 < stack <= 0x24080000 and entry & 1
            and WHOLE_SCOPE['base'] <= entry - 1 < WHOLE_SCOPE['base'] + len(image)):
        raise ValueError('whole firmware application vectors are invalid')
    proto = bound_bytes(contract['public_proto'])
    abi = json.loads(bound_bytes(contract['abi_pass']))
    stage = Path(contract['abi_pass']['path']).parent
    if (Path(contract['abi_pass']['path']).name != 'ABI-PASS.json'
            or contract['abi_pass']['sha256'] != abi_sha
            or abi.get('passed') is not True or abi.get('finalized') is not True):
        raise ValueError('whole publication ABI does not match actual observer stage')
    if Path(contract['stage_source_manifest']['path']) != stage/'source-manifest.json':
        raise ValueError('whole source manifest escaped actual ABI stage')
    source = json.loads(bound_bytes(contract['stage_source_manifest']))
    if (abi.get('source_sha256') != contract.get('expected_stage_source_sha256')
            or source.get('source_sha256') != abi.get('source_sha256')
            or source.get('files', {}).get('protocol/h743/v3/h743.proto') != sha(proto)):
        raise ValueError('whole shared proto/ABI/source pair differs')
    identity = json.loads(bound_bytes(contract['identity'], 1024 * 1024))
    uid = identity.get('mcu_uid', '')
    if (not re.fullmatch('[0-9a-f]{24}', uid) or uid == '0'*24
            or identity.get('flash_size_kib') != 2048 or identity.get('rdp') != '0xaa'
            or identity.get('swap_bank') is not False or int(identity['device_id'], 0) & 0xfff != 0x450):
        raise ValueError('whole MCU identity/Flash geometry is not qualified')
    expected = image + b'\xff' * (WHOLE_SCOPE['bytes'] - len(image))
    oracle_sha = sha(expected)
    if (publication.get('firmware_sha256') != sha(image)
            or publication.get('expected_full_flash_sha256') != oracle_sha
            or publication.get('full_flash_sha256') != oracle_sha
            or publication.get('expected_build') != contract.get('expected_build')):
        raise ValueError('whole publication BIN/full2MiB oracle/build differs')
    publication_path = Path(contract['_publication_path'])
    publication_raw = read_regular(publication_path, 1024 * 1024)
    if json.loads(publication_raw) != publication:
        raise ValueError('whole publication journal changed during observation')
    journal = publication_path.parent
    verified_path = journal/'verified-full-flash.bin'
    actual = read_regular(verified_path, WHOLE_SCOPE['bytes'])
    if len(actual) != WHOLE_SCOPE['bytes'] or actual != expected:
        raise ValueError('actual whole verified Flash bytes differ from BIN+FF oracle')
    return dict(expected_uid=uid, proto_sha256=sha(proto), receipt_fields=dict(
        schema='h743-whole-application-runtime-receipt-v1',
        publication_contract_sha256=sha(read_regular(contract['_path'])),
        firmware_sha256=sha(image), full_flash_sha256=oracle_sha,
        expected_full_flash_sha256=oracle_sha, user_flash_scope=WHOLE_SCOPE,
        public_proto_sha256=sha(proto), mcu_uid=uid,
        publication_result=dict(path=str(publication_path), sha256=sha(publication_raw), bytes=len(publication_raw)),
        verified_full_flash=dict(path=str(verified_path), sha256=oracle_sha, bytes=len(actual))))


def receipt_from_state(record, host, contract, publication, abi_sha):
    """Only derive a receipt from an actual fresh received producer snapshot."""
    if contract.get('schema') not in WHOLE_SCHEMAS + ('h743-paired-publisher-contract-v1',):
        raise ValueError('unsupported publication contract schema')
    s = record['data'];b = s.get('binary_transport', {});h = b.get('hello', {});r = s.get('runtime_diag', {})
    now, mono = record['observed_at_unix'], record['observed_monotonic_ns']
    boot = b.get('boot_id')
    if not (s.get('connected') is True and s.get('stale') is False and b.get('boot_qualified') is True
            and h.get('boot_valid') is True and nonce(boot) and nonce(s.get('host_instance_id'))):
        raise ValueError('current producer/session is not qualified')
    whole = (whole_binding(contract, publication, abi_sha)
             if contract.get('schema') in WHOLE_SCHEMAS else None)
    expected_uid = whole['expected_uid'] if whole else contract['expected_mcu_uid']
    expected_proto = whole['proto_sha256'] if whole else contract['proto_sha256']
    producer_mono = int(s['updated_monotonic_ns'])
    runtime_wall = s.get('frame_updated_at', {}).get('runtime_diag')
    if not (0 <= mono - producer_mono <= 2_500_000_000 and isinstance(runtime_wall, (int, float))
            and 0 <= now - runtime_wall <= 2.5
            and publication['postreset_verified_at_unix'] <= runtime_wall <= now
            and publication['postreset_verified_at_unix'] <= now):
        raise ValueError('RUNTIME/producer observation is stale or predates flash reset')
    if (publication.get('flash_verified') is not True
            or publication.get('contract_sha256') != sha(read_regular(contract['_path']))
            or abi_sha != contract['abi_pass']['sha256']
            or h.get('build') != contract['expected_build'] or r.get('build') != contract['expected_build']
            or h.get('device_uid') != expected_uid
            or b.get('proto_sha256') != expected_proto
            or b.get('version') != 3 or r.get('protocol') != 2):
        raise ValueError('actual HELLO/RUNTIME does not match published pair')
    fields = whole['receipt_fields'] if whole else dict(schema='h743-runtime-build-receipt-v1',
                flash_manifest_sha256=contract['flash_manifest']['sha256'])
    return dict(**fields, source='sole_h743_native', abi_pass_sha256=abi_sha,
                hello_build=h['build'], runtime_build=r['build'], hello_boot_nonce=boot,
                runtime_boot_nonce=boot, host_pid=host['pid'], host_instance_id=s['host_instance_id'],
                observed_at_unix=now, runtime_frame_received_at_unix=runtime_wall,
                evidence_method='Same fresh state_json: boot/counter changes clear cached HELLO/RUNTIME; sole expected native ELF in canonical bringup cgroup. DDS publisher count is checked separately.',
                evidence_record=record)


class Store:
    def __init__(self):
        self.rows = {};self.counts = {};self.bytes = 0;self.last = {};self.latest = {}
    def add(self, topic, value, sample_period=0.0):
        now_ns = time.monotonic_ns();now = time.time()
        stats = self.counts.setdefault(topic, Counter());stats['received'] += 1
        record = dict(observed_at_unix=now, observed_monotonic_ns=now_ns, data=value)
        raw = json.dumps(record, separators=(',', ':'), allow_nan=False)
        size = len(raw.encode())
        if size > MAX_RECORD_BYTES:
            stats['oversize'] += 1;return
        self.latest[topic] = record
        if now_ns - self.last.get(topic, 0) < sample_period * 1e9:
            stats['sample_skipped'] += 1;return
        rows = self.rows.setdefault(topic, deque())
        if len(rows) == SAMPLES_PER_TOPIC:
            self.bytes -= rows.popleft()[1];stats['evicted_capacity'] += 1
        if self.bytes + size > TOTAL_STORED_BYTES:
            stats['dropped_total_budget'] += 1;return
        rows.append((record, size));self.bytes += size;self.last[topic] = now_ns;stats['stored'] += 1
    def invalid(self, topic):
        self.counts.setdefault(topic, Counter())['invalid'] += 1


def self_test():
    assert json_text('{"x":"18446744073709551615"}')['x'] == '18446744073709551615'
    for text in ('{"x":1,"x":2}', '{"x":NaN}', '[]', ' ' * (MAX_JSON_BYTES + 1)):
        try:json_text(text)
        except ValueError:pass
        else:raise AssertionError('invalid JSON accepted')
    assert nonce('a' * 32) and not nonce('0' * 32) and not nonce('a' * 16)
    store = Store()
    for n in range(130):store.add('small', dict(n=n))
    assert len(store.rows['small']) == 128 and store.counts['small']['evicted_capacity'] == 2
    print(json.dumps(dict(offline_self_test_passed=True, dds_initialized=False, device_access=False)))


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--env', type=Path);ap.add_argument('--profile', type=Path)
    ap.add_argument('--output-dir', '--output', type=Path, dest='output_dir')
    ap.add_argument('--duration', type=float, default=45.0)
    ap.add_argument('--abi-sha256', default=ABI_SHA256)
    ap.add_argument('--contract', type=Path);ap.add_argument('--publication', type=Path)
    ap.add_argument('--host-pid', type=int)
    ap.add_argument('--offline-self-test', action='store_true')
    ap.add_argument('--_frozen-env', action='store_true', help=argparse.SUPPRESS)
    args = ap.parse_args()
    if args.offline_self_test:self_test();return
    if args.env is None or args.profile is None or args.output_dir is None or not 1 <= args.duration <= 120:
        ap.error('--env --profile --output-dir and duration in 1..120 seconds are required')
    if bool(args.contract) != bool(args.publication):ap.error('--contract/--publication must be supplied together')
    env_path = args.env.resolve();stage = env_path.parent;prefix = stage / 'install'
    abi_raw = read_regular(stage / 'ABI-PASS.json')
    if sha(abi_raw) != args.abi_sha256:raise ValueError('trusted ABI hash mismatch')
    abi = json.loads(abi_raw)
    if not abi.get('passed') or not abi.get('finalized'):raise ValueError('stage not finalized/pass')
    env = bound_json(abi['runtime_environment'], env_path)
    observer_env = logging_environment(env, args.output_dir)
    if not args._frozen_env:
        os.execve('/usr/bin/python3', ['/usr/bin/python3', str(Path(__file__).resolve()), *sys.argv[1:], '--_frozen-env'], observer_env)
    if any(os.environ.get(key) != value for key, value in env.items()):raise ValueError('active environment differs from frozen candidate')
    if os.environ.get('ROS_LOG_DIR') != observer_env['ROS_LOG_DIR']:raise ValueError('observer logging directory differs from its output')
    profile_plan = bound_json(abi['private_profile_plan'], stage/'private-profile-plan.json')
    raw_profile = read_regular(args.profile, 1024 * 1024)
    if (args.profile.resolve() != Path(profile_plan['target_path']) or sha(raw_profile) != profile_plan['expected_sha256']
            or stat.S_IMODE(args.profile.stat().st_mode) != 0o600 or args.profile.stat().st_uid != 1000):
        raise ValueError('protected profile path/hash/owner/mode mismatch')
    values = json.loads(raw_profile);namespace = values['ros_namespace'].strip('/')
    inventory = bound_json(abi['install_manifest'], stage/'install-manifest.json')
    host_before = sole_host(prefix, inventory, args.host_pid)
    out = args.output_dir.absolute();out.mkdir(parents=True, exist_ok=False, mode=0o700)
    import rclpy
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
    from std_msgs.msg import String
    from diagnostic_msgs.msg import DiagnosticArray
    from vehicle_time_msgs.msg import ClockMap
    from h743_localization_msgs.msg import Localization
    from h743_localization_node.binary_transport import decode
    from h743_localization_node.binary_values import integers
    import vehicle_time_msgs.msg as time_messages
    if not Path(time_messages.__file__).resolve().is_relative_to(prefix):raise ValueError('loaded message interfaces escaped candidate prefix')
    rclpy.init();node = rclpy.create_node('time_pair_readonly_acceptance', namespace='/' + namespace)
    store = Store();subs = [];loc = Counter();clock = Counter();last_loc = [None];max_loc_gap = [0]
    def topic(relative):return '/' + namespace + '/' + relative
    def string_callback(relative, maximum=MAX_JSON_BYTES):
        def callback(message):
            key = topic(relative)
            try:
                if len(message.data) > maximum:raise ValueError('JSON message too large')
                data = json_text(message.data)
                if relative == 'h743/time_frame':
                    if data.get('kind') != 'CLOCK_REF':
                        store.counts.setdefault(key, Counter())['ignored_timed_state'] += 1;return
                    wire = bytes.fromhex(data['wire_hex'])
                    if not wire or wire[-1] != 0 or len(wire) > 774:raise ValueError('invalid time-frame wire bound')
                    packet = decode(wire[:-1])
                    if packet.kind != 12 or packet.boot_id.hex() != data.get('boot_id'):raise ValueError('CLOCK_REF envelope mismatch')
                    data['decoded_clock_ref'] = integers(packet)
                    clock['clock_ref_received'] += 1
                    for key_ in ('tai_valid','utc_valid','integer_second_qualified'):
                        if data['decoded_clock_ref'][key_]:clock['clock_ref_' + key_] += 1
                store.add(key, data)
            except (ValueError, TypeError, KeyError, OverflowError):store.invalid(key)
        return callback
    def loc_callback(message):
        now = time.monotonic_ns();loc['received'] += 1
        if last_loc[0] is not None:max_loc_gap[0] = max(max_loc_gap[0], now - last_loc[0])
        last_loc[0] = now
        measurement = message.measurement_time
        for name in ('event_time_valid','relative_time_valid','physical_event_verified','tai_valid','utc_valid','uncertainty_known','relative_fusion_eligible','absolute_alignment_eligible'):
            if getattr(measurement, name):loc[name] += 1
        data = {name: ros_data(getattr(message, name)) for name in ('ts','pose_sequence','measurement_time','input_times','origin_epoch','origin_valid','continuous','mode','position_valid','absolute_position_valid','heading_reliable','estimate_flags')}
        store.add(topic('localization'), data, sample_period=1.0)
    def map_callback(message):
        clock['map_received'] += 1
        for name in ('relative_observation_valid','relative_time_valid','tai_valid','utc_valid','uncertainty_known'):
            if getattr(message, name):clock['map_' + name] += 1
        store.add(topic('time/h743_clock_map'), ros_data(message), sample_period=.2)
    def diagnostics_callback(relative):
        def callback(message):
            key = topic(relative)
            try:
                if len(message.status)>32 or any(len(s.values)>128 or len(s.name)>512 or len(s.message)>2048
                                                or any(len(v.key)>512 or len(v.value)>4096 for v in s.values) for s in message.status):
                    raise ValueError('diagnostic metadata exceeds observer bounds')
                text_bytes = sum(len(s.name.encode()) + len(s.message.encode()) + len(s.hardware_id.encode())
                                 + sum(len(v.key.encode()) + len(v.value.encode()) for v in s.values) for s in message.status)
                if text_bytes > MAX_JSON_BYTES:raise ValueError('diagnostic text sum exceeds observer bound')
                store.add(key, ros_data(message))
            except (ValueError, TypeError):store.invalid(key)
        return callback
    regular = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
    for relative in ('h743/state_json','h743/coarse_utc_audit','h743/gnss_observation','h743/gnss_relay_status','h743/time_frame','sensors/stream_status'):
        subs.append(node.create_subscription(String, topic(relative), string_callback(relative, 65536 if relative in ('h743/state_json','sensors/stream_status') else 4096), regular))
    map_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    subs.append(node.create_subscription(ClockMap, topic('time/h743_clock_map'), map_callback, map_qos))
    subs.append(node.create_subscription(Localization, topic('localization'), loc_callback, regular))
    for relative in ('sensors/time_sync','camera/performance','camera/stream_status','sensors/diagnostics'):
        subs.append(node.create_subscription(DiagnosticArray, topic(relative), diagnostics_callback(relative), regular))
    started_wall, started_mono = time.time(), time.monotonic_ns();deadline = started_mono + int(args.duration * 1e9)
    try:
        while time.monotonic_ns() < deadline:
            rclpy.spin_once(node, timeout_sec=min(.05, max(0.0, (deadline-time.monotonic_ns())/1e9)))
        publishers = {name: [dict(node_name=p.node_name, node_namespace=p.node_namespace,
                                  topic_type=p.topic_type, endpoint_gid=list(p.endpoint_gid))
                             for p in node.get_publishers_info_by_topic(topic(name))]
                      for name in ('h743/state_json','h743/gnss_relay_status','time/h743_clock_map','localization')}
    finally:
        node.destroy_node();rclpy.shutdown()
    try:host_after = sole_host(prefix, inventory, args.host_pid)
    except ValueError as error:host_after = dict(observation_error=str(error))
    records = {name:[row[0] for row in rows] for name, rows in store.rows.items()}
    evidence = dict(schema='h743-readonly-time-pair-observation-v1', started_at_unix=started_wall,
                    completed_at_unix=time.time(), elapsed_monotonic_s=(time.monotonic_ns()-started_mono)/1e9,
                    duration_requested_s=args.duration, abi_pass=descriptor(stage/'ABI-PASS.json'),
                    environment=descriptor(env_path), profile_sha256=sha(raw_profile), namespace='/' + namespace,
                    host_before=host_before, host_after=host_after, publisher_endpoints=publishers,
                    observer_counts={name:dict(counts) for name,counts in store.counts.items()},
                    localization=dict(loc, maximum_observer_callback_gap_ns=max_loc_gap[0]), clock=dict(clock), records=records,
                    observer_storage_bytes=store.bytes, limits=dict(max_samples_per_topic=SAMPLES_PER_TOPIC,
                    max_status_json_bytes=MAX_JSON_BYTES,max_record_bytes=MAX_RECORD_BYTES,total_stored_bytes=TOTAL_STORED_BYTES,
                    DDS_depth=1,DDS_history_and_callback_delay_not_physical_source_loss_proof=True,
                    subscriber_callback_is_ordinary_Python_not_a_hard_timing_bound=True,
                    stored_bytes_accounting_excludes_Python_and_DDS_object_overhead=True,
                    unbounded_ROS_String_Diagnostic_payload_allocation_happens_before_callback_size_check=True),
                    actions=dict(published_messages=0,control_requests=0,device_opens=0,service_actions=0,clock_changes=0),
                    physical_total_time_alignment_verified=False)
    observation_path=out/'observation.json';observation_path.write_text(json.dumps(evidence,indent=2,allow_nan=False)+'\n')
    receipt_result={'created':False,'reason':'contract/publication not provided'}
    if args.contract:
        try:
            contract = load_json(args.contract);contract['_path']=str(args.contract.resolve());contract['_publication_path']=str(args.publication.resolve())
            publication = load_json(args.publication)
            if host_before != host_after:raise ValueError('native host process changed during observation')
            if any(len(rows)!=1 for rows in publishers.values()):raise ValueError('sole DDS producer endpoint not confirmed')
            record = store.latest.get(topic('h743/state_json'))
            if record is None:raise ValueError('no native state_json received')
            receipt = receipt_from_state(record, host_after, contract, publication, args.abi_sha256)
            receipt['observation_artifact']=descriptor(observation_path)
            p=out/'runtime_receipt.json';p.write_text(json.dumps(receipt,indent=2)+'\n')
            receipt_result=dict(created=True,receipt=descriptor(p))
        except (ValueError,KeyError,TypeError,OverflowError) as error:
            receipt_result=dict(created=False,reason=str(error))
    (out/'runtime_receipt_result.json').write_text(json.dumps(receipt_result,indent=2)+'\n')
    print(json.dumps(dict(observation=descriptor(observation_path), runtime_receipt=receipt_result,
                          topics_with_received_records=len(records),localization=dict(loc),clock=dict(clock))))


if __name__=='__main__':main()
