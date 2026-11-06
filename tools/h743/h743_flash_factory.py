#!/usr/bin/env python3
"""Initial H743 Boot+A+B factory installation; OFFLINE unless --execute.

Reuses only the hash-pinned reviewed pyOCD physical backend. The application-only
publication contract is intentionally not accepted for this partitioned image.
One whole2MiB EraseChip, one exact factory write, one postreset full readback.
No old Flash backup, auto rollback, repeated erase/program or option-byte write.
"""
import argparse
import hashlib
import importlib.util
import json
from pathlib import Path
import signal
import os
import struct
import sys
import tempfile
import time
from decimal import Decimal

BASE,SIZE=0x08000000,0x200000
BACKEND_SHA='4071d924b6f7456831275233938a2542fc925cfbb8b0e99bc4f938d8a6496ef4'
SCOPE={'base':BASE,'bytes':SIZE,'purpose':'bootloader_app_a_app_b_factory','erase_authorized':True}
POLICY={'prewrite_flash_backup':False,'automatic_rollback':False,'failure_action':'root_owned_halt_or_unknown'}
LAYOUT={'version':1,'boot_origin':BASE,'boot_bytes':0x20000,'app_a_origin':0x08020000,'app_a_bytes':0x1a0000,'app_b_origin':0x081c0000,'app_b_bytes':0x40000,'manifest_bytes':32,'app_b_initial':'erased'}


def sha(blob):return hashlib.sha256(blob).hexdigest()


def reviewed_backend():
    path=Path(__file__).with_name('h743_flash_application.py')
    if sha(path.read_bytes())!=BACKEND_SHA:raise ValueError('reviewed physical backend changed')
    spec=importlib.util.spec_from_file_location('h743_factory_reviewed_backend',path)
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module);return module


W=reviewed_backend();M=W.M


def persist(directory,name,value):W.persist(directory,name,value)


def guard_valid(value,now):
    if value.get('schema')!='h743-factory-maintenance-guard-v1':raise M.Reject('factory-specific fresh maintenance guard required')
    for key in ('root_reviewed','localization_interruption_authorized','single_can_sender_verified','h743_serial_reader_stopped'):
        if value.get(key) is not True:raise M.Reject('factory maintenance gate is not qualified: '+key)
    # Zero senders after orderly shutdown satisfies this gate; never start one.
    count=value.get('can_sender_count')
    if type(count) is not int or count not in (0,1):raise M.Reject('at most one verified CAN sender required')
    begin,end=value.get('observed_at_unix'),value.get('expires_at_unix')
    if type(begin) not in (int,float) or type(end) not in (int,float) or not begin<=now<=end or not 0<end-begin<=300:
        raise M.Reject('factory maintenance guard expired or exceeds300s')


def crc32c(data):
    value=0xffffffff
    for byte in data:
        value^=byte
        for _ in range(8):value=(value>>1)^(0x82f63b78 if value&1 else 0)
    return value^0xffffffff


def validate_factory(image,boot,app):
    if len(image)!=SIZE or not 8<=len(boot)<=LAYOUT['boot_bytes']:raise M.Reject('factory/boot size differs')
    stack,entry=struct.unpack_from('<II',boot)
    if stack&7 or not 0x24000000<stack<=0x24080000 or not entry&1 or not BASE+8<=(entry&~1)<BASE+len(boot):
        raise M.Reject('factory boot vector/origin differs')
    if not 8<=len(app)<=LAYOUT['app_a_bytes']-LAYOUT['manifest_bytes']:raise M.Reject('APP_A size differs')
    stack,entry=struct.unpack_from('<II',app)
    if stack&7 or not 0x24000000<stack<=0x24080000 or not entry&1 or not LAYOUT['app_a_origin']+8<=(entry&~1)<LAYOUT['app_a_origin']+len(app):
        raise M.Reject('APP_A vector is not relocated for slotA')
    first=struct.pack('<7I',0x314d3748,1,1,LAYOUT['app_a_origin'],len(app),crc32c(app),(~len(app))&0xffffffff)
    metadata=first+struct.pack('<I',crc32c(first))
    if image[LAYOUT['app_b_origin']-BASE:]!=b'\xff'*LAYOUT['app_b_bytes']:raise M.Reject('initial APP_B must be entirely erased')
    expected=bytearray(b'\xff'*SIZE);expected[:len(boot)]=boot
    expected[0x20000:0x20000+len(app)]=app;expected[0x1bffe0:0x1c0000]=metadata
    if image!=bytes(expected):raise M.Reject('factory must exactly contain Boot+A+valid commit and erased remaining space/B')


def manifest_files(source):
    rows=source.get('files')
    if isinstance(rows,dict):return {k:(v.get('sha256') if isinstance(v,dict) else v) for k,v in rows.items()}
    rows=source.get('source_files')
    if isinstance(rows,list):return {row['path']:row['sha256'] for row in rows}
    raise M.Reject('source manifest has no file inventory')


MCU_INPUT_DIRS=('Core','App','AppB','Bootloader','Drivers','Middlewares','Startup','Linker')
MCU_REQUIRED=('Makefile','Startup/startup_stm32h743xx.s','Core/Src/main.c','Core/Src/system_stm32h7xx.c',
              'Core/Src/boot_nonce.c','Bootloader/boot_main.c','Bootloader/boot_core.c','Bootloader/boot_protocol.c',
              'Bootloader/boot_request.c','Bootloader/boot_cycle_clock.h','Linker/STM32H743IITX_FLASH.ld',
              'Linker/STM32H743IITX_BOOT.ld','Linker/STM32H743IITX_APP_B.ld','tools/generate_wheel_config.py')


def validate_sources(source,repository):
    root=Path(repository)
    if not root.is_absolute() or root.resolve()!=root:raise M.Reject('canonical repository root required')
    files=manifest_files(source);checked=0;prefix='H743_Localization_Fusion_CAN_Final/'
    required={prefix+name for name in MCU_REQUIRED}
    # Include vendor HAL/CMSIS/USB inputs, even when Git ignores their directory.
    # Also detect new wildcard Make inputs absent from the reviewed inventory.
    for directory in MCU_INPUT_DIRS:
        for path in (root/prefix/directory).rglob('*'):
            if path.is_file() and path.suffix.lower() in ('.c','.h','.ld','.s'):
                required.add(str(path.relative_to(root)))
    if not required<=set(files):raise M.Reject('MCU source inventory lacks production build inputs: '+str(sorted(required-set(files))[:4]))
    for name,digest in files.items():
        relative=Path(name)
        if relative.is_absolute() or '..' in relative.parts:raise M.Reject('source inventory escapes repository')
        if not (name.startswith(prefix) or name.startswith('yinxicar-tree-support-main/protocol/h743/v3/')):continue
        if relative.suffix.lower() not in ('.c','.h','.ld','.s','.proto','.options') and relative.name not in ('Makefile','generate_wheel_config.py'):continue
        if sha(M.read(root/relative))!=digest:raise M.Reject('production source changed: '+name)
        checked+=1
    return checked


def validate_pair(abi,source,proto_sha,stage):
    if abi.get('passed') is not True or abi.get('finalized') is not True:raise M.Reject('finalized passing paired host ABI required')
    if not M.HEX.fullmatch(abi.get('source_sha256','')) or source.get('source_sha256')!=abi['source_sha256']:
        raise M.Reject('paired host ABI/source digest differs')
    files=manifest_files(source)
    matches=[v for k,v in files.items() if k.endswith('protocol/h743/v3/h743.proto')]
    if matches!=[proto_sha]:raise M.Reject('paired host source does not bind the same canonical protobuf')
    for key in ('public_proto_sha256','proto_sha256'):
        if key in abi and abi[key]!=proto_sha:raise M.Reject('paired host ABI protobuf differs')
    install=None
    for key,filename in [('runtime_environment','runtime-env.json'),('install_manifest','install-manifest.json'),('private_profile_plan','private-profile-plan.json')]:
        descriptor=abi.get(key,{})
        if Path(descriptor.get('path',''))!=stage/filename:raise M.Reject('host descriptor escaped its frozen stage')
        blob=M.bound(descriptor)
        if key=='install_manifest':install=json.loads(blob)
    if not isinstance(install,dict) or not install:raise M.Reject('empty host install inventory')
    prefix=stage/'install';actual={}
    # Match time_pair_stage.file_manifest semantics: aliases bind link text plus
    # dereferenced content. Unexpected new files are rejected as well as drift.
    for path in sorted(prefix.rglob('*')):
        if path.is_symlink() and not path.exists():raise M.Reject('broken host install symlink')
        if path.is_file():
            row={'sha256':sha(path.read_bytes()),'size':path.stat().st_size}
            if path.is_symlink():row['symlink']=os.readlink(path)
            actual[str(path.relative_to(prefix))]=row
    if actual!=install:raise M.Reject('host installed artifacts changed since ABI verification')
    gate=stage/'gate-build/native_abi_gate'
    if not M.HEX.fullmatch(abi.get('native_gate_sha256','')) or sha(M.read(gate))!=abi['native_gate_sha256']:
        raise M.Reject('host native ABI gate changed')


class Backend(W.Backend):
    def boot_options(self):return {0x52002040:self.target.read32(0x52002040)}


def load(path,digest,execute=False):
    raw=M.read(path)
    if not M.HEX.fullmatch(digest or '') or sha(raw)!=digest:raise M.Reject('trusted root-reviewed factory contract SHA required')
    c=json.loads(raw)
    if c.get('schema')!='h743-factory-publication-v1' or c.get('user_flash_scope')!=SCOPE or c.get('layout')!=LAYOUT or c.get('execution_policy')!=POLICY:
        raise M.Reject('explicit initial factory layout/scope/no-backup policy required')
    if execute and c.get('template_not_executable') is not False:raise M.Reject('root must finalize the attempt-specific factory contract')
    if c.get('publisher_sha256')!=sha(Path(__file__).read_bytes()):raise M.Reject('reviewed factory publisher changed')
    image=M.bound(c['factory_bin']);boot=M.bound(c['bootloader_bin']);app=M.bound(c['app_a_bin'])
    validate_factory(image,boot,app)
    proto=M.bound(c['public_proto']);source=json.loads(M.bound(c['mcu_source_manifest']))
    source_checked=validate_sources(source,c['repository_root'])
    proto_sha=sha(proto);sources=manifest_files(source)
    if sources.get('yinxicar-tree-support-main/protocol/h743/v3/h743.proto')!=proto_sha:raise M.Reject('MCU source protobuf differs from host contract')
    stage=Path(c['host_abi']['path']).parent
    if Path(c['host_abi']['path'])!=stage/'ABI-PASS.json' or Path(c['host_source_manifest']['path'])!=stage/'source-manifest.json':raise M.Reject('canonical host stage filenames required')
    validate_pair(json.loads(M.bound(c['host_abi'])),json.loads(M.bound(c['host_source_manifest'])),proto_sha,stage)
    identity=json.loads(M.bound(c['identity']));options=W.validate_identity(identity)
    boot_options={int(k,0):int(v,0) for k,v in identity.get('boot_registers',{}).items()}
    if set(boot_options)!={0x52002040} or boot_options[0x52002040]&0xffff!=0x0800:raise M.Reject('BOOTADD0 must select the factory Bootloader origin')
    observation=json.loads(M.bound(c['current_app_observation']))
    if observation.get('device_uid')!=identity['mcu_uid'] or not observation.get('build'):raise M.Reject('preinstall application observation targets another MCU')
    profile=json.loads(M.bound(c['profile']),parse_float=Decimal)
    radius=profile.get('vehicle_geometry',{}).get('wheel_radius_m')
    if isinstance(radius,bool) or not isinstance(radius,(int,Decimal)):raise M.Reject('invalid selected wheel radius')
    radius=Decimal(radius)
    if not radius.is_finite() or not Decimal('.1')<=radius<=Decimal('1'):raise M.Reject('invalid selected wheel radius')
    diameter=radius*2;micrometres=diameter*1000000
    if micrometres!=micrometres.to_integral_value():raise M.Reject('wheel diameter is not whole micrometres')
    header_blob=M.bound(c['wheel_header']);header=header_blob.decode('ascii')
    if f'#define VEHICLE_WHEEL_OUTER_DIAMETER_M {diameter:.6f}F' not in header:raise M.Reject('generated wheel diameter does not match selected profile')
    geometry={'outer_diameter_um':int(micrometres),'pulses_per_revolution':160}
    geometry_sha=sha(json.dumps(geometry,sort_keys=True).encode())
    if f'#define WHEEL_PROFILE_GEOMETRY_SHA256 "{geometry_sha}"' not in header:raise M.Reject('generated geometry digest differs')
    profile_summary_blob=M.bound(c['profile_summary']);profile_summary=json.loads(profile_summary_blob)
    profile_receipt=json.loads(M.bound(c['profile_build_receipt']))
    if (profile_summary.get('profile_sha256')!=c['profile']['sha256'] or
        profile_summary.get('generated_header_sha256')!=sha(header_blob) or
        profile_summary.get('geometry_sha256')!=geometry_sha or
        profile_receipt.get('profile_summary_sha256')!=sha(profile_summary_blob) or
        profile_receipt.get('wheel_binding_compiled_and_passed') is not True or
        profile_receipt.get('app_a_complete_build_passed') is not True or
        not any(row.get('path')==str(Path(c['app_a_bin']['path']).relative_to(c['repository_root'])) and row.get('sha256')==sha(app) for row in profile_receipt.get('artifacts',[]))):
        raise M.Reject('profile/header/APP_A build receipt does not bind this image')
    if c.get('temporary_debug_watchdog_freeze')!=M.WATCHDOG_AUTH or c.get('watchdog_runtime_expected')!=M.WATCHDOG_RUNTIME_EXPECTED:
        raise M.Reject('bound debug-freeze/runtime-watchdog policy required')
    if not M.re.fullmatch(r'[A-Za-z0-9_.-]{1,96}',c.get('expected_build','')) or c['expected_build'].encode()+b'\0' not in app:raise M.Reject('reviewed APP_A build must appear in selected image')
    review=json.loads(M.bound(c['erase_all_review']))
    if (review.get('schema')!='h743-whole-erase-thumb-review-v1' or review.get('passed') is not True or review.get('algorithm_blob_sha256')!=W.ALGORITHM_SHA or review.get('erase_chip_calls')!=1 or review.get('erased_banks')!=[1,2] or review.get('user_flash_range')!={'base':BASE,'bytes':SIZE} or review.get('options_or_otp_or_system_rom_written') is not False):
        raise M.Reject('reviewed one-EraseChip algorithm closure required')
    if set(c['pyocd_source_hashes'])!=set(W.REQUIRED_PYOCD_FILES):raise M.Reject('incomplete reviewed pyOCD source closure')
    for name,value in c['pyocd_source_hashes'].items():
        if sha(M.read(Path(c['pyocd_root'])/'pyocd'/name))!=value:raise M.Reject('reviewed pyOCD source changed: '+name)
    guard=json.loads(M.bound(c['fresh_guard'])) if execute else None
    if execute:guard_valid(guard,time.time())
    return {'contract':c,'contract_sha256':digest,'image':image,'expected':image,'identity':identity,'options':options,'boot_options':boot_options,'guard':guard,'source_files_checked':source_checked}


def publish(plan,backend,output,clock=time.time):
    output=Path(output);output.mkdir(mode=0o700,exist_ok=False)
    result={'schema':'h743-factory-result-v1','contract_sha256':plan['contract_sha256'],'factory_sha256':sha(plan['image']),
      'flash_verified':False,'runtime_build_verified':False,'pair_complete':False,'dirty':False,'erase_chip_calls':0,
      'execution_policy':POLICY,'manual_halted_confirmed':False,'events':[]}
    original=None;mutation=False
    def record(event):result['events'].append(event);persist(output,'result.json',result)
    def qualify():
        live=backend.identity()
        for key in ('probe_uid','mcu_uid','device_id','flash_size_kib','rdp','swap_bank'):
            if live[key]!=plan['identity'][key]:raise M.Reject('actual target differs: '+key)
        if backend.options()!=plan['options']:raise M.Reject('actual protection/options differ')
        if backend.boot_options()!=plan['boot_options']:raise M.Reject('actual boot address options differ')
        backend.geometry()
    def freeze():
        backend.set_watchdog_debug_freeze(True)
        if not backend.watchdog_debug_freeze_value()&(1<<18):raise M.Reject('halt-freeze readback failed')
    def restore():
        qualify()
        if not backend.running():raise M.Reject('restore requires verified RUNNING')
        backend.set_watchdog_debug_freeze(bool(original&(1<<18)))
        actual=backend.watchdog_debug_freeze_value()
        if bool(actual&(1<<18))!=bool(original&(1<<18)):raise M.Reject('halt-freeze restore differs')
        result['watchdog_debug_freeze_after']=hex(actual)
    record('FACTORY_INPUTS_QUALIFIED_NO_DEVICE_WRITE')
    backend.check_cancellation();qualify()
    if not backend.running():raise M.Reject('initial factory installation requires observed RUNNING target')
    original=backend.watchdog_debug_freeze_value();result['watchdog_debug_freeze_before']=hex(original)
    try:
        guard_valid(plan['guard'],clock());qualify();backend.check_cancellation()
        freeze();guard_valid(plan['guard'],clock());qualify()
        backend.mark_mutation_started();mutation=True;result['dirty']=True
        persist(output,'TARGET_DIRTY',(plan['contract_sha256']+'\n').encode());record('DIRTY_BEFORE_HALT_RESET_AND_FLASH_ALGORITHM_LOAD')
        try:backend.erase_application_once()
        finally:result['erase_chip_calls']=backend.erase_chip_calls
        if result['erase_chip_calls']!=1:raise M.Reject('exactly one EraseChip call required')
        record('ONE_ERASECHIP_BOTH_BANKS_COMPLETE')
        backend.program_application(plan['image']);record('EXACT_FULL2MIB_FACTORY_WRITE_COMPLETE')
        backend.reset_and_run();restore()
        actual=backend.read_flash()
        if actual!=plan['expected'] or not backend.running():raise M.Reject('running full2MiB readback mismatch')
        qualify();params=backend.watchdog_runtime_parameters()
        if params!=M.WATCHDOG_RUNTIME_EXPECTED:raise M.Reject('APP_A watchdog readback differs')
        persist(output,'verified-full-flash.bin',actual)
        result.update(flash_verified=True,dirty=False,watchdog_runtime_parameters=params,full_flash_sha256=sha(actual),postreset_verified_at_unix=clock(),expected_build=plan['contract']['expected_build'])
        record('FACTORY_FULL2MIB_VERIFIED_APP_A_RUNTIME_RECEIPT_PENDING')
    except BaseException as error:
        result['failure']=type(error).__name__+': '+str(error)
        result['failed_algorithm_phase']=getattr(backend,'algorithm_phase','not_in_algorithm')
        result['flash_change_possible']=getattr(backend,'flash_change_possible',False)
        result['algorithm_diagnostics_before_recovery']=list(getattr(backend,'algorithm_diagnostics',[]))
        if not mutation:
            try:restore()
            except BaseException as e:result['debug_freeze_restore_pending']=str(e)
            record('REJECTED_BEFORE_FLASH_MUTATION');raise
        result.update(dirty=True,flash_verified=False,manual_recovery_owner='root')
        try:qualify();freeze();backend.halt_confirmed();freeze();result.update(manual_halted_confirmed=True,halt_freeze_retained_for_manual_recovery=True)
        except BaseException as e:result['manual_state_unknown']=type(e).__name__+': '+str(e)
        record('FAILED_NO_AUTOMATIC_ERASE_WRITE_RESET_OR_ROLLBACK')
    return result


def hardware(plan,output):
    c=plan['contract'];sys.path.insert(0,str(Path(c['pyocd_root']).resolve()))
    from pyocd.core.helpers import ConnectHelper
    from pyocd.core.session import Session
    from pyocd.core.target import Target
    from pyocd.core import exceptions
    reset=M.select_system_reset_type(Target)
    probes=[p for p in ConnectHelper.get_all_connected_probes(blocking=False) if p.unique_id==plan['identity']['probe_uid']]
    if len(probes)!=1:raise M.Reject('one exact matching probe required')
    project=Path(tempfile.mkdtemp(prefix='factory-flash-',dir=Path(output).parent));empty=project/'empty.py';empty.write_bytes(b'')
    session=Session(probes[0],auto_open=False,options={'target_override':'stm32h743xx','connect_mode':'attach','auto_unlock':False,'no_config':True,'project_dir':str(project),'user_script':str(empty),'pack':None,'pack.debug_sequences.enable':False,'resume_on_disconnect':False,'frequency':500000,'cache.enable_memory':False,'cache.enable_register':False,'cache.read_code_from_elf':False})
    cancelled={'requested':False};previous={}
    try:
        for sig in (signal.SIGINT,signal.SIGTERM):previous[sig]=signal.signal(sig,lambda signum,frame:cancelled.update(requested=True))
        session.open()
        if type(session.target).__module__!='pyocd.target.builtin.target_STM32H743xx':raise M.Reject('unexpected target class')
        for key,value in [('connect_mode','attach'),('auto_unlock',False),('resume_on_disconnect',False)]:
            if session.options.get(key)!=value:raise M.Reject('unsafe attach setting')
        W.checked_flash_objects(session.target)
        backend=Backend(session,None,reset,output,256,(exceptions.TransferFaultError,exceptions.TransferTimeoutError),lambda:cancelled['requested'])
        return publish(plan,backend,output)
    finally:
        session.close()
        for sig,handler in previous.items():signal.signal(sig,handler)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--contract',type=Path,required=True);parser.add_argument('--contract-sha256',required=True)
    parser.add_argument('--execute',action='store_true');parser.add_argument('--output',type=Path)
    args=parser.parse_args();plan=load(args.contract,args.contract_sha256,args.execute)
    if not args.execute:
        print(json.dumps({'offline_validated':True,'hardware_access':False,'scope':SCOPE,'layout':LAYOUT,'factory_sha256':sha(plan['image']),'source_files_checked':plan['source_files_checked'],'expected_app_a_build':plan['contract']['expected_build']}));return 0
    if args.output is None or not args.output.is_absolute() or args.output.exists():raise M.Reject('new absolute execution journal directory required')
    result=hardware(plan,args.output);print(json.dumps(result,indent=2));return 0 if result['flash_verified'] else 1


if __name__=='__main__':raise SystemExit(main())
