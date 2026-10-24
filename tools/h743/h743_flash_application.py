"""Whole2MiB application-only H743 publication; offline unless --execute.
Public protocol: protocol/h743/v3/h743.proto. No option/OTP/system-ROM writes.
One fresh full backup, one EraseChip call, one BIN write, one running full verify.
"""
import argparse
import hashlib
import importlib.util
import json
import os
from pathlib import Path
import signal
import sys
import tempfile
import time

BASE, SIZE, PAGE = 0x08000000, 2*1024*1024, 1024
BASE_HELPER_SHA = '3ee78ec37ddef045cb2e4fe99cd0b5196fb37f12172dcee614da25119120be4d'
ALGORITHM_SHA = 'fd8d2fa2542be87e46c4511aa2a1eb83a19713fe31626b662f551518bf35162c'
SCOPE = {'base':BASE,'bytes':SIZE,'purpose':'application_only','tail':'ff','erase_authorized':True}


def sha(raw): return hashlib.sha256(raw).hexdigest()


def base_helper():
    p=Path(__file__).with_name('h743_flash_publisher_sector.py')
    if sha(p.read_bytes())!=BASE_HELPER_SHA: raise ValueError('reviewed base helper changed')
    spec=importlib.util.spec_from_file_location('h743_reviewed_backend',p)
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    return module


M=base_helper()  # Pure code import; pyOCD is deferred until explicit execute.
REQUIRED_PYOCD_FILES = M.PYOCD_FILES + ('core/soc_target.py','core/core_registers.py','coresight/cortex_m_core_registers.py')
CPU_REGISTERS = ('pc','lr','sp','msp','psp','xpsr','ipsr','control','primask','basepri','faultmask')
CPU_MMIO = {'ICSR':0xe000ed04,'VTOR':0xe000ed08,'CCR':0xe000ed14,
    'SHCSR':0xe000ed24,'CFSR':0xe000ed28,'HFSR':0xe000ed2c,'DFSR':0xe000ed30,
    'MMFAR':0xe000ed34,'BFAR':0xe000ed38,'AFSR':0xe000ed3c,'CPACR':0xe000ed88,
    'MPU_CTRL':0xe000ed94,'FPCCR':0xe000ef34,'FPCAR':0xe000ef38,
    'DTCMCR':0xe000ef94,'ABFSR':0xe000efa8,'OPTSR':0x5200201c,
    'IWDG_PR':0x58004804,'IWDG_RLR':0x58004808,'IWDG_SR':0x5800480c,
    'DBGMCU_APB4FZ1':0x5c001054,'RCC_RSR':0x580244d0,'FLASH_SR1':0x52002010,'FLASH_SR2':0x52002110}


def persist(directory,name,value):
    raw=(json.dumps(value,indent=2)+'\n').encode() if isinstance(value,dict) else value
    M.persist(Path(directory),name,raw)


def validate_identity(identity):
    options={int(a,0):int(v,0) for a,v in identity['registers'].items()}
    if (identity.get('flash_size_kib')!=2048 or identity.get('rdp')!='0xaa' or
        identity.get('swap_bank') is not False or int(identity['device_id'],0)&0xfff!=0x450 or
        set(options)!=set(M.OPTIONS) or (options[0x5200201c]>>8)&255!=0xaa or
        options[0x5200201c]&(1<<31) or not options[0x5200201c]&(1<<4) or any(options[x]&255!=255 for x in M.OPTIONS[2:])):
        raise M.Reject('unsupported H743 identity/RDP/swap/protected Flash geometry')
    return options


def load(path,digest,execute=False):
    raw=M.read(path)
    if sha(raw)!=digest: raise M.Reject('trusted publication contract SHA required')
    c=json.loads(raw)
    if c.get('schema')!='h743-whole-application-publication-v1' or c.get('user_flash_scope')!=SCOPE:
        raise M.Reject('explicit whole2MiB application-only scope required')
    if execute and c.get('template_not_executable') is True:raise M.Reject('example template is not executable; root must finalize the selected paired release')
    image=M.bound(c['firmware_bin'])
    if not 8<=len(image)<=SIZE: raise M.Reject('BIN size outside user Flash')
    stack,entry=int.from_bytes(image[:4],'little'),int.from_bytes(image[4:8],'little')
    if not 0x24000000<stack<=0x24080000 or not entry&1 or not BASE<=entry-1<BASE+len(image):
        raise M.Reject('BIN is not the reviewed flat application at08000000')
    proto=M.bound(c['public_proto']);abi=json.loads(M.bound(c['abi_pass']))
    stage=Path(c['abi_pass']['path']).parent
    source=json.loads(M.bound(c['stage_source_manifest']))
    if (Path(c['stage_source_manifest']['path'])!=stage/'source-manifest.json' or
            abi.get('passed') is not True or abi.get('finalized') is not True or
            abi.get('source_sha256')!=source.get('source_sha256') or
            abi.get('source_sha256')!=c.get('expected_stage_source_sha256') or
            source.get('files',{}).get('protocol/h743/v3/h743.proto')!=sha(proto)):
        raise M.Reject('host ABI/source/shared proto pair differs')
    for key,filename in [('runtime_environment','runtime-env.json'),('install_manifest','install-manifest.json'),('private_profile_plan','private-profile-plan.json')]:
        if Path(abi[key]['path'])!=stage/filename: raise M.Reject('host descriptor escaped its frozen stage')
        M.bound(abi[key])
    identity=json.loads(M.bound(c['identity']))
    options=validate_identity(identity)
    if c.get('temporary_debug_watchdog_freeze')!=M.WATCHDOG_AUTH or c.get('watchdog_runtime_expected')!=M.WATCHDOG_RUNTIME_EXPECTED:
        raise M.Reject('reviewed debug-freeze/runtime-watchdog contract required')
    if not M.re.fullmatch(r'[A-Za-z0-9_.-]{1,96}',c.get('expected_build','')):raise M.Reject('reviewed expected build required')
    review=json.loads(M.bound(c['erase_all_review']))
    if (review.get('schema')!='h743-whole-erase-thumb-review-v1' or review.get('passed') is not True or
        review.get('algorithm_blob_sha256')!=ALGORITHM_SHA or review.get('erase_chip_calls')!=1 or
        review.get('erased_banks')!=[1,2] or review.get('user_flash_range')!={'base':BASE,'bytes':SIZE} or
        review.get('options_or_otp_or_system_rom_written') is not False):
        raise M.Reject('independent EraseChip algorithm review is not qualified')
    if set(c['pyocd_source_hashes'])!=set(REQUIRED_PYOCD_FILES): raise M.Reject('incomplete reviewed library closure')
    for name,value in c['pyocd_source_hashes'].items():
        if sha(M.read(Path(c['pyocd_root'])/'pyocd'/name))!=value: raise M.Reject('reviewed pyOCD library changed')
    guard=None
    if execute:
        guard=json.loads(M.bound(c['fresh_guard']));M.guard_valid(guard,time.time())
    return {'contract':c,'contract_sha256':digest,'image':image,
            'expected':image+b'\xff'*(SIZE-len(image)),'identity':identity,'options':options,'guard':guard}


def checked_flash_objects(target):
    regions=[r for r in target.memory_map if r.is_flash]
    if [(r.start,r.length,r.blocksize) for r in regions]!=[(BASE,SIZE//2,131072),(BASE+SIZE//2,SIZE//2,131072)]:
        raise M.Reject('actual two-bank user Flash geometry differs')
    for r in regions:
        if (r.flash is None or r.flash.flash_algo!=r.algo or sha(M.algorithm_blob(r.algo))!=ALGORITHM_SHA or
                r.algo.get('pc_eraseAll')!=0x200000c9 or r.page_size!=PAGE):
            raise M.Reject('active original EraseChip/program algorithm differs')
    return regions


class Backend(M.PyOcdBackend):
    def __init__(self,*args,**kwargs):
        super().__init__(*args,**kwargs)
        self.algorithm_phase='idle'
        self.cpu_generation=0
        self.ram_context_ready=False
        self.algorithm_diagnostics=[]
        self.diagnostic_write_errors=[]
        self.flash_change_possible=False
        self.phase_started_monotonic=None
        self.phase_elapsed_before_snapshot=None

    def diagnostic_snapshot(self,phase,error=None):
        # Read sticky fault status before cleanup/reset can destroy the evidence.
        # A current handler PC is not claimed to be the faulting instruction PC.
        row={'phase':phase,'cpu_generation':self.cpu_generation,'observed_at_unix':time.time(),
             'snapshot_captured_monotonic':time.monotonic(),
             'phase_started_monotonic':self.phase_started_monotonic,
             'phase_elapsed_monotonic_seconds_before_snapshot':self.phase_elapsed_before_snapshot,
             'error':None if error is None else type(error).__name__+': '+str(error),
             'registers':{},'mmio':{},'read_errors':{},'stack_samples':{}}
        try:row['state']=self.target.get_state().name
        except BaseException as e:row['read_errors']['state']=str(e)
        if row.get('state')=='HALTED':
            for name in CPU_REGISTERS:
                try:row['registers'][name]=int(self.target.read_core_register_raw(name))
                except BaseException as e:row['read_errors'][name]=str(e)
        for name,address in CPU_MMIO.items():
            try:row['mmio'][name]=int(self.target.read32(address))
            except BaseException as e:row['read_errors'][name]=str(e)
        for name in ('msp','psp'):
            address=row['registers'].get(name,0)
            ranges=((0x20000000,0x20020000),(0x24000000,0x24080000),
                    (0x30000000,0x30048000),(0x38000000,0x38010000))
            if address%4==0 and any(lo<=address and address+128<=hi for lo,hi in ranges):
                try:row['stack_samples'][name]={'address':hex(address),'bytes_hex':bytes(self.target.read_memory_block8(address,128)).hex()}
                except BaseException as e:row['read_errors'][name+'_stack']=str(e)
        row['notes']='Raw evidence only. BFAR/MMFAR require CFSR valid bits; no guessed exception-frame/fault-PC decoding. RCC_RSR flags are sticky, are never cleared here, and alone cannot establish the fault cause.'
        self.algorithm_diagnostics.append(row)
        if self.read_directory is not None:
            try:persist(self.read_directory,'cpu-%03d.json'%len(self.algorithm_diagnostics),row)
            except BaseException as e:self.diagnostic_write_errors.append(str(e))
        return row

    def phase_call(self,phase,action):
        self.algorithm_phase=phase
        self.phase_started_monotonic=time.monotonic()
        self.phase_elapsed_before_snapshot=None
        try:
            result=action()
            self.phase_elapsed_before_snapshot=time.monotonic()-self.phase_started_monotonic
            return result
        except BaseException as error:
            self.phase_elapsed_before_snapshot=time.monotonic()-self.phase_started_monotonic
            self.diagnostic_snapshot(phase,error)
            # Do not run UnInit from the failed CPU/exception context. The next
            # recovery first resets the core and builds fresh host Flash objects.
            self.ram_context_ready=False
            raise

    def halt_confirmed(self):
        self.target.halt()
        end=time.monotonic()+2
        while time.monotonic()<end:
            if self.target.get_state().name=='HALTED':return
            time.sleep(.01)
        raise M.Reject('HALTED state not confirmed after maintenance halt')

    def prepare_ram_algorithm(self):
        self.ram_context_ready=False
        self.phase_call('prepare.freeze_before_halt',lambda:self.set_watchdog_debug_freeze(True))
        self.phase_call('prepare.halt_application',self.halt_confirmed)
        self.diagnostic_snapshot('prepare.application_context_before_reset')
        self.phase_call('prepare.explicit_sysresetreq',lambda:self.target.reset_and_halt(self.reset_type))
        if self.target.get_state().name!='HALTED':
            self.phase_call('prepare.reset_halt_readback',lambda:(_ for _ in ()).throw(M.Reject('system reset did not return exact HALTED')))
        self.phase_call('prepare.freeze_readback',lambda:self.set_watchdog_debug_freeze(True))
        self.phase_call('prepare.mask_interrupts',lambda:self.target.write_core_register_raw('primask',1))
        self.target.flush()
        baseline=self.diagnostic_snapshot('prepare.clean_reset_baseline')
        def validate():
            regs,mmio=baseline['registers'],baseline['mmio']
            if (baseline.get('state')!='HALTED' or regs.get('ipsr')!=0 or regs.get('control')!=0 or
                regs.get('primask')!=1 or regs.get('basepri')!=0 or regs.get('faultmask')!=0 or
                regs.get('xpsr',0)&0x010001ff!=0x01000000):
                raise M.Reject('RAM algorithm requires halted privileged Thread/MSP, no FP context, PRIMASK1 and other masks0')
            if (mmio.get('CCR',0xffffffff)&((1<<16)|(1<<17)) or mmio.get('MPU_CTRL',0xffffffff)&1 or
                mmio.get('FPCCR',0xffffffff)&1 or not mmio.get('DTCMCR',0)&1 or
                mmio.get('VTOR') not in (0,BASE) or not mmio.get('OPTSR',0)&(1<<4) or
                not mmio.get('DBGMCU_APB4FZ1',0)&(1<<18)):
                raise M.Reject('reset cache/MPU/FPU-lazy/DTCM/vector/software-IWDG baseline is not qualified')
        self.phase_call('prepare.validate_baseline',validate)
        # Reset has ended any old RAM operation. Rebuild metadata-only Flash
        # objects instead of invoking stale UnInit/cleanup after an exception.
        regions=checked_flash_objects(self.target)
        fresh=[]
        for region in regions:
            obj=region.flash_class(self.target,region.algo)
            obj.region=region
            fresh.append((region,obj))
        self.session.context_state.current_flash_algo=None
        for region,obj in fresh:region.flash=obj
        checked_flash_objects(self.target)
        self.cpu_generation+=1
        self.ram_context_ready=True

    def mark_erase_intent(self):
        if self.read_directory is not None:
            persist(self.read_directory,'erase-intent-%03d.json'%self.cpu_generation,
                    {'phase':'erase.all','may_have_erased':True,'cpu_generation':self.cpu_generation,
                     'observed_at_unix':time.time(),'scope_base':BASE,'scope_bytes':SIZE})
        self.flash_change_possible=True

    def erase_application_once(self):
        self.prepare_ram_algorithm()
        flash=checked_flash_objects(self.target)[0].flash
        self.phase_call('erase.init',lambda:flash.init(flash.Operation.ERASE,reset=False))
        self.phase_call('erase.intent',self.mark_erase_intent)
        self.phase_call('erase.all',flash.erase_all)
        self.phase_call('erase.cleanup',flash.cleanup)

    def program_application(self,blob):
        if not 0<len(blob)<=SIZE:raise M.Reject('application write size')
        if not self.ram_context_ready:raise M.Reject('RAM context must be explicitly prepared before program')
        regions=checked_flash_objects(self.target);active=None
        for offset in range(0,len(blob),PAGE):
            flash=regions[0 if offset<SIZE//2 else 1].flash
            if flash is not active:
                if active is not None:self.phase_call('program.cleanup_previous_bank',active.cleanup)
                active=flash
                self.phase_call('program.init.bank%d'%(1 if offset<SIZE//2 else 2),
                                lambda:active.init(active.Operation.PROGRAM,reset=False))
            page=blob[offset:offset+PAGE].ljust(PAGE,b'\xff')
            self.flash_change_possible=True
            self.phase_call('program.page.%08x'%(BASE+offset),lambda:active.program_page(BASE+offset,page))
        if active is not None:self.phase_call('program.cleanup',active.cleanup)


def publish(plan,backend,output,clock=time.time):
    output=Path(output);output.mkdir(mode=0o700,exist_ok=False)
    c=plan['contract'];result={'schema':'h743-whole-application-result-v1','contract_sha256':plan['contract_sha256'],
       'flash_verified':False,'pair_complete':False,'runtime_build_verified':False,'dirty':False,
       'rollback_verified':False,'manual_halted_confirmed':False,'erase_chip_calls':0,'erase_count_semantics':'API call attempts, not independent hardware capture','events':[],'firmware_sha256':sha(plan['image']),
       'expected_full_flash_sha256':sha(plan['expected'])}
    original=None;backup=None
    def record(event):result['events'].append(event);persist(output,'result.json',result)
    def qualify():
        live=backend.identity()
        for key in ('probe_uid','mcu_uid','device_id','flash_size_kib','rdp','swap_bank'):
            if live[key]!=plan['identity'][key]:raise M.Reject('current target differs: '+key)
        if backend.options()!=plan['options']:raise M.Reject('current options/protection differ')
        backend.geometry()
    def freeze():
        backend.set_watchdog_debug_freeze(True)
        if not backend.watchdog_debug_freeze_value()&(1<<18):raise M.Reject('halt-freeze readback failed')
    def restore():
        qualify()
        if not backend.running():raise M.Reject('cannot restore halt-freeze before RUNNING')
        backend.set_watchdog_debug_freeze(bool(original&(1<<18)))
        actual=backend.watchdog_debug_freeze_value()
        if bool(actual&(1<<18))!=bool(original&(1<<18)):raise M.Reject('original halt-freeze restore failed')
        result['watchdog_debug_freeze_after']=hex(actual)
    def verify_running(expected):
        actual=backend.read_flash()
        if actual!=expected or not backend.running():raise M.Reject('running full2MiB readback mismatch')
        qualify()
        params=backend.watchdog_runtime_parameters()
        if params!=M.WATCHDOG_RUNTIME_EXPECTED:raise M.Reject('production watchdog parameters differ')
        return actual,params
    record('INPUTS_QUALIFIED_NO_DEVICE_WRITE')
    backend.check_cancellation();qualify()
    if not backend.running():raise M.Reject('normal publication requires current RUNNING application')
    original=backend.watchdog_debug_freeze_value();result['watchdog_debug_freeze_before']=hex(original)
    try:
        freeze()
        # The sole prewrite full read IS the fresh rollback backup. There is
        # no second comparison against another preexisting copy of the board.
        backup=backend.read_flash();persist(output,'fresh-full-backup.bin',backup)
        result['backup_sha256']=sha(backup);record('FRESH_FULL_BACKUP_CAPTURED')
        M.guard_valid(plan['guard'],clock());qualify();backend.check_cancellation()
        backend.mark_mutation_started();result['dirty']=True
        persist(output,'TARGET_DIRTY',(plan['contract_sha256']+'\n').encode());record('DIRTY_BEFORE_FLASH_ALGORITHM_LOAD')
        result['erase_chip_calls']+=1;backend.erase_application_once();record('ONE_ERASECHIP_TWO_BANKS_COMPLETE')
        backend.program_application(plan['image']);record('SPECIFIED_BIN_WRITE_COMPLETE')
        backend.reset_and_run();restore()
        actual,params=verify_running(plan['expected'])
        persist(output,'verified-full-flash.bin',actual)
        result.update(flash_verified=True,dirty=False,watchdog_runtime_parameters=params,
                      full_flash_sha256=sha(actual),postreset_verified_at_unix=clock(),
                      expected_build=c['expected_build'],cancellation_deferred_until_safe=backend.cancellation_requested())
        record('BIN_PLUS_FF_FULL2MIB_VERIFIED_RUNTIME_RECEIPT_PENDING')
    except BaseException as error:
        result['failure']=type(error).__name__+': '+str(error)
        result['failed_algorithm_phase']=getattr(backend,'algorithm_phase','not_in_algorithm')
        result['flash_change_possible']=getattr(backend,'flash_change_possible',True)
        result['algorithm_diagnostics_before_recovery']=list(getattr(backend,'algorithm_diagnostics',[]))
        if not result['dirty']:
            try:restore()
            except BaseException as e:result['debug_freeze_restore_pending']=str(e)
            record('REJECTED_BEFORE_FLASH_CHANGE');raise
        try:
            qualify()
            if not getattr(backend,'flash_change_possible',True):
                # Reset/halt/mask or Init failed before the only destructive
                # API. Restore the known application without any erase call.
                backend.reset_and_run();restore()
                actual,params=verify_running(backup)
                persist(output,'unchanged-verified-full-flash.bin',actual)
                result.update(dirty=False,no_flash_change_recovery_verified=True,
                              unchanged_watchdog_runtime_parameters=params)
                record('CPU_OR_INIT_FAILURE_FLASH_UNCHANGED_VERIFIED_NO_ERASE')
                return result
            freeze();backend.halt_confirmed()
            result['erase_chip_calls']+=1;backend.erase_application_once()
            backend.program_application(backup.rstrip(b'\xff') or b'\xff')
            backend.reset_and_run();restore()
            actual,params=verify_running(backup)
            persist(output,'rollback-verified-full-flash.bin',actual)
            result.update(rollback_verified=True,dirty=False,rollback_watchdog_runtime_parameters=params)
            record('FRESH_FULL_BACKUP_ROLLBACK_VERIFIED')
        except BaseException as recovery:
            result['recovery_failure']=type(recovery).__name__+': '+str(recovery)
            result['algorithm_diagnostics_after_recovery']=list(getattr(backend,'algorithm_diagnostics',[]))
            try:
                qualify();freeze();backend.halt_confirmed();freeze()
                result['manual_halted_confirmed']=True
                result['halt_freeze_retained_for_manual_recovery']=True
            except BaseException as e:
                result['manual_state_unknown']=str(e)
            result['manual_recovery_owner']='root'
            record('MANUAL_RECOVERY_REQUIRED_NO_AUTOMATIC_EXTRA_ERASE')
    return result


def hardware(plan,output):
    c=plan['contract'];sys.path.insert(0,str(Path(c['pyocd_root']).resolve()))
    from pyocd.core.helpers import ConnectHelper
    from pyocd.core.session import Session
    from pyocd.core.target import Target
    from pyocd.core import exceptions
    reset=M.select_system_reset_type(Target)
    probes=[q for q in ConnectHelper.get_all_connected_probes(blocking=False) if q.unique_id==plan['identity']['probe_uid']]
    if len(probes)!=1:raise M.Reject('one exact matching probe required')
    project=Path(tempfile.mkdtemp(prefix='whole-flash-',dir=Path(output).parent));empty=project/'empty.py';empty.write_bytes(b'')
    session=Session(probes[0],auto_open=False,options={'target_override':'stm32h743xx','connect_mode':'attach',
      'auto_unlock':False,'no_config':True,'project_dir':str(project),'user_script':str(empty),'pack':None,
      'pack.debug_sequences.enable':False,'resume_on_disconnect':False,'frequency':500000,
      'cache.enable_memory':False,'cache.enable_register':False,'cache.read_code_from_elf':False})
    cancelled={'requested':False};previous={}
    def interrupted(signum,frame):cancelled['requested']=True
    try:
        for sig in (signal.SIGINT,signal.SIGTERM):previous[sig]=signal.signal(sig,interrupted)
        session.open()
        if type(session.target).__module__!='pyocd.target.builtin.target_STM32H743xx':raise M.Reject('unexpected target class')
        for key,value in [('connect_mode','attach'),('auto_unlock',False),('resume_on_disconnect',False)]:
            if session.options.get(key)!=value:raise M.Reject('unsafe session setting')
        checked_flash_objects(session.target)
        backend=Backend(session,None,reset,output,256,(exceptions.TransferFaultError,exceptions.TransferTimeoutError),lambda:cancelled['requested'])
        return publish(plan,backend,output)
    finally:
        session.close()
        for sig,handler in previous.items():signal.signal(sig,handler)


def verify_runtime(plan,result,receipt,now=None):
    now=time.time() if now is None else now;c=plan['contract']
    nonce=receipt.get('hello_boot_nonce','');observed=receipt.get('observed_at_unix',0)
    if (result.get('flash_verified') is not True or result.get('contract_sha256')!=plan['contract_sha256'] or
        receipt.get('source')!='sole_h743_native' or receipt.get('abi_pass_sha256')!=c['abi_pass']['sha256'] or
        receipt.get('publication_contract_sha256')!=plan['contract_sha256'] or
        receipt.get('hello_build')!=c['expected_build'] or receipt.get('runtime_build')!=c['expected_build'] or
        len(nonce)!=32 or not any(x!='0' for x in nonce) or any(x not in '0123456789abcdef' for x in nonce) or
        receipt.get('runtime_boot_nonce')!=nonce or type(receipt.get('host_pid')) is not int or receipt['host_pid']<=1 or
        not result['postreset_verified_at_unix']<=observed<=now or now-observed>300):
        raise M.Reject('sole-host fresh HELLO/RUNTIME receipt does not bind this verified publication')
    return {'runtime_build_verified':True,'pair_complete':False,'scope':'actual sole-reader evidence still required; sensor/load acceptance separate'}


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--contract',type=Path,required=True)
    p.add_argument('--contract-sha256',required=True);p.add_argument('--execute',action='store_true');p.add_argument('--output',type=Path)
    p.add_argument('--runtime-receipt',type=Path);p.add_argument('--runtime-receipt-sha256')
    p.add_argument('--publication-result',type=Path);p.add_argument('--publication-result-sha256')
    a=p.parse_args();plan=load(a.contract,a.contract_sha256,a.execute)
    if a.runtime_receipt:
        if a.execute or not a.publication_result:raise M.Reject('runtime receipt is offline verification')
        result=json.loads(M.bound({'path':str(a.publication_result),'sha256':a.publication_result_sha256}))
        receipt=json.loads(M.bound({'path':str(a.runtime_receipt),'sha256':a.runtime_receipt_sha256}))
        print(json.dumps(verify_runtime(plan,result,receipt)));return 0
    if not a.execute:print(json.dumps({'offline_validated':True,'hardware_access':False,'erase_scope':SCOPE,'runtime_ready':False}));return 0
    if a.output is None or not a.output.is_absolute() or a.output.exists():raise M.Reject('new absolute output directory required')
    result=hardware(plan,a.output);print(json.dumps(result,indent=2));return 0 if result['flash_verified'] else 1


if __name__=='__main__':raise SystemExit(main())
