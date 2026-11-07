"""Shared H743 physical Flash backend for reviewed Rust factory installation.

This module has no CLI, old flat-image contract, backup, rollback, or sector
publisher. It imports no pyOCD and opens no device during import. Only the
factory entrypoint constructs the backend after its explicit contract checks.
"""
import hashlib
import json
import os
from pathlib import Path
import re
import stat
import struct
import time
import tempfile

BASE, SIZE, SECTOR = 0x08000000, 2 * 1024 * 1024, 128 * 1024

OPTIONS = (0x52002018, 0x5200201c, 0x52002028, 0x52002030,
           0x52002038, 0x52002128, 0x52002130, 0x52002138)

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

PAGE = 1024

def persist(directory, name, data):
    directory=Path(directory)
    if isinstance(data,dict):data=(json.dumps(data,indent=2)+"\n").encode()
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

class PyOcdBackend:
    """Bounded target identity/readback/reset primitives; no erase policy."""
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

ALGORITHM_SHA = 'fd8d2fa2542be87e46c4511aa2a1eb83a19713fe31626b662f551518bf35162c'

REQUIRED_PYOCD_FILES = PYOCD_FILES + ('core/soc_target.py','core/core_registers.py','coresight/cortex_m_core_registers.py')

CPU_REGISTERS = ('pc','lr','sp','msp','psp','xpsr','ipsr','control','primask','basepri','faultmask')

CPU_MMIO = {'ICSR':0xe000ed04,'VTOR':0xe000ed08,'CCR':0xe000ed14,
    'SHCSR':0xe000ed24,'CFSR':0xe000ed28,'HFSR':0xe000ed2c,'DFSR':0xe000ed30,
    'MMFAR':0xe000ed34,'BFAR':0xe000ed38,'AFSR':0xe000ed3c,'CPACR':0xe000ed88,
    'MPU_CTRL':0xe000ed94,'FPCCR':0xe000ef34,'FPCAR':0xe000ef38,
    'DTCMCR':0xe000ef94,'ABFSR':0xe000efa8,'OPTSR':0x5200201c,
    'IWDG_PR':0x58004804,'IWDG_RLR':0x58004808,'IWDG_SR':0x5800480c,
    'DBGMCU_APB4FZ1':0x5c001054,'RCC_RSR':0x580244d0,'FLASH_SR1':0x52002010,'FLASH_SR2':0x52002110}

def validate_identity(identity):
    options={int(a,0):int(v,0) for a,v in identity['registers'].items()}
    if (identity.get('flash_size_kib')!=2048 or identity.get('rdp')!='0xaa' or
        identity.get('swap_bank') is not False or int(identity['device_id'],0)&0xfff!=0x450 or
        set(options)!=set(OPTIONS) or (options[0x5200201c]>>8)&255!=0xaa or
        options[0x5200201c]&(1<<31) or not options[0x5200201c]&(1<<4) or any(options[x]&255!=255 for x in OPTIONS[2:])):
        raise Reject('unsupported H743 identity/RDP/swap/protected Flash geometry')
    return options

def checked_flash_objects(target):
    regions=[r for r in target.memory_map if r.is_flash]
    if [(r.start,r.length,r.blocksize) for r in regions]!=[(BASE,SIZE//2,131072),(BASE+SIZE//2,SIZE//2,131072)]:
        raise Reject('actual two-bank user Flash geometry differs')
    for r in regions:
        if (r.flash is None or r.flash.flash_algo!=r.algo or sha(algorithm_blob(r.algo))!=ALGORITHM_SHA or
                r.algo.get('pc_eraseAll')!=0x200000c9 or r.page_size!=PAGE):
            raise Reject('active original EraseChip/program algorithm differs')
    return regions

class Backend(PyOcdBackend):
    def __init__(self,*args,**kwargs):
        super().__init__(*args,**kwargs)
        self.algorithm_phase='idle'
        self.erase_chip_calls=0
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
        raise Reject('HALTED state not confirmed after maintenance halt')

    def prepare_ram_algorithm(self):
        self.ram_context_ready=False
        self.phase_call('prepare.freeze_before_halt',lambda:self.set_watchdog_debug_freeze(True))
        self.phase_call('prepare.halt_application',self.halt_confirmed)
        self.diagnostic_snapshot('prepare.application_context_before_reset')
        self.phase_call('prepare.explicit_sysresetreq',lambda:self.target.reset_and_halt(self.reset_type))
        if self.target.get_state().name!='HALTED':
            self.phase_call('prepare.reset_halt_readback',lambda:(_ for _ in ()).throw(Reject('system reset did not return exact HALTED')))
        self.phase_call('prepare.freeze_readback',lambda:self.set_watchdog_debug_freeze(True))
        self.phase_call('prepare.mask_interrupts',lambda:self.target.write_core_register_raw('primask',1))
        self.target.flush()
        baseline=self.diagnostic_snapshot('prepare.clean_reset_baseline')
        def validate():
            regs,mmio=baseline['registers'],baseline['mmio']
            if (baseline.get('state')!='HALTED' or regs.get('ipsr')!=0 or regs.get('control')!=0 or
                regs.get('primask')!=1 or regs.get('basepri')!=0 or regs.get('faultmask')!=0 or
                regs.get('xpsr',0)&0x010001ff!=0x01000000):
                raise Reject('RAM algorithm requires halted privileged Thread/MSP, no FP context, PRIMASK1 and other masks0')
            if (mmio.get('CCR',0xffffffff)&((1<<16)|(1<<17)) or mmio.get('MPU_CTRL',0xffffffff)&1 or
                mmio.get('FPCCR',0xffffffff)&1 or not mmio.get('DTCMCR',0)&1 or
                mmio.get('VTOR') not in (0,BASE) or not mmio.get('OPTSR',0)&(1<<4) or
                not mmio.get('DBGMCU_APB4FZ1',0)&(1<<18)):
                raise Reject('reset cache/MPU/FPU-lazy/DTCM/vector/software-IWDG baseline is not qualified')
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

    def erase_user_flash_once(self):
        self.prepare_ram_algorithm()
        flash=checked_flash_objects(self.target)[0].flash
        self.phase_call('erase.init',lambda:flash.init(flash.Operation.ERASE,reset=False))
        self.phase_call('erase.intent',self.mark_erase_intent)
        self.erase_chip_calls+=1
        self.phase_call('erase.all',flash.erase_all)
        self.phase_call('erase.cleanup',flash.cleanup)

    def program_image(self,blob):
        if not 0<len(blob)<=SIZE:raise Reject('application write size')
        if not self.ram_context_ready:raise Reject('RAM context must be explicitly prepared before program')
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

