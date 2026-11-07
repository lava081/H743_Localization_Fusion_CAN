"""Offline tests for the current factory physical Flash backend; no devices."""
import ast,copy,hashlib,importlib.util,json,os,sys,tempfile,unittest
from pathlib import Path
from types import SimpleNamespace
spec=importlib.util.spec_from_file_location('flash_backend',Path(__file__).with_name('h743_flash_backend.py'))
m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)
VENDOR=Path(os.environ.get('H743_PYOCD_ROOT',str(Path(__file__).resolve().parents[3]/'.runtime/vendor/pyocd')))


def dependency_algorithm():
 # Read a hash-pinned upstream dependency, never a tracked compiled fixture or
 # a converted hex/base64 representation. This does not import/enumerate pyOCD.
 path=VENDOR/'pyocd/target/builtin/target_STM32H743xx.py'
 if not path.is_file():raise unittest.SkipTest('hash-pinned local pyOCD dependency unavailable; vendor CPU/API case requires .runtime/vendor/pyocd')
 raw=path.read_bytes()
 assert hashlib.sha256(raw).hexdigest()=='a70ed6a621e46c16b697697aa4cd45f64281fdd143339aef3d74b66b1e40858b'
 tree=ast.parse(raw)
 value=next(n.value for n in tree.body if isinstance(n,ast.Assign) and any(isinstance(x,ast.Name) and x.id=='FLASH_ALGO' for x in n.targets))
 assert not any(isinstance(n,(ast.Name,ast.Call,ast.Attribute)) for n in ast.walk(value))
 algo=eval(compile(ast.Expression(value),str(path),'eval'),{'__builtins__':{}})
 assert m.sha(m.algorithm_blob(algo))==m.ALGORITHM_SHA
 return algo

class CpuTarget:
 def __init__(self):
  self.calls=[];self.state='RUNNING';self.memory_map=[];self.regs={'ipsr':16,'control':4,'primask':0,'xpsr':0x01000010,'basepri':0,'faultmask':0,'msp':0x24001000,'psp':0,'sp':0x24001000,'pc':m.BASE+1,'lr':0xfffffff9}
  self.mmio={a:0 for a in m.CPU_MMIO.values()};self.mmio[0xe000ef94]=1;self.mmio[0x5200201c]=0x0bc6aaf0
  self.reset_state='HALTED';self.bad_regs={};self.bad_mmio={};self.drop_primask=False
  self.session=SimpleNamespace(context_state=SimpleNamespace(current_flash_algo=None),options={})
 def get_state(self):return SimpleNamespace(name=self.state)
 def halt(self):self.calls.append(('halt',));self.state='HALTED'
 def reset_and_halt(self,kind):
  self.calls.append(('reset_and_halt',kind));self.state=self.reset_state
  self.regs.update(ipsr=0,control=0,primask=0,basepri=0,faultmask=0,xpsr=0x01000000)
  self.regs.update(self.bad_regs);self.mmio.update(self.bad_mmio)
 def read_core_register_raw(self,name):return self.regs.get(name,0)
 def write_core_register_raw(self,name,value):
  self.calls.append(('core_write',name,value))
  if not (name=='primask' and self.drop_primask):self.regs[name]=value
 def read32(self,address):return self.mmio.get(address,0)
 def write32(self,address,value):self.calls.append(('write32',address,value));self.mmio[address]=value
 def flush(self):pass
 def read_memory_block8(self,address,length):return bytes(length)
 def write_memory_block32(self,address,data):self.calls.append(('ram_load',address,len(data)))
 def write_memory_block8(self,address,data):self.calls.append(('ram_page',address,len(data)))

def fake_cpu_backend():
 target=CpuTarget();algo=dependency_algorithm()
 class Flash:
  Operation=SimpleNamespace(ERASE='erase',PROGRAM='program')
  def __init__(self,target,algo):self.target=target;self.flash_algo=copy.deepcopy(algo);self.region=None
  def init(self,op,reset=False):
   target.calls.append(('init',self.region.start,op,reset))
   target.calls.append(('ram_load',self.flash_algo['load_address'],len(self.flash_algo['instructions'])))
   if getattr(target,'fail_init',False):
    target.regs['ipsr']=3;target.mmio[0xe000ed28]=0x8200;target.mmio[0xe000ed2c]=0x40000000
    raise RuntimeError('first_init_fault')
  def erase_all(self):target.calls.append(('erase_all',self.region.start))
  def cleanup(self):
   target.calls.append(('cleanup',self.region.start))
   if getattr(target,'fail_cleanup',False):raise RuntimeError('cleanup_fault')
  def program_page(self,address,page):
   target.calls.append(('page',self.region.start,address,len(page)))
   if getattr(target,'fail_program',False):raise RuntimeError('page_fault')
 for bank in range(2):
  f=Flash(target,algo);region=SimpleNamespace(is_flash=True,start=m.BASE+bank*m.SIZE//2,length=m.SIZE//2,blocksize=131072,page_size=1024,algo=f.flash_algo,flash=f,flash_class=Flash);f.region=region;target.memory_map.append(region)
 target.session.target=target
 return m.Backend(target.session,None,'SYSRESETREQ'),target

class MemoryBackend:
 def __init__(self,plan,fail=False):
  self.plan=plan;self.memory=bytearray(b'\x53'*m.SIZE);self.memory[0:8]=(0x24080000).to_bytes(4,'little')+(m.BASE+9).to_bytes(4,'little')
  self.freeze=0x80000000;self.state='RUNNING';self.reads=0;self.read_states=[];self.resets=0;self.erases=0;self.erase_chip_calls=0;self.writes=[];self.fail=fail;self.mutation=False;self.cancel=False
 def identity(self):return self.plan['identity']
 def options(self):return self.plan['options']
 def geometry(self):pass
 def running(self):return self.state=='RUNNING'
 def watchdog_debug_freeze_value(self):return self.freeze
 def set_watchdog_debug_freeze(self,on):self.freeze=self.freeze|(1<<18) if on else self.freeze&~(1<<18)
 def watchdog_runtime_parameters(self):return dict(m.WATCHDOG_RUNTIME_EXPECTED)
 def check_cancellation(self):
  if self.cancel and not self.mutation:raise InterruptedError('cancel boundary')
 def mark_mutation_started(self):self.check_cancellation();self.mutation=True
 def cancellation_requested(self):return self.cancel
 def read_flash(self):self.reads+=1;self.read_states.append((self.erases,len(self.writes),self.state));return bytes(self.memory)
 def erase_user_flash_once(self):self.state='HALTED';self.erases+=1;self.erase_chip_calls+=1;self.memory[:]=b'\xff'*m.SIZE
 def program_image(self,blob):
  self.writes.append(len(blob));self.memory[:len(blob)]=blob
  if self.fail:raise RuntimeError('injected program failure')
 def reset_and_run(self):self.resets+=1;self.state='RUNNING'
 def halt(self):self.state='HALTED'
 def halt_confirmed(self):self.halt()

class BackendTests(unittest.TestCase):
 def setUp(self):
  self.temp=tempfile.TemporaryDirectory();self.out=Path(self.temp.name)/"journal"
 def tearDown(self):self.temp.cleanup()
 def test_real_backend_erases_once_then_writes_pages_without_loader_or_second_erase(self):
  backend,target=fake_cpu_backend();old=[r.flash for r in target.memory_map]
  target.session.context_state.current_flash_algo=old[0]
  backend.erase_user_flash_once();backend.program_image(b'\x04'*(m.SIZE//2+1))
  calls=target.calls
  self.assertEqual([x for x in calls if x[0]=='erase_all'],[('erase_all',m.BASE)])
  pages=[x for x in calls if x[0]=='page'];self.assertEqual(len(pages),1025);self.assertEqual(pages[-1],('page',m.BASE+m.SIZE//2,m.BASE+m.SIZE//2,1024))
  self.assertEqual(len([x for x in calls if x[0]=='reset_and_halt']),1)
  reset=next(i for i,x in enumerate(calls) if x[0]=='reset_and_halt');mask=next(i for i,x in enumerate(calls) if x[:2]==('core_write','primask'));ram=next(i for i,x in enumerate(calls) if x[0]=='ram_load')
  self.assertLess(reset,mask);self.assertLess(mask,ram);self.assertEqual(target.regs['primask'],1)
  self.assertTrue(all(r.flash is not old[i] for i,r in enumerate(target.memory_map)))

 def test_bad_reset_or_cpu_baseline_rejected_before_any_ram_load(self):
  cases=[('state','RUNNING'),('ipsr',3),('control',4),('primask',0),('basepri',16),('faultmask',1),('xpsr',0),('CCR',1<<16),('MPU_CTRL',1),('FPCCR',1),('DTCMCR',0)]
  for name,value in cases:
   with self.subTest(name=name):
    backend,target=fake_cpu_backend()
    if name=='state':target.reset_state=value
    elif name=='primask':target.drop_primask=True
    elif name in m.CPU_REGISTERS:target.bad_regs[name]=value
    else:target.bad_mmio[m.CPU_MMIO[name]]=value
    with self.assertRaises(m.Reject):backend.erase_user_flash_once()
    self.assertFalse(any(x[0] in ('ram_load','erase_all') for x in target.calls))
    self.assertTrue(backend.algorithm_diagnostics)

 def test_first_init_fault_is_snapshotted_before_cleanup_or_recovery_reset(self):
  backend,target=fake_cpu_backend();backend.read_directory=self.out;self.out.mkdir();target.fail_init=True;target.fail_cleanup=True
  with self.assertRaisesRegex(RuntimeError,'first_init_fault'):backend.erase_user_flash_once()
  row=backend.algorithm_diagnostics[-1]
  self.assertEqual(backend.erase_chip_calls,0);self.assertEqual(row['phase'],'erase.init');self.assertEqual(row['registers']['ipsr'],3);self.assertEqual(row['mmio']['CFSR'],0x8200)
  self.assertIn('RCC_RSR',row['mmio']);self.assertGreaterEqual(row['snapshot_captured_monotonic'],row['phase_started_monotonic']);self.assertGreaterEqual(row['phase_elapsed_monotonic_seconds_before_snapshot'],0)
  self.assertFalse(any(x[0]=='cleanup' for x in target.calls));self.assertFalse(backend.ram_context_ready)
  target.fail_init=False;target.fail_cleanup=False
  backend.erase_user_flash_once()
  self.assertEqual(len([x for x in target.calls if x[0]=='reset_and_halt']),2)
  saved=json.loads((self.out/'cpu-003.json').read_text());self.assertEqual(saved['phase'],'erase.init')

 def test_cleanup_and_page_failures_have_distinct_original_phases(self):
  backend,target=fake_cpu_backend();target.fail_cleanup=True
  with self.assertRaisesRegex(RuntimeError,'cleanup_fault'):backend.erase_user_flash_once()
  self.assertEqual(backend.algorithm_diagnostics[-1]['phase'],'erase.cleanup')
  target.fail_cleanup=False;backend.erase_user_flash_once();target.calls.clear();target.fail_program=True
  with self.assertRaisesRegex(RuntimeError,'page_fault'):backend.program_image(b'abc')
  self.assertEqual(backend.algorithm_diagnostics[-1]['phase'],'program.page.08000000')
  self.assertFalse(any(x[0]=='cleanup' for x in target.calls))

 def test_real_vendor_flash_init_receives_clean_prepared_context(self):
  algo=dependency_algorithm()
  vendor=VENDOR
  sys.path.insert(0,str(vendor))
  from pyocd.flash.flash import Flash
  from pyocd.core.memory_map import FlashRegion,MemoryMap
  target=CpuTarget()
  class SpyFlash(Flash):
   def _call_function_and_wait(self,pc,*args,**kwargs):
    self.target.calls.append(('real_api_call',pc))
    if self.target.regs['primask']!=1 or self.target.regs['ipsr']!=0:raise AssertionError('unsafe real API context')
    return 0
  regions=[]
  for bank in range(2):
   region=FlashRegion(start=m.BASE+bank*m.SIZE//2,length=m.SIZE//2,sector_size=131072,page_size=1024,algo=copy.deepcopy(algo),flash_class=SpyFlash)
   region.flash=SpyFlash(target,region.algo);region.flash.region=region;regions.append(region)
  target.memory_map=MemoryMap(*regions)
  for region in target.memory_map:
   region.flash=SpyFlash(target,region.algo);region.flash.region=region
  target.session.target=target
  backend=m.Backend(target.session,None,'SYSRESETREQ');backend.erase_user_flash_once();backend.program_image(b'abc')
  self.assertEqual(len([x for x in target.calls if x[:2]==('real_api_call',0x200000c9)]),1)
  self.assertEqual(len([x for x in target.calls if x[0]=='reset_and_halt']),1)
  self.assertEqual(len([x for x in target.calls if x[0]=='ram_load']),2)

 def test_protection_registers_checked_beyond_metadata_labels(self):
  path=Path(__file__).parent/'fixtures/h743_identity.json';import json
  identity=json.loads(path.read_text());m.validate_identity(identity)
  for address,value in [('0x5200201c','0xbc6bbf0'),('0x5200201c','0x8bc6aaf0'),('0x52002038','0xfe'),('0x5200201c','0xbc6aae0')]:
   bad=copy.deepcopy(identity);bad['registers'][address]=value
   with self.assertRaises(m.Reject):m.validate_identity(bad)


if __name__=='__main__':unittest.main(verbosity=2)
