"""No device enumeration: factory binding and reviewed-backend transaction fakes."""
import copy
import hashlib
import importlib.util
import json
from pathlib import Path
import struct
import tempfile
import time
import unittest
from unittest.mock import patch

HERE=Path(__file__).parent
spec=importlib.util.spec_from_file_location('factory_publisher',HERE/'h743_flash_factory.py');m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)
spec=importlib.util.spec_from_file_location('reviewed_whole_tests',HERE/'test_flash_backend.py');old=importlib.util.module_from_spec(spec);spec.loader.exec_module(old)
from h743_boot_cli import crc32c
from build_factory_image import manifest_word
from types import SimpleNamespace


class Fake(old.MemoryBackend):
 def boot_options(self):return self.plan['boot_options']


class FactoryTests(unittest.TestCase):
 def setUp(self):
  self.temp=tempfile.TemporaryDirectory();self.root=Path(self.temp.name);self.now=time.time()
  self.boot=struct.pack('<II',0x24080000,m.BASE+9)+b'B'*56
  self.app=struct.pack('<II',0x24080000,0x08020009)+b'fake-build\0'+b'A'*109
  self.image=bytearray(b'\xff'*m.SIZE);self.image[:len(self.boot)]=self.boot
  self.image[0x20000:0x20000+len(self.app)]=self.app
  self.image[0x1bffe0:0x1c0000]=manifest_word(SimpleNamespace(slot='A',data=self.app,crc=crc32c(self.app)))
  self.guard={'can_sender_count':0,'schema':'h743-factory-maintenance-guard-v1','observed_at_unix':self.now-1,'expires_at_unix':self.now+299}
  for key in ('root_reviewed','localization_interruption_authorized','single_can_sender_verified','h743_serial_reader_stopped'):self.guard[key]=True
  self.identity=json.loads((HERE/'fixtures/h743_identity.json').read_text());self.identity['boot_registers']={'0x52002040':'0x1ff00800'}
  self.plan={'contract':{'expected_build':'fake-build'},'contract_sha256':'c'*64,'image':bytes(self.image),'expected':bytes(self.image),'identity':self.identity,'options':{int(k,0):int(v,0) for k,v in self.identity['registers'].items()},'boot_options':{0x52002040:0x1ff00800},'guard':self.guard}
 def tearDown(self):self.temp.cleanup()
 def test_exact_factory_layout_rejects_wrong_commit_gap_slot_or_old_flat_image(self):
  m.validate_factory(bytes(self.image),self.boot,self.app)
  for offset in (len(self.boot),0x20000+len(self.app),0x1bffe0,0x1c0000,m.SIZE-1):
   bad=self.image.copy();bad[offset]^=1
   with self.subTest(offset=offset),self.assertRaises(m.B.Reject):m.validate_factory(bytes(bad),self.boot,self.app)
  with self.assertRaises(m.B.Reject):m.validate_factory(bytes(self.image[:-1]),self.boot,self.app)
  wrong=self.app[:4]+struct.pack('<I',m.BASE+9)+self.app[8:]
  with self.assertRaises(m.B.Reject):m.validate_factory(bytes(self.image),self.boot,wrong)
 def test_transaction_one_erase_one_factory_write_one_postreset_read_no_backup(self):
  backend=Fake(self.plan);result=m.publish(self.plan,backend,self.root/'journal')
  self.assertTrue(result['flash_verified']);self.assertFalse(result['runtime_build_verified']);self.assertFalse(result['pair_complete'])
  self.assertEqual(backend.erases,1);self.assertEqual(backend.writes,[m.SIZE]);self.assertEqual(backend.read_states,[(1,1,'RUNNING')]);self.assertEqual(backend.resets,1)
  self.assertEqual(bytes(backend.memory),bytes(self.image));self.assertFalse((self.root/'journal/fresh-full-backup.bin').exists())
  self.assertEqual(backend.freeze,0x80000000)
 def test_program_failure_no_flash_read_retry_reset_or_rollback(self):
  backend=Fake(self.plan,fail=True);result=m.publish(self.plan,backend,self.root/'journal')
  self.assertFalse(result['flash_verified']);self.assertTrue(result['dirty']);self.assertTrue(result['manual_halted_confirmed'])
  self.assertEqual((backend.erases,backend.writes,backend.reads,backend.resets),(1,[m.SIZE],0,0));self.assertEqual(backend.state,'HALTED')
 def test_readback_failure_preserves_first_read_and_halts_without_retry(self):
  class Corrupt(Fake):
   def read_flash(self):
    value=super().read_flash();return bytes([value[0]^1])+value[1:]
  backend=Corrupt(self.plan);result=m.publish(self.plan,backend,self.root/'journal')
  self.assertTrue(result['dirty']);self.assertTrue(result['manual_halted_confirmed'])
  self.assertEqual((backend.erases,backend.reads,backend.resets),(1,1,1));self.assertEqual(backend.writes,[m.SIZE])
 def test_missing_fresh_guard_rejects_before_halt_erase_program(self):
  for key in ('root_reviewed','localization_interruption_authorized','single_can_sender_verified','h743_serial_reader_stopped'):
   with self.subTest(key=key):
    plan=copy.deepcopy(self.plan);plan['guard'][key]=False;backend=Fake(plan)
    with self.assertRaises(m.B.Reject):m.publish(plan,backend,self.root/('journal-'+key))
    self.assertEqual((backend.erases,backend.writes,backend.resets),(0,[],0));self.assertEqual(backend.state,'RUNNING')
 def test_wrong_live_mcu_rejected_before_debug_freeze_or_writes(self):
  class Wrong(Fake):
   def identity(self):return dict(self.plan['identity'],mcu_uid='00'*12)
  backend=Wrong(self.plan)
  with self.assertRaises(m.B.Reject):m.publish(self.plan,backend,self.root/'journal')
  self.assertEqual((backend.erases,backend.writes,backend.resets),(0,[],0));self.assertEqual(backend.freeze,0x80000000)
 def put(self,name,value):
  p=self.root/name;p.parent.mkdir(parents=True,exist_ok=True)
  raw=(json.dumps(value,sort_keys=True)+'\n').encode() if isinstance(value,dict) else value
  p.write_bytes(raw);return {'path':str(p),'sha256':m.sha(raw),'bytes':len(raw)}
 def fixture_contract(self):
  proto=b'fake canonical proto'
  files={}
  for path in ['H743_Localization_Fusion_CAN_Final/'+name for name in m.MCU_REQUIRED]+['yinxicar-tree-support-main/protocol/h743/v3/h743.proto']:
   value=proto if path.endswith('.proto') else b'controlled fake source';files[path]=self.put(path,value)['sha256']
  source={'source_files':[{'path':k,'sha256':v} for k,v in files.items()]}
  host_source={'source_sha256':'f'*64,'files':{'protocol/h743/v3/h743.proto':m.sha(proto)}}
  stage=self.root/'host-stage'
  native=self.put('host-stage/install/pkg/lib/native',b'compiled native ELF')
  codec=self.put('host-stage/install/pkg/h743_pb2.py',b'generated codec')
  install={str(Path(row['path']).relative_to(stage/'install')):{'sha256':row['sha256'],'size':row['bytes']} for row in (native,codec)}
  gate=self.put('host-stage/gate-build/native_abi_gate',b'ABI gate ELF')
  abi={'passed':True,'finalized':True,'source_sha256':'f'*64,'native_gate_sha256':gate['sha256']}
  for key,name,data in [('runtime_environment','runtime-env.json',{}),('install_manifest','install-manifest.json',install),('private_profile_plan','private-profile-plan.json',{})]:abi[key]=self.put('host-stage/'+name,data)
  host_source=self.put('host-stage/source-manifest.json',host_source)
  host_abi=self.put('host-stage/ABI-PASS.json',abi)
  profile=self.put('inputs/profile.json',{'vehicle_geometry':{'wheel_radius_m':0.325,'units':{'length':'m'}}})
  generated=self.put('inputs/wheel_geometry.rs',b'pub const WHEEL_RADIUS_M: f64 = f64::from_bits(0x3fd4cccccccccccd);\npub const WHEEL_DIAMETER_M: f32 = f32::from_bits(0x3f266666);\n')
  app=self.put('images/app-a.bin',self.app)
  receipt=self.put('inputs/profile-receipt.json',{'schema':'h743-wheel-geometry-build-v1','profile_sha256':profile['sha256'],'generated_sha256':generated['sha256'],'runtime_profile_io':False,'wheel_diameter_f32_bits':'0x3f266666'})
  source_descriptor=self.put('inputs/mcu-source.json',source)
  release=self.put('inputs/release.json',{'images':{'A':{'sha256':app['sha256'],'wheel_profile_sha256':profile['sha256']}},'active_boot':{'sha256':m.sha(self.boot)},'geometry_receipt_sha256':receipt['sha256'],'source_manifest_sha256':source_descriptor['sha256']})
  c={'schema':'h743-rust-factory-publication-v1','template_not_executable':False,'publisher_sha256':m.sha(Path(m.__file__).read_bytes()),'user_flash_scope':m.SCOPE,'layout':m.LAYOUT,'execution_policy':m.POLICY,'repository_root':str(self.root),'factory_bin':self.put('images/factory.bin',bytes(self.image)),'bootloader_bin':self.put('images/boot.bin',self.boot),'app_a_bin':app,'public_proto':self.put('inputs/h743.proto',proto),'mcu_source_manifest':source_descriptor,'host_source_manifest':host_source,'host_abi':host_abi,'identity':self.put('inputs/identity.json',self.identity),'current_app_observation':self.put('inputs/current-app.json',{'device_uid':self.identity['mcu_uid'],'build':'old-build'}),'profile':profile,'wheel_geometry':generated,'profile_build_receipt':receipt,'firmware_release':release,'expected_build':'fake-build','temporary_debug_watchdog_freeze':m.B.WATCHDOG_AUTH,'watchdog_runtime_expected':m.B.WATCHDOG_RUNTIME_EXPECTED,'erase_all_review':self.put('inputs/erase-review.json',{'schema':'h743-whole-erase-thumb-review-v1','passed':True,'algorithm_blob_sha256':m.B.ALGORITHM_SHA,'erase_chip_calls':1,'erased_banks':[1,2],'user_flash_range':{'base':m.BASE,'bytes':m.SIZE},'options_or_otp_or_system_rom_written':False}),'pyocd_root':str(self.root/'vendor'),'pyocd_source_hashes':{}}
  for name in m.B.REQUIRED_PYOCD_FILES:c['pyocd_source_hashes'][name]=self.put('vendor/pyocd/'+name,b'# fake dependency')['sha256']
  return c
 def load_contract(self,c,execute=False):
  descriptor=self.put('contract.json',c);return m.load(Path(descriptor['path']),descriptor['sha256'],execute)
 def test_load_factory_binds_source_pair_profile_identity_and_never_opens_hardware(self):
  c=self.fixture_contract();plan=self.load_contract(c)
  self.assertEqual(plan['image'],bytes(self.image));self.assertIsNone(plan['guard']);self.assertEqual(plan['source_files_checked'],len(m.MCU_REQUIRED)+1)
 def test_old_scope_or_wrong_build_or_profile_receipt_rejected(self):
  c=self.fixture_contract()
  for mutate in [lambda x:x.update(schema='h743-whole-application-publication-v2'),lambda x:x.update(user_flash_scope={'purpose':'retired_flat_application'}),lambda x:x.update(expected_build='not-in-image'),lambda x:x.update(publisher_sha256='0'*64),lambda x:x.update(layout=dict(m.LAYOUT,app_b_initial='preserve'))]:
   bad=copy.deepcopy(c);mutate(bad)
   with self.assertRaises(m.B.Reject):self.load_contract(bad)
 def test_source_or_library_change_rejected_before_hardware(self):
  c=self.fixture_contract();Path(c['repository_root'],'H743_Localization_Fusion_CAN_Final/rust/app_a/src/main.rs').write_bytes(b'changed')
  with self.assertRaises(m.B.Reject):self.load_contract(c)
  c=self.fixture_contract();(Path(c['pyocd_root'])/'pyocd'/m.B.REQUIRED_PYOCD_FILES[0]).write_bytes(b'changed')
  with self.assertRaises(m.B.Reject):self.load_contract(c)
 def test_execute_requires_fresh_bound_guard_and_finalized_template(self):
  c=self.fixture_contract();c['fresh_guard']=self.put('inputs/guard.json',self.guard)
  self.assertIsNotNone(self.load_contract(c,True)['guard'])
  bad=copy.deepcopy(c);bad['template_not_executable']=True
  with self.assertRaises(m.B.Reject):self.load_contract(bad,True)
  expired=dict(self.guard,expires_at_unix=self.now-1);bad=copy.deepcopy(c);bad['fresh_guard']=self.put('inputs/old-guard.json',expired)
  with self.assertRaises(m.B.Reject):self.load_contract(bad,True)

 def test_halt_failure_is_owned_unknown_state_not_false_halted_claim(self):
  class HaltFailure(Fake):
   def program_image(self,blob):super().program_image(blob)
   def read_flash(self):
    value=super().read_flash();return bytes([value[0]^1])+value[1:]
   def halt_confirmed(self):raise RuntimeError('injected halt readback unavailable')
  f=HaltFailure(self.plan);r=m.publish(self.plan,f,self.root/'journal')
  self.assertTrue(r['dirty']);self.assertFalse(r['manual_halted_confirmed']);self.assertIn('manual_state_unknown',r);self.assertEqual(r['manual_recovery_owner'],'root')

 def test_prepare_failure_halts_without_claiming_unchanged_or_trying_reset(self):
  class PreparationFailure(Fake):
   flash_change_possible=False
   def erase_user_flash_once(self):raise RuntimeError('clean baseline rejected before flash init')
  f=PreparationFailure(self.plan);r=m.publish(self.plan,f,self.root/'journal')
  self.assertFalse(r['flash_verified']);self.assertFalse(r['flash_change_possible']);self.assertTrue(r['dirty']);self.assertEqual(r['erase_chip_calls'],0)
  self.assertNotIn('no_flash_change_recovery_verified',r)
  self.assertEqual(f.erases,0);self.assertEqual(f.writes,[]);self.assertEqual(f.reads,0)
  self.assertEqual(f.resets,0);self.assertTrue(r['manual_halted_confirmed'])
  self.assertTrue(f.freeze&(1<<18));self.assertEqual(r['manual_recovery_owner'],'root')

 def test_final_journal_failure_preserves_dirty_and_halts_after_verified_write(self):
  original=m.persist;failed=False
  def fail_final_once(directory,name,value):
   nonlocal failed
   if name=='result.json' and isinstance(value,dict) and value.get('flash_verified') and not failed:
    failed=True
    raise OSError('injected final journal failure')
   return original(directory,name,value)
  f=Fake(self.plan)
  with patch.object(m,'persist',side_effect=fail_final_once):r=m.publish(self.plan,f,self.root/'journal')
  self.assertTrue(failed);self.assertTrue(r['dirty']);self.assertFalse(r['flash_verified'])
  self.assertTrue(r['manual_halted_confirmed']);self.assertEqual(r['manual_recovery_owner'],'root')
  self.assertEqual(f.state,'HALTED');self.assertTrue(f.freeze&(1<<18))
  self.assertEqual(f.erases,1);self.assertEqual(f.writes,[m.SIZE])
  self.assertEqual(f.reads,1);self.assertEqual(f.resets,1)
  self.assertNotIn('REJECTED_BEFORE_FLASH_CHANGE',r['events'])
  saved=json.loads((self.root/'journal'/'result.json').read_text())
  self.assertTrue(saved['dirty']);self.assertFalse(saved['flash_verified'])



class BindingNegativeTests(unittest.TestCase):
 setUp=FactoryTests.setUp
 tearDown=FactoryTests.tearDown
 put=FactoryTests.put
 fixture_contract=FactoryTests.fixture_contract
 load_contract=FactoryTests.load_contract
 def test_production_startup_and_boot_entry_drift_rejected(self):
  for name in ('rust/platform/src/runtime.rs','rust/boot/src/lib.rs','rust/boot_contract/src/runtime.rs','rust/linker/boot.x','rust/Cargo.lock'):
   c=self.fixture_contract();(self.root/'H743_Localization_Fusion_CAN_Final'/name).write_bytes(b'changed')
   with self.subTest(name=name),self.assertRaises(m.B.Reject):self.load_contract(c)
 def test_omitted_or_new_production_input_rejected(self):
  c=self.fixture_contract();source=json.loads(Path(c['mcu_source_manifest']['path']).read_text());source['source_files']=[r for r in source['source_files'] if not r['path'].endswith('platform/src/runtime.rs')];c['mcu_source_manifest']=self.put('inputs/mcu-source.json',source)
  with self.assertRaises(m.B.Reject):self.load_contract(c)
  c=self.fixture_contract();self.put('H743_Localization_Fusion_CAN_Final/rust/platform/src/new_input.rs',b'new input')
  with self.assertRaises(m.B.Reject):self.load_contract(c)
 def test_host_abi_dependencies_and_installed_artifacts_reject_drift(self):
  for name in ('runtime-env.json','install-manifest.json','private-profile-plan.json','install/pkg/lib/native','install/pkg/h743_pb2.py','gate-build/native_abi_gate'):
   c=self.fixture_contract();(self.root/'host-stage'/name).write_bytes(b'changed')
   with self.subTest(name=name),self.assertRaises(m.B.Reject):self.load_contract(c)
 def test_host_descriptor_escape_and_missing_dependency_rejected(self):
  for key in ('runtime_environment','install_manifest','private_profile_plan'):
   c=self.fixture_contract();abi=json.loads(Path(c['host_abi']['path']).read_text());abi.pop(key);c['host_abi']=self.put('host-stage/ABI-PASS.json',abi)
   with self.subTest(key=key),self.assertRaises(m.B.Reject):self.load_contract(c)
  c=self.fixture_contract();self.put('host-stage/install/pkg/extra',b'unreviewed')
  with self.assertRaises(m.B.Reject):self.load_contract(c)
 def test_guard_accepts_zero_or_one_sender_and_rejects_duplicates(self):
  for count in (0,1):m.guard_valid(dict(self.guard,can_sender_count=count),self.now)
  for count in (None,True,2,-1):
   with self.assertRaises(m.B.Reject):m.guard_valid(dict(self.guard,can_sender_count=count),self.now)
 def test_boot_address_mismatch_before_any_write(self):
  c=self.fixture_contract();identity=dict(self.identity,boot_registers={'0x52002040':'0x1ff00804'});c['identity']=self.put('inputs/identity.json',identity)
  with self.assertRaises(m.B.Reject):self.load_contract(c)
  class WrongBoot(Fake):
   def boot_options(self):return {0x52002040:0x1ff00804}
  backend=WrongBoot(self.plan)
  with self.assertRaises(m.B.Reject):m.publish(self.plan,backend,self.root/'journal')
  self.assertEqual((backend.erases,backend.writes,backend.resets),(0,[],0))
 def test_mutable_cli_layout_cannot_expand_factory_app_capacity(self):
  import h743_boot_cli
  previous=h743_boot_cli.SLOTS['A'];h743_boot_cli.SLOTS['A']=(1,0x08020000,0x200000)
  try:
   app=self.app+b'A'*(m.LAYOUT['app_a_bytes']-len(self.app))
   with self.assertRaises(m.B.Reject):m.validate_factory(bytes(self.image),self.boot,app)
  finally:h743_boot_cli.SLOTS['A']=previous


if __name__=='__main__':unittest.main()
