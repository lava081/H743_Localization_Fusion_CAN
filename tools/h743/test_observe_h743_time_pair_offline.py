"""Pure negative/positive receipt checks: no ROS imports or device operations."""
import copy
import hashlib
import importlib.util
import json
from pathlib import Path
import tempfile

p=Path(__file__).with_name('observe_h743_time_pair.py')
spec=importlib.util.spec_from_file_location('readonly_observer',p)
m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)
m.self_test()
# Three bounded descriptor fixtures replace the original machine-local stage.
with tempfile.TemporaryDirectory(prefix='observer-descriptors-') as fixture_dir:
 run=Path(fixture_dir)
 fixture_values={'runtime-env.json':{'ROS_DOMAIN_ID':'9'},'private-profile-plan.json':{'mode':'0600'},'install-manifest.json':{'module.py':{'size':1,'sha256':'a'*64}}}
 for name,value in fixture_values.items():
  file=run/name;file.write_text(json.dumps(value));row=m.descriptor(file)
  assert m.bound_json(row,file)==value
 print(json.dumps({'portable_descriptor_fixtures_passed':3,'dds_initialized':False}))
with tempfile.TemporaryDirectory(prefix='observer-offline-') as td:
 path=Path(td)/'contract.json'
 c={'schema':'h743-paired-publisher-contract-v1','abi_pass':{'sha256':m.ABI_SHA256},'expected_build':'expected-v3','expected_mcu_uid':'a'*24,
    'proto_sha256':'b'*64,'flash_manifest':{'sha256':'c'*64}}
 path.write_text(json.dumps(c));c['_path']=str(path)
 pub={'flash_verified':True,'postreset_verified_at_unix':100.,'contract_sha256':hashlib.sha256(path.read_bytes()).hexdigest()}
 record={'observed_at_unix':105.,'observed_monotonic_ns':100_000_000_000,
         'data':{'connected':True,'stale':False,'host_instance_id':'e'*32,'updated_monotonic_ns':'99000000000',
                 'frame_updated_at':{'runtime_diag':104.5},'runtime_diag':{'build':'expected-v3','protocol':2},
                 'binary_transport':{'version':3,'boot_id':'d'*32,'boot_qualified':True,'proto_sha256':'b'*64,
                                     'hello':{'boot_valid':True,'build':'expected-v3','device_uid':'a'*24}}}}
 got=m.receipt_from_state(record,{'pid':1234},c,pub,m.ABI_SHA256)
 assert got['hello_boot_nonce']==got['runtime_boot_nonce']=='d'*32
 tests=[]
 def reject(name, mutate):
  r,c2,p2=copy.deepcopy(record),copy.deepcopy(c),copy.deepcopy(pub)
  mutate(r,c2,p2)
  try:m.receipt_from_state(r,{'pid':1234},c2,p2,m.ABI_SHA256)
  except (ValueError,KeyError,TypeError):tests.append(name)
  else:raise AssertionError('unsafe receipt accepted: '+name)
 reject('zero-boot',lambda r,c,p:r['data']['binary_transport'].update(boot_id='0'*32))
 reject('invalid-host-nonce',lambda r,c,p:r['data'].update(host_instance_id='0'*32))
 reject('hello-invalid',lambda r,c,p:r['data']['binary_transport']['hello'].update(boot_valid=False))
 reject('boot-unqualified',lambda r,c,p:r['data']['binary_transport'].update(boot_qualified=False))
 reject('hello-build-wrong',lambda r,c,p:r['data']['binary_transport']['hello'].update(build='old'))
 reject('runtime-build-wrong',lambda r,c,p:r['data']['runtime_diag'].update(build='old'))
 reject('runtime-protocol-wrong',lambda r,c,p:r['data']['runtime_diag'].update(protocol=3))
 reject('outer-wire-version-wrong',lambda r,c,p:r['data']['binary_transport'].update(version=2))
 reject('wrong-live-mcu-uid',lambda r,c,p:r['data']['binary_transport']['hello'].update(device_uid='f'*24))
 reject('wrong-proto-sha',lambda r,c,p:r['data']['binary_transport'].update(proto_sha256='f'*64))
 reject('runtime-before-reset',lambda r,c,p:r['data']['frame_updated_at'].update(runtime_diag=99.))
 reject('runtime-stale',lambda r,c,p:r['data']['frame_updated_at'].update(runtime_diag=101.))
 reject('producer-in-future',lambda r,c,p:r['data'].update(updated_monotonic_ns='101000000000'))
 reject('producer-stale',lambda r,c,p:r['data'].update(updated_monotonic_ns='90000000000'))
 reject('publication-contract-mismatch',lambda r,c,p:p.update(contract_sha256='f'*64))
 reject('flash-not-verified',lambda r,c,p:p.update(flash_verified=False))
 reject('wrong-abi',lambda r,c,p:c['abi_pass'].update(sha256='f'*64))
 reject('state-stale',lambda r,c,p:r['data'].update(stale=True))
 print(json.dumps({'offline_receipt_positive':1,'negative_rejections':len(tests),'negative_cases':tests,
                   'dds_initialized':False,'hardware_opened':False}))
