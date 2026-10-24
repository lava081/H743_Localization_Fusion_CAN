"""Offline whole-publication observer receipt checks. No ROS or devices."""
import copy
import importlib.util
import json
from pathlib import Path
import tempfile
import unittest

spec=importlib.util.spec_from_file_location('observer',Path(__file__).with_name('observe_h743_time_pair.py'))
m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)
spec=importlib.util.spec_from_file_location('whole',Path(__file__).with_name('h743_flash_application.py'))
whole=importlib.util.module_from_spec(spec);spec.loader.exec_module(whole)


class WholeReceiptTests(unittest.TestCase):
    def setUp(self):
        self.tmp=tempfile.TemporaryDirectory(prefix='whole-observer-offline-');self.root=Path(self.tmp.name)
        self.stage=self.root/'stage';self.stage.mkdir();self.journal=self.root/'journal';self.journal.mkdir()
        image=(0x24080000).to_bytes(4,'little')+(0x08000009).to_bytes(4,'little')+bytes(range(128))
        (self.root/'firmware.bin').write_bytes(image);(self.root/'public.proto').write_bytes(b'syntax = "proto2"; // fixture\n')
        self.proto=m.sha((self.root/'public.proto').read_bytes());self.source='a'*64
        (self.stage/'ABI-PASS.json').write_text(json.dumps({'passed':True,'finalized':True,'source_sha256':self.source}))
        (self.stage/'source-manifest.json').write_text(json.dumps({'source_sha256':self.source,'files':{'protocol/h743/v3/h743.proto':self.proto}}))
        (self.root/'identity.json').write_text(json.dumps({'mcu_uid':'1'*24,'device_id':'0x20036450','flash_size_kib':2048,'rdp':'0xaa','swap_bank':False}))
        self.abi=m.descriptor(self.stage/'ABI-PASS.json')['sha256']
        self.c={'schema':'h743-whole-application-publication-v1','user_flash_scope':dict(m.WHOLE_SCOPE),
                'firmware_bin':m.descriptor(self.root/'firmware.bin'),'public_proto':m.descriptor(self.root/'public.proto'),
                'abi_pass':m.descriptor(self.stage/'ABI-PASS.json'),'stage_source_manifest':m.descriptor(self.stage/'source-manifest.json'),
                'expected_stage_source_sha256':self.source,'identity':m.descriptor(self.root/'identity.json'),'expected_build':'rng-fixture'}
        expected=image+b'\xff'*(m.WHOLE_SCOPE['bytes']-len(image));(self.journal/'verified-full-flash.bin').write_bytes(expected)
        self.pub={'schema':'h743-whole-application-result-v1','flash_verified':True,'dirty':False,'postreset_verified_at_unix':100.,
                  'firmware_sha256':m.sha(image),'expected_full_flash_sha256':m.sha(expected),'full_flash_sha256':m.sha(expected),'expected_build':'rng-fixture'}
        self.r={'observed_at_unix':105.,'observed_monotonic_ns':100_000_000_000,'data':{
             'connected':True,'stale':False,'host_instance_id':'e'*32,'updated_monotonic_ns':'99000000000',
             'frame_updated_at':{'runtime_diag':104.5},'runtime_diag':{'build':'rng-fixture','protocol':2},
             'binary_transport':{'version':3,'boot_id':'d'*32,'boot_qualified':True,'proto_sha256':self.proto,
                                 'hello':{'boot_valid':True,'build':'rng-fixture','device_uid':'1'*24}}}}
        self.finalize()
    def tearDown(self):self.tmp.cleanup()
    def finalize(self):
        raw={k:v for k,v in self.c.items() if not k.startswith('_')};p=self.root/'contract.json';p.write_text(json.dumps(raw))
        self.c['_path']=str(p);self.c['_publication_path']=str(self.journal/'result.json');self.pub['contract_sha256']=m.sha(p.read_bytes())
    def receipt(self):
        (self.journal/'result.json').write_text(json.dumps(self.pub))
        return m.receipt_from_state(self.r,{'pid':1234},self.c,self.pub,self.abi)
    def rejected(self):self.assertRaises((ValueError,KeyError,TypeError),self.receipt)
    def test_whole_success_cross_verifies_with_actual_publisher(self):
        receipt=self.receipt();self.assertEqual(receipt['schema'],'h743-whole-application-runtime-receipt-v1')
        self.assertNotIn('flash_manifest_sha256',receipt);self.assertEqual(receipt['full_flash_sha256'],self.pub['full_flash_sha256'])
        plan={'contract':self.c,'contract_sha256':self.pub['contract_sha256']}
        self.assertTrue(whole.verify_runtime(plan,self.pub,receipt,now=105.1)['runtime_build_verified'])
    def test_v2_no_backup_receipt_cross_verifies_with_actual_publisher(self):
        self.c.update(schema='h743-whole-application-publication-v2',execution_policy=dict(m.WHOLE_POLICY))
        self.pub.update(schema='h743-whole-application-result-v2',execution_policy=dict(m.WHOLE_POLICY))
        self.finalize();receipt=self.receipt()
        plan={'contract':self.c,'contract_sha256':self.pub['contract_sha256']}
        self.assertTrue(whole.verify_runtime(plan,self.pub,receipt,now=105.1)['runtime_build_verified'])
        for owner in (self.c,self.pub):
            owner['execution_policy']['automatic_rollback']=True
            self.finalize();self.rejected()
            owner['execution_policy']['automatic_rollback']=False
    def test_v2_result_cannot_masquerade_as_historical_v1(self):
        self.pub['schema']='h743-whole-application-result-v2';self.rejected()
    def test_legacy_missing_keys_are_not_required(self):
        for name in ('flash_manifest','expected_mcu_uid','proto_sha256'):self.assertNotIn(name,self.c)
        self.assertEqual(self.receipt()['mcu_uid'],'1'*24)
    def test_wrong_scope(self):self.c['user_flash_scope']['bytes']-=1;self.finalize();self.rejected()
    def test_no_erase_authority(self):self.c['user_flash_scope']['erase_authorized']=False;self.finalize();self.rejected()
    def test_wrong_result_schema(self):self.pub['schema']='h743-flash-publication-v2';self.rejected()
    def test_not_verified(self):self.pub['flash_verified']=False;self.rejected()
    def test_dirty(self):self.pub['dirty']=True;self.rejected()
    def test_template_rejected(self):self.c['template_not_executable']=True;self.finalize();self.rejected()
    def test_replaced_image(self):(self.root/'firmware.bin').write_bytes(b'x'*136);self.rejected()
    def test_truncated_verified_flash(self):(self.journal/'verified-full-flash.bin').write_bytes(b'\xff'*1024);self.rejected()
    def test_wrong_tail_raw_oracle(self):
        p=self.journal/'verified-full-flash.bin';raw=bytearray(p.read_bytes());raw[-1]=0;p.write_bytes(raw);self.rejected()
    def test_wrong_result_oracle(self):self.pub['full_flash_sha256']='f'*64;self.rejected()
    def test_wrong_result_expected_oracle(self):self.pub['expected_full_flash_sha256']='f'*64;self.rejected()
    def test_wrong_result_firmware(self):self.pub['firmware_sha256']='f'*64;self.rejected()
    def test_wrong_runtime_uid(self):self.r['data']['binary_transport']['hello']['device_uid']='f'*24;self.rejected()
    def test_wrong_live_proto(self):self.r['data']['binary_transport']['proto_sha256']='f'*64;self.rejected()
    def test_changed_proto_file(self):(self.root/'public.proto').write_bytes(b'changed');self.rejected()
    def test_bad_identity(self):self.c['identity']['sha256']='f'*64;self.finalize();self.rejected()
    def test_wrong_abi(self):self.abi='f'*64;self.rejected()
    def test_source_mismatch(self):self.c['expected_stage_source_sha256']='f'*64;self.finalize();self.rejected()
    def test_zero_boot(self):self.r['data']['binary_transport']['boot_id']='0'*32;self.rejected()
    def test_hello_invalid(self):self.r['data']['binary_transport']['hello']['boot_valid']=False;self.rejected()
    def test_stale_runtime(self):self.r['data']['frame_updated_at']['runtime_diag']=100.;self.rejected()
    def test_old_reset(self):self.pub['postreset_verified_at_unix']=106.;self.rejected()
    def test_wrong_build(self):self.r['data']['runtime_diag']['build']='old';self.rejected()
    def test_symlink_verified_flash(self):
        p=self.journal/'verified-full-flash.bin';p.rename(self.root/'elsewhere');p.symlink_to(self.root/'elsewhere');self.rejected()


if __name__=='__main__':unittest.main()
