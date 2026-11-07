#!/usr/bin/env python3
"""Google protobuf independent golden-byte oracle for generated Rust payloads."""
import json,pathlib,sys
ROOT=pathlib.Path(__file__).resolve().parents[4]
PUB=ROOT/'yinxicar-tree-support-main/protocol/h743/v3';sys.path.insert(0,str(PUB/'generated'))
import h743_pb2 as pb
from google.protobuf.descriptor import FieldDescriptor as F
schema=json.loads((PUB/'schema.json').read_text())

def populate(msg,meta,variant):
 for fd in msg.DESCRIPTOR.fields:
  f=meta.get(fd.name,{})
  if fd.type==F.TYPE_MESSAGE:populate(getattr(msg,fd.name),{},variant);continue
  if fd.type==F.TYPE_BYTES:
   t=f['type'];n=int(''.join(c for c in t if c.isdigit()));n=n-1 if t.startswith('ascii') else n
   if t.startswith('blob') and not variant:n=f.get('min_length',0)
   value=(b'build-production-v5' if t.startswith('ascii') and not variant else bytes([32+(i%95) for i in range(n)])) if t.startswith('ascii') else bytes((i*17+variant)%256 for i in range(n))
  elif fd.type==F.TYPE_BOOL:value=bool(variant)
  elif fd.type in (F.TYPE_FLOAT,F.TYPE_DOUBLE):value=-0.0 if not variant else -1.25
  elif 'allowed' in f:value=f['allowed'][-1 if variant else 0]
  elif 'allowed_range' in f:value=f['allowed_range'][variant]
  elif fd.type==F.TYPE_ENUM:value=fd.enum_type.values[-1 if variant else 0].number
  else:
   t=f.get('type',{F.TYPE_UINT64:'u64',F.TYPE_UINT32:'u32',F.TYPE_SINT32:'i32',F.TYPE_SINT64:'i64',F.TYPE_FIXED64:'u64',F.TYPE_SFIXED64:'i64'}[fd.type]);bits=int(t[1:]);value=((1<<bits)-1 if t[0]=='u' else -(1<<(bits-1))) if variant else 0
  setattr(msg,fd.name,value)
lines=['// @generated independent oracle using Google protobuf; tools/golden.py --check','use h743_protocol::*;']
# These original field-extrema payloads are well-formed Google Protobuf but
# violate the existing canonical host's cross-field domain rules. Preserve
# their bytes as rejection witnesses; add a valid coupled boundary separately.
domain_invalid_extrema={'PROBE_REPLY','COARSE_UTC_SEED','GNSS_RTCM_FRAGMENT'}
def emit_case(name,T,encoded,valid):
 lines.extend(['#[test]',f'fn {name}() {{',f'    let expected: &[u8] = &{list(encoded)};'])
 if valid:
  lines.extend([f'    let message = {T}::decode(expected).unwrap();','    let mut output = [0u8; 734];','    let length = message.encode(&mut output).unwrap();','    assert_eq!(&output[..length], expected);'])
 else:
  lines.append(f'    assert_eq!({T}::decode(expected), Err(Error::Domain));')
 lines.append('}')
for k in schema['kinds']:
 T=''.join(x.title() for x in k['name'].split('_'));meta={f['name']:f for f in k['fields']}
 for variant in range(2):
  msg=getattr(pb,k['name'])();populate(msg,meta,variant);encoded=msg.SerializeToString(deterministic=True)
  emit_case(f'google_{k["name"].lower()}_{variant}',T,encoded,not(variant and k['name'] in domain_invalid_extrema))
 if k['name'] in domain_invalid_extrema:
  boundary=getattr(pb,k['name'])();populate(boundary,meta,1)
  if k['name']=='PROBE_REPLY':boundary.m2_tick_us=(1<<64)-1-boundary.m3_delta_us
  elif k['name']=='COARSE_UTC_SEED':
   boundary.utc_lower_ns=9_223_372_036_000_000_000;boundary.interval_width_ns=854_775_807
  else:boundary.offset=boundary.total_length-len(boundary.data)
  emit_case(f'google_{k["name"].lower()}_valid_boundary',T,boundary.SerializeToString(deterministic=True),True)
output='\n'.join(lines)+'\n';dest=pathlib.Path(__file__).resolve().parents[1]/'tests/golden.rs'
if '--check' in sys.argv:
 if dest.read_text()!=output:raise SystemExit('golden.rs stale; run protocol/tools/golden.py')
else:dest.write_text(output)
