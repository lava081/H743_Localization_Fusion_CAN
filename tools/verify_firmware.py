#!/usr/bin/env python3
"""Read back Flash through an explicitly selected probe; never program or reset."""
import argparse
import hashlib
import json
from pathlib import Path
from pyocd.core.helpers import ConnectHelper
p=argparse.ArgumentParser(description=__doc__)
p.add_argument('--bin',type=Path,required=True)
p.add_argument('--output',type=Path,required=True)
p.add_argument('--uid',default='07000001323476a7000331333937354ea5a5a5a597969908')
a=p.parse_args();expected=a.bin.read_bytes()
if not 0<len(expected)<=2097152:raise SystemExit('invalid image length')
session=ConnectHelper.session_with_chosen_probe(unique_id=a.uid,options={
 'target_override':'stm32h743xx','connect_mode':'attach','auto_unlock':False,'frequency':1000000})
if session is None:raise SystemExit('expected probe unavailable')
actual=bytearray()
with session:
 for offset in range(0,len(expected),4096):
  actual.extend(session.target.read_memory_block8(0x08000000+offset,min(4096,len(expected)-offset)))
a.output.write_bytes(actual)
result=dict(bytes=len(expected),expected_sha256=hashlib.sha256(expected).hexdigest(),
 actual_sha256=hashlib.sha256(actual).hexdigest(),verified=actual==expected)
print(json.dumps(result,sort_keys=True))
if actual!=expected:raise SystemExit(1)
