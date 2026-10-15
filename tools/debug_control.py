#!/usr/bin/env python3
"""Leased, debug-build-only GNSS observation masking over SWD; no vehicle commands.

Use a board/session already cleared for temporary localization interruption.
The supplied ELF and sibling BIN must match the programmed debug firmware.
"""
import argparse
import json
import subprocess
import time
from pathlib import Path
from pyocd.core.helpers import ConnectHelper

p=argparse.ArgumentParser(description=__doc__)
p.add_argument('--elf',type=Path,required=True)
p.add_argument('--nm',default='arm-none-eabi-nm')
p.add_argument('--uid',default='07000001323476a7000331333937354ea5a5a5a597969908')
p.add_argument('--mask',type=int,choices=range(8),help='1=A position, 2=B position, 4=dual heading; 7=all, 0=cancel')
p.add_argument('--duration-ms',type=int,default=5000)
a=p.parse_args()
if not 1<=a.duration_ms<=60000:p.error('duration must be 1..60000 ms')
symbols=subprocess.check_output([a.nm,str(a.elf)],text=True)
matches=[int(x.split()[0],16) for x in symbols.splitlines() if x.endswith(' g_fusion_debug')]
if len(matches)!=1:raise SystemExit('ELF has no unique debug mailbox; production firmware rejects injection')
address=matches[0]
if not 0x24000000<=address<0x24080000-40:raise SystemExit('mailbox is outside target SRAM')
expected=a.elf.with_suffix('.bin').read_bytes()[:1024]
options={'target_override':'stm32h743xx','connect_mode':'attach','frequency':1000000,'auto_unlock':False}
session=ConnectHelper.session_with_chosen_probe(unique_id=a.uid,options=options)
if session is None:raise SystemExit('expected probe unavailable')
fields=('magic','request_mask','duration_ms','request_seq','ack_seq','active_mask','expires_ms','now_ms','rejected','status')
with session:
    target=session.target
    if bytes(target.read_memory_block8(0x08000000,len(expected)))!=expected:
        raise SystemExit('running flash does not match supplied debug BIN; no mailbox write made')
    before=dict(zip(fields,target.read_memory_block32(address,len(fields))))
    if a.mask is not None:
        seq=(before['request_seq']+1)&0xffffffff
        target.write_memory_block32(address,[0x494e5344,a.mask,a.duration_ms])
        target.flush()
        target.write32(address+12,seq) # commit last
        target.flush()
        end=time.monotonic()+2
        while time.monotonic()<end:
            after=dict(zip(fields,target.read_memory_block32(address,len(fields))))
            if after['ack_seq']==seq:break
            time.sleep(.02)
        else:raise SystemExit('MCU did not acknowledge command within 2 s')
        if after['status']!=0 or after['active_mask']!=a.mask:
            raise SystemExit('MCU rejected command: '+json.dumps(after))
    else:after=before
    print(json.dumps({'mailbox':hex(address),**after},sort_keys=True))
