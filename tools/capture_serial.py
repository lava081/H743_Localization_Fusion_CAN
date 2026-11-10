#!/usr/bin/env python3
"""One passive serial reader. Do not run alongside the ROS serial owner."""
import argparse
import json
import os
import select
import termios
import time
from pathlib import Path

p=argparse.ArgumentParser()
p.add_argument('--port','--device',default='/dev/ttyTHS1',
               help='released H743 host RS-232 UART (default: /dev/ttyTHS1)')
p.add_argument('--seconds',type=float,default=30)
p.add_argument('--baud',type=int,default=460800,help='UART baud (default: 460800)')
p.add_argument('--output',type=Path,required=True)
a=p.parse_args()
baud_flag=getattr(termios,f'B{a.baud}',None)
if a.baud<=0 or baud_flag is None:
    p.error(f'unsupported termios baud: {a.baud}')
fd=os.open(a.port,os.O_RDONLY|os.O_NOCTTY|os.O_NONBLOCK)
try:
    attrs=termios.tcgetattr(fd)
    attrs[0]=0;attrs[1]=0;attrs[2]=baud_flag|termios.CS8|termios.CREAD|termios.CLOCAL
    attrs[3]=0;attrs[4]=baud_flag;attrs[5]=baud_flag
    attrs[6][termios.VMIN]=0;attrs[6][termios.VTIME]=0
    termios.tcsetattr(fd,termios.TCSANOW,attrs)
    applied=termios.tcgetattr(fd)
    framing=termios.CSIZE|termios.PARENB|termios.CSTOPB
    if applied[4]!=baud_flag or applied[5]!=baud_flag or applied[2]&framing!=termios.CS8:
        raise RuntimeError(f'serial configuration readback failed: expected {a.baud} baud 8N1')
    end=time.monotonic()+a.seconds
    pending=b''
    with a.output.open('wb') as stream, a.output.with_suffix('.timing.jsonl').open('w') as timing:
        while time.monotonic()<end:
            ready,_,_=select.select([fd],[],[],min(.2,max(0,end-time.monotonic())))
            if ready:
                data=os.read(fd,4096)
                if data:
                    received=time.monotonic_ns();stream.write(data)
                    pending+=data
                    while b'\n' in pending:
                        line,pending=pending.split(b'\n',1)
                        parts=line.decode('ascii','replace').strip().split(',')
                        fields=dict(item.split('=',1) for item in parts[1:] if '=' in item)
                        timing.write(json.dumps({'monotonic_ns':received,'kind':parts[0],
                                                 'device_ts':fields.get('ts')})+'\n')
                    if len(pending)>4096:pending=b'' 
finally:
    os.close(fd)
