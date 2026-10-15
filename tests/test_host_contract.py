#!/usr/bin/env python3
"""Validate production C replay output with the existing host's real parser."""
import argparse
import importlib.util
import json
import math
import subprocess
from pathlib import Path
p=argparse.ArgumentParser()
p.add_argument('--replay',type=Path,required=True)
p.add_argument('--host-repository',type=Path,required=True)
a=p.parse_args()
path=a.host_repository/'ros2/h743_localization_node/h743_localization_node/protocol.py'
spec=importlib.util.spec_from_file_location('h743_actual_protocol',path)
protocol=importlib.util.module_from_spec(spec);spec.loader.exec_module(protocol)
raw=subprocess.check_output([str(a.replay),'--fixtures'],text=True)
count=dr=reverse=absolute=unavailable=0
for line in raw.splitlines():
    kind,v=protocol.parse_line(line)
    assert kind=='LOCALIZATION' and protocol.complete_localization(v)
    assert len(v)==23 and set(v)==set(protocol.LOCALIZATION_FIELDS)
    assert v['valid']==v['position_valid'] and v['coord']=='ENU'
    for flag in ['valid','position_valid','speed_valid','wheel_valid','heading_valid','dual_valid',
                 'fused_heading_valid','absolute_position_valid']:
        assert v[flag] in ('0','1')
    for value,flag in [('x','position_valid'),('y','position_valid'),('heading','heading_valid'),
                       ('speed','speed_valid')]:
        if v[flag]=='1':assert v[value]!=''
        if v[value]:assert math.isfinite(float(v[value]))
    if protocol.absolute_position_available(v):
        absolute+=1
        assert -90<=float(v['lat'])<=90 and -180<=float(v['lon'])<=180
        assert abs(float(v['alt'])-42.25)<.001
    else:
        # Non-absolute estimates may include DR/held coordinates. Host absolute
        # availability must still follow the actual flags, not numeric presence.
        assert not protocol.absolute_position_available(v)
        if v['position_valid']=='1':dr+=1
    if protocol.scalar_speed_available(v) and float(v['speed'])<0:reverse+=1
    if v['position_valid']=='0':unavailable+=1
    count+=1
assert count>500 and dr>400 and reverse>100 and absolute>20 and unavailable>20
print(json.dumps(dict(frames=count,dr=dr,reverse=reverse,absolute=absolute,position_unavailable=unavailable)))
