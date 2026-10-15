#!/usr/bin/env python3
"""Check recorded software-GNSS outage: continuous complete estimates and expiry."""
import argparse,json,math
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('--capture',type=Path,required=True)
p.add_argument('--command',type=Path,required=True);p.add_argument('--output',type=Path,required=True)
a=p.parse_args()
command=next(json.loads(x) for x in reversed(a.command.read_text().splitlines()) if x.startswith('{'))
end=command['expires_ms'];start=end-command['duration_ms']
frames=[]
for line in a.capture.read_text(errors='replace').splitlines():
    part=line.strip().split(',')
    if part[0]!='LOCALIZATION':continue
    v=dict(item.split('=',1) for item in part[1:] if '=' in item)
    if len(v)==23:frames.append(v)
outage=[v for v in frames if start+100<=int(v['ts'])<=end-100]
before=[v for v in frames if int(v['ts'])<start]
after=[v for v in frames if int(v['ts'])>end+4000]
fields=('lat','lon','x','y','alt','heading','speed','accuracy','fused_heading')
complete=lambda v:all(v[k] and math.isfinite(float(v[k])) for k in fields)
result=dict(total_frames=len(frames),outage_frames=len(outage),
 complete_estimates=sum(complete(v) for v in outage),
 outage_absolute_frames=sum(v['absolute_position_valid']=='1' for v in outage),
 outage_dr_frames=sum(v['position_valid']=='1' and v['absolute_position_valid']=='0' for v in outage),
 outage_heading_frames=sum(v['heading_valid']=='1' for v in outage),
 baseline_absolute_frames=sum(v['absolute_position_valid']=='1' for v in before),
 recovered_absolute_frames=sum(v['absolute_position_valid']=='1' for v in after))
result['passed']=bool(len(outage)>=80 and result['complete_estimates']==len(outage) and
 result['outage_absolute_frames']==0 and result['outage_heading_frames']==len(outage) and
 result['outage_dr_frames']==len(outage) and result['baseline_absolute_frames']>0 and
 result['recovered_absolute_frames']>0)
a.output.write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result))
if not result['passed']:raise SystemExit(1)
