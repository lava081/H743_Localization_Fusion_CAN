#!/usr/bin/env python3
"""Summarize received frames and software timing; no device access."""
import argparse
import json
from collections import Counter
from pathlib import Path

def percentile(values,p):
    values=sorted(values)
    if not values:return None
    index=(len(values)-1)*p;lo=int(index);hi=min(lo+1,len(values)-1)
    return values[lo]+(values[hi]-values[lo])*(index-lo)
def distribution(values):
    return dict(samples=len(values),p50=percentile(values,.5),p99=percentile(values,.99),
                p999=percentile(values,.999),max=max(values) if values else None)
p=argparse.ArgumentParser();p.add_argument('capture',type=Path);p.add_argument('--output',type=Path)
a=p.parse_args();frames=[]
for raw in a.capture.read_text(errors='replace').splitlines():
    parts=raw.strip().split(',')
    fields=dict(item.split('=',1) for item in parts[1:] if '=' in item)
    frames.append((parts[0],fields))
loc=[v for k,v in frames if k=='LOCALIZATION' and len(v)==23]
runtime=[v for k,v in frames if k=='RUNTIME_DIAG' and 'debug_build' in v]
nav=[v for k,v in frames if k=='NAV_DIAG' and 'wheel_age' in v]
ticks=[int(v['ts']) for v in loc]
gaps=[(b-a)&0xffffffff for a,b in zip(ticks,ticks[1:])]
result={'frame_counts':dict(Counter(k for k,v in frames)),
        'localization_frames':len(loc),'device_interval_ms':distribution(gaps),
        'modes':dict(Counter(v['mode'] for v in loc)),
        'absolute_frames':sum(v['absolute_position_valid']=='1' for v in loc),
        'dr_frames':sum(v['position_valid']=='1' and v['absolute_position_valid']=='0' for v in loc),
        'heading_frames':sum(v['heading_valid']=='1' for v in loc),
        'speed_frames':sum(v['speed_valid']=='1' for v in loc),
        'last_runtime':runtime[-1] if runtime else None,
        'last_navigation':nav[-1] if nav else None,
        'observed_debug_masks':dict(Counter(v.get('debug_mask') for v in nav))}
timing=a.capture.with_suffix('.timing.jsonl')
if timing.exists():
    received=[json.loads(line)['monotonic_ns'] for line in timing.read_text().splitlines()
              if line and json.loads(line).get('kind')=='LOCALIZATION']
    result['host_receipt_interval_ms']=distribution([(b-a)/1e6 for a,b in zip(received,received[1:])])
encoded=json.dumps(result,ensure_ascii=False,indent=2)
if a.output:a.output.write_text(encoded+'\n')
print(encoded)
