"""Reconstruct sparse 5Hz SWD samples for production-C turn prediction.

This isolates each distinct valid dual turn, aligns once at its start, disables
all subsequent GNSS aid, then compares the integrated turn with the next dual
observation. Linear interpolation to <=10ms is an offline reconstruction; this
is NOT an exact 100Hz byte replay or an absolute position/heading accuracy test.
"""
import argparse
import bisect
import json
import math
import statistics
import subprocess
from pathlib import Path

p = argparse.ArgumentParser(description=__doc__)
p.add_argument('--capture', type=Path, required=True)
p.add_argument('--executable', type=Path, required=True)
p.add_argument('--output', type=Path, required=True)
p.add_argument('--max-rmse', type=float)
a = p.parse_args()
rows = [json.loads(x) for x in a.capture.open()]
ticks = [x['tick'] for x in rows]
wrap = lambda x: (x + 180) % 360 - 180
pairs = []
previous = None
for row in rows:
    if not row['heading_valid'] or row['rel_acc_heading_1e5deg'] > 500000:
        continue
    if previous is not None and row['relpos_last_valid_count'] == previous['relpos_last_valid_count']:
        continue
    if previous is not None:
        start, end = previous['last_valid_tick_ms'], row['last_valid_tick_ms']
        delta = wrap((row['last_valid_vehicle_heading_1e5deg'] - previous['last_valid_vehicle_heading_1e5deg']) / 1e5)
        if ticks[0] <= start < end <= ticks[-1] and 500 < end - start <= 1500 and abs(delta) > 1:
            pairs.append(dict(start=start, end=end, dual_delta=delta))
    previous = row

def sample(t):
    i = max(0, min(len(rows) - 2, bisect.bisect_right(ticks, t) - 1))
    assert ticks[i+1] - ticks[i] <= 250, 'capture gap cannot be interpolated'
    alpha = (t - ticks[i]) / (ticks[i+1] - ticks[i])
    values = []
    for key in ('euler_rad', 'gyro_rps'):
        for j in range(3):
            v, w = rows[i][key][j], rows[i+1][key][j]
            diff = math.remainder(w-v, 2*math.pi) if key == 'euler_rad' else w-v
            values.append(v + alpha*diff)
    return values

commands = []
for pair in pairs:
    commands.append('R ' + ' '.join(map(str, sample(pair['start'])[:3])))
    t = pair['start']
    while t < pair['end']:
        dt = min(10, pair['end'] - t)
        # Midpoint of interpolated rate; no original high-rate data invented.
        values = sample(t + dt/2)
        commands.append('M ' + str(dt) + ' ' + ' '.join(map(str, values)))
        t += dt
    commands.append('E')
result = subprocess.run([str(a.executable)], input='\n'.join(commands)+'\n', text=True, capture_output=True, check=True)
answers = result.stdout.splitlines()
assert len(answers) == len(pairs) and len(pairs) >= 30
for pair, line in zip(pairs, answers):
    heading, valid = line.split()
    pair.update(predicted_delta=float(heading), heading_valid=int(valid))
    pair['error'] = wrap(float(heading)-pair['dual_delta'])
summary = dict(method='5Hz sparse samples linearly reconstructed; per-epoch gyro-only turn prediction in production C',
               capture_samples=len(rows), pairs=len(pairs),
               rmse_deg=math.sqrt(statistics.mean(x['error']**2 for x in pairs)),
               max_error_deg=max(abs(x['error']) for x in pairs),
               valid_predictions=sum(x['heading_valid'] for x in pairs))
a.output.write_text(json.dumps(dict(summary=summary, pairs=pairs), indent=2))
print(json.dumps(summary))
if a.max_rmse is not None:
    assert summary['rmse_deg'] < a.max_rmse and summary['valid_predictions'] == len(pairs)
