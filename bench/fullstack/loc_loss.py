"""How often a run loses its pose (AMCL more than 0.3 m / 0.5 m from the truth), and what that does to it.

python3 bench/fullstack/loc_loss.py results/fullstack/base1
"""
import bisect
import glob
import json
import math
import sys

base = sys.argv[1]
tot = {}
print(f'{"run":34s} {"cov":>5s} {"end":14s} {"max m":>6s} {"s>0.3":>6s} {"s>0.5":>6s} {"longest>0.5":>11s} {"at end m":>8s} dur')
for d in sorted(glob.glob(f'{base}/*/*/run*')):
    gt, am = [], []
    try:
        rep = json.load(open(d + '/report.json'))
    except OSError:
        continue
    for ln in open(d + '/trace.jsonl'):
        if ln.startswith('["gt"'):
            gt.append(json.loads(ln))
        elif ln.startswith('["amcl"'):
            am.append(json.loads(ln))
    if not gt or not am:
        continue
    ts = [g[2] for g in gt]
    prev = None
    s3 = s5 = run5 = long5 = mx = e = 0.0
    for a in am:
        g = gt[min(bisect.bisect_left(ts, a[2]), len(gt) - 1)]
        e = math.hypot(a[3] - g[3], a[4] - g[4])
        mx = max(mx, e)
        dt = 0 if prev is None else a[2] - prev
        prev = a[2]
        s3 += dt * (e > 0.3)
        s5 += dt * (e > 0.5)
        run5 = run5 + dt if e > 0.5 else 0.0
        long5 = max(long5, run5)
    lab = d.split('/')[-2]
    print(f'{"/".join(d.split("/")[-3:]):34s} {rep["coverage"]:5.3f} {rep["end_reason"]:14s} '
          f'{mx:6.2f} {s3:6.0f} {s5:6.0f} {long5:11.0f} {e:8.2f} '
          f'{am[-1][2] - am[0][2]:5.0f}')
    tot.setdefault('apartments' if lab[0] == 'a' else lab, []).append((rep['coverage'] >= 0.9, long5 > 30))
for k, v in tot.items():
    lost = [ok for ok, gone in v if gone]
    kept = [ok for ok, gone in v if not gone]
    print(f'{k}: {len(v)} runs; more than 0.5 m off for over 30 s in one go: {len(lost)}, {sum(lost)} of them reach 90 %; '
          f'the other {len(kept)}: {sum(kept)} reach 90 %')
