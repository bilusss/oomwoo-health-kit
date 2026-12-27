"""coverage_estimator against the coverage_meter in the runs where the planner is fed by the estimator.

Run from the kit root: python3 bench/fullstack/belief_error.py SUB INST
The planner logs the ratio it was given ("waypoint 40/238, coverage 12.3%", "coverage complete: 91.2% covered"); the
meter logs the true one every second. Per run: belief minus truth in points at the planner's last such line, and the
largest difference on the way.
"""
import bisect
import glob
import json
import re
import statistics as st
import sys

sub, inst = sys.argv[1:3]
last, runs = [], 0
print(f'{"label":14s} {"belief":>7s} {"truth":>6s} {"diff":>5s} {"worst":>6s}  jumps')
for d in sorted(glob.glob(f'results/fullstack/{sub}/{inst}/*/run*')):
    truth, belief, jumps = [], [], 0
    for line in open(d + '/trace.jsonl'):
        r = json.loads(line)
        if r[0] != 'log':
            continue
        if r[3].endswith('coverage_meter') and 'COVERAGE_REPORT' in r[5]:
            truth.append((r[2], 100 * float(re.search(r'coverage=([\d.]+)', r[5])[1])))
        elif r[3].endswith('coverage_planner'):
            m = re.search(r'coverage ([\d.]+)%|complete: ([\d.]+)%', r[5])
            if m and 'target' not in r[5]:
                belief.append((r[2], float(m[1] or m[2])))
    with open(d + '/cov.log.1', errors='replace') as f:
        jumps = sum('pose jumped' in line and 'coverage_estimator' in line for line in f)
    if not truth or not belief:
        continue
    ts = [t for t, _ in truth]
    diffs = [b - truth[min(bisect.bisect_left(ts, t), len(ts) - 1)][1] for t, b in belief]
    runs += 1
    last.append(diffs[-1])
    print(f'{d.split("/")[-2]:14s} {belief[-1][1]:7.1f} {belief[-1][1] - diffs[-1]:6.1f} {diffs[-1]:+5.1f} '
          f'{max(diffs, key=abs):+6.1f}  {jumps}')
print(f'{runs} runs: at the end mean {st.mean(last):+.1f}, median {st.median(last):+.1f}, '
      f'{min(last):+.1f} to {max(last):+.1f} points')
