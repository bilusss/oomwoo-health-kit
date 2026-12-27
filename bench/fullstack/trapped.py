"""Runs that end trapped: the robot spends the last 120 s of the run within 0.3 m of one spot.

python3 bench/fullstack/trapped.py results/fullstack/esc5/2/a*/run* ...     (one line per run, a total at the end)

budget_end.py only sees robots that ran out of escapes; this also finds one that keeps escaping inside a pocket. Prints
the spot, the escapes used, what the bumpers touched there, and the coverage.
"""
import collections
import json
import math
import re
import sys

n = trapped = 0
print(f'{"run":34s} {"cov":>5s} {"end":14s} {"trapped at":>14s} {"for s":>5s} {"esc":>4s}  touched there')
for d in sys.argv[1:]:
    try:
        rep = json.load(open(d + '/report.json'))
    except OSError:
        continue
    gt, bumps, esc = [], [], 0
    for line in open(d + '/trace.jsonl'):
        if line.startswith('["gt"'):
            r = json.loads(line)
            gt.append((r[2], r[3], r[4]))
        elif line.startswith('["bump"'):
            r = json.loads(line)
            bumps.append((r[2], r[4]))
        elif 'escape ' in line and 'coverage_planner' in line:
            m = re.search(r'escape (\d+)/', line)
            esc = int(m[1]) if m else esc
    n += 1
    end, x, y = gt[-1]
    since = next((t for t, a, b in reversed(gt) if math.hypot(a - x, b - y) > 0.3), gt[0][0])
    name = '/'.join(d.split('/')[-4:])
    if end - since < 120:
        continue
    trapped += 1
    near = collections.Counter(re.sub(r'_\d+$', '', k.split('::')[0]) for t, ks in bumps if t > since for k in ks)
    print(f'{name:34s} {rep["coverage"]:5.3f} {rep["end_reason"]:14s} ({x:6.2f},{y:6.2f}) {end - since:5.0f} {esc:4d}  '
          + ', '.join(k for k, _ in near.most_common(3)))
print(f'{n} runs, {trapped} end trapped')
