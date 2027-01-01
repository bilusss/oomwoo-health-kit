#!/usr/bin/env python3
"""Table of runs with several jobs in a row (tools/jobs_probe.py):  python3 jobs_summary.py results/fullstack/jobs2

Whole jobs only: the first of each run against the later ones, per world and executor.
"""
import json
import math
import pathlib
import random
import statistics as st
import sys

rows = []
for root in sys.argv[1:]:
    for f in sorted(pathlib.Path(root).rglob('jobs.jsonl')):
        label = f.parent.name if not f.parent.name.startswith('run') else f.parent.parent.name
        label = label.split('-')[2] if label.count('-') > 2 else label
        for line in f.read_text().splitlines():
            rows.append({'label': label, 'run': str(f.parent), **json.loads(line)})
print(f'{"":14s} {"runs":>4s} | first job: {"cov":>5s} {">=0.9":>6s} {"t90 s":>6s} | '
      f'later whole jobs: {"cov":>5s} {"worst":>6s} {">=0.9":>6s} {"t90 s":>6s} | cancelled at 0.4')
first_all, later_all = [], []
for label in sorted({r['label'] for r in rows}):
    mine = [r for r in rows if r['label'] == label]
    first = [r for r in mine if r['job'] == 1]
    later = [r for r in mine if r['job'] > 1 and r['what'] == 'full']
    cut = [r for r in mine if r['what'] != 'full']
    first_all += first
    later_all += later

    def t90(jobs):
        t = [r['t90'] for r in jobs if r['t90']]
        return f'{st.median(t):6.0f}' if t else '     -'
    print(f'{label:14s} {len({r["run"] for r in mine}):4d} | {"":10s} {st.mean(r["coverage"] for r in first):5.3f} '
          f'{sum(r["coverage"] >= 0.9 for r in first):3d}/{len(first):<2d} {t90(first)} | {"":17s} '
          f'{st.mean(r["coverage"] for r in later):5.3f} {min(r["coverage"] for r in later):6.3f} '
          f'{sum(r["coverage"] >= 0.9 for r in later):3d}/{len(later):<2d} {t90(later)} | '
          f'{sum(r["state"] == "cancelled" for r in cut)}/{len(cut)}')
# difference later - first inside each run, so that the world and the executor cancel out
diff = []
for run in sorted({r['run'] for r in rows}):
    mine = [r for r in rows if r['run'] == run and r['what'] == 'full']
    a = [r['coverage'] for r in mine if r['job'] == 1]
    b = [r['coverage'] for r in mine if r['job'] > 1]
    if a and b:
        diff.append(st.mean(b) - a[0])
random.seed(1)
boot = sorted(st.mean(random.choices(diff, k=len(diff))) for _ in range(10000))
print(f'\nlater minus first, per run: {st.mean(diff):+.4f} (95 % {boot[250]:+.4f} .. {boot[9749]:+.4f}), {len(diff)} runs')
bad = [r for r in rows if not (r['began'] and r['moved'] and r['fresh'] and r['over'])]
print(f'{len(rows)} jobs; began, moved, saw an empty grid first and came to an end: {len(rows) - len(bad)}')
lag = [r['first_s'] for r in rows if r['job'] > 1 and r['first_s'] is not None and not math.isnan(r['first_s'])]
print(f'from ~/start to the first movement, jobs 2 and later: median {st.median(lag):.1f} s, longest {max(lag):.1f} s')
for r in bad:
    print('  look at:', r['run'], 'job', r['job'], {k: r[k] for k in ('began', 'moved', 'fresh', 'over', 'state', 'reason', 'coverage')})
