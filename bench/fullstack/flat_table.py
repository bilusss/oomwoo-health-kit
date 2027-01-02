#!/usr/bin/env python3
"""One row per arm for a PR text: runs, 90 % reached, mean coverage, and medians of contact, escapes, distance and AMCL's largest error.

  uv run --no-project --with numpy python bench/fullstack/flat_table.py 'jazzy=results/fullstack/base1/1/a*_r' 'soft=results/fullstack/soft1/1/a*_r'

Several globs for an arm: NAME=GLOB,GLOB.
"""
import glob
import json
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from m20_lattice_ab import trace_stats  # noqa: E402
from odom_ab import run  # noqa: E402



def way(f):
    """Metres driven and seconds from the coverage plan to the last movement."""
    t0, prev, metres, last = None, None, 0.0, 0.0
    for ln in open(f):
        if t0 is None:
            if 'coverage plan:' in ln:
                t0 = json.loads(ln)[2]
        elif ln.startswith('["gt"'):
            r = json.loads(ln)
            if prev is not None:
                step = math.hypot(r[3] - prev[0], r[4] - prev[1])
                if step < 0.5:
                    metres += step
                    last = r[2] if step > 0.002 else last
            prev = r[3:5]
    return (metres, last - t0) if t0 is not None else (np.nan, np.nan)


print(f'{"":26s} runs  90 %   mean  lowest  contact s  escapes  skipped  path m  time s  AMCL largest cm')
for arm in sys.argv[1:]:
    name, globs = arm.split('=', 1)
    rows = []
    for d in sorted(x for g in globs.split(',') for x in glob.glob(f'{g}/run*')):
        r, t = run(d), trace_stats(f'{d}/trace.jsonl') or {}
        if r[0] == r[0] and t:
            rows.append((r[0], t['contact'], t['esc'], t['skip'], *way(f'{d}/trace.jsonl'), r[3]))
    if not rows:
        print(f'{name:26s} none')
        continue
    v = np.array(rows, float)
    m = np.nanmedian(v, axis=0)
    print(f'{name:26s} {len(v):4d}  {(v[:, 0] >= 0.9).sum():4d}  {v[:, 0].mean():.3f}   {v[:, 0].min():.2f}  {m[1]:9.0f}  {m[2]:7.1f}  {m[3]:7.1f}  {m[4]:6.0f}  {m[5]:6.0f}  {m[6]:6.0f}')
