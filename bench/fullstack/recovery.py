#!/usr/bin/env python3
"""What localization_manager and global_relocalizer did in a series of runs, and how long the pose was wrong.

  uv run --no-project --with numpy python bench/fullstack/recovery.py NAME=results/fullstack/seek3/1/a*_r [NAME=...]

Needs runs with a trace.jsonl (gt, amcl) and a cov.log. Per series: alarms, the time of a match, the commits, those of them
that left AMCL more than half a metre off, and the time with such a pose.
"""
import glob
import json
import os
import re
import sys

import numpy as np
from simtime import clock, when

FAR = 0.5


def read(d):
    gt, am = [], []
    for ln in open(f'{d}/trace.jsonl'):
        if ln[2:4] in ('gt', 'am'):
            r = json.loads(ln)
            (gt if r[0] == 'gt' else am).append(r[2:])
    gt, am = np.array(gt, float), np.array(am, float)
    err = np.hypot(*(am[:, c] - np.interp(am[:, 0], gt[:, 0], gt[:, c]) for c in (1, 2)))
    alarms, commits, match, fell, sim = [], [], [], 0, clock(f'{d}/cov.log')
    for ln in open(f'{d}/cov.log', errors='replace'):
        if 'LOCALIZATION LOST (quality' in ln:
            alarms.append(float(sim(when(ln))))
        elif 'committed pose' in ln:
            commits.append(float(sim(when(ln))))
        elif 'low-confidence fix' in ln:
            fell += 1
        else:
            m = re.search(r'relocalizer: conf=.*\((\d+)ms\)', ln)
            if m:
                match.append(int(m[1]) / 1000)
    return gt, am, err, alarms, commits, match, fell


for arg in sys.argv[1:]:
    name, pattern = arg.split('=', 1)
    dirs = sorted(d for p in pattern.split(',') for d in glob.glob(f'{p}/run*') if os.path.exists(f'{d}/trace.jsonl'))
    hours, far, longest, alarms, commits, match, fell, harm, runs = 0.0, 0.0, 0.0, 0, 0, [], 0, [], 0
    for d in dirs:
        gt, am, err, a, c, m, f = read(d)
        if len(am) < 20:
            continue
        runs += 1
        hours += (gt[-1, 0] - gt[0, 0]) / 3600
        # AMCL speaks up only when the robot moves: a pose holds until the next one
        dt = np.diff(np.r_[am[:, 0], gt[-1, 0]])
        far += dt[err > FAR].sum()
        start = None
        for k in range(len(am)):
            if err[k] > FAR:
                start = am[k, 0] if start is None else start
                longest = max(longest, am[k, 0] + dt[k] - start)
            else:
                start = None
        alarms, commits, match, fell = alarms + len(a), commits + len(c), match + m, fell + f
        for t in c:
            k = (am[:, 0] > t + 1) & (am[:, 0] <= t + 12)
            if k.any() and np.median(err[k]) > FAR:
                harm.append((os.path.relpath(d, os.path.commonpath(dirs)), round(t), round(float(np.median(err[k])), 1)))
    print(f'{name}: {runs} runs, {hours:.1f} h;  {alarms} alarms ({alarms / max(hours, 1e-9):.1f} an hour), {commits} commits, {fell} fallbacks')
    if match:
        print(f'   a match takes {np.median(match):.1f} s in the median, nine of ten under {np.quantile(match, .9):.1f} s, {max(match):.1f} s the longest')
    print(f'   pose more than {FAR} m off for {far / 60:.0f} min ({far / 36 / max(hours, 1e-9):.1f} % of the time), {longest:.0f} s at a stretch;  commits that left it so: {len(harm)}')
    for h in harm:
        print('     ', *h)
