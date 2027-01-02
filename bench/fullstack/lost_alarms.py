#!/usr/bin/env python3
"""Was the pose really lost when kidnap_recovery or localization_manager said so? From runs with a trace.jsonl (gt, amcl) and a cov.log.

  uv run --no-project --with numpy python bench/fullstack/lost_alarms.py results/fullstack/seek2

For every alarm: the true error of AMCL's pose then, and how the recovery ended.
"""
import glob
import json
import os
import sys

import numpy as np
from simtime import clock, when

total = []
for d in sys.argv[1:]:
    for f in sorted(glob.glob(f'{d}/**/trace.jsonl', recursive=True)):
        gt, am = [], []
        for ln in open(f):
            if ln[2:4] in ('gt', 'am'):
                r = json.loads(ln)
                (gt if r[0] == 'gt' else am).append(r[2:])
        gt, am = np.array(gt, float), np.array(am, float)
        if len(am) < 20:
            continue
        g = np.stack([np.interp(am[:, 0], gt[:, 0], gt[:, c]) for c in (1, 2)], 1)
        err = np.hypot(am[:, 1] - g[:, 0], am[:, 2] - g[:, 1])
        alarms, log = [], os.path.join(os.path.dirname(f), 'cov.log')
        sim = clock(log)
        for ln in open(log, errors='replace'):
            if 'localization lost (cov trace' in ln or 'LOCALIZATION LOST (quality' in ln:
                t = float(sim(when(ln)))
                k = np.searchsorted(am[:, 0], [t - 2.0, t + 0.1])       # AMCL speaks up only when the robot moves
                alarms.append([t, float(np.median(err[max(min(k[0], k[1] - 1), 0):max(k[1], 1)])), '?'])
            elif alarms and alarms[-1][2] == '?' and ('RELOCALIZED in' in ln or 'relocalization FAILED' in ln):
                alarms[-1][2] = 'found' if 'RELOCALIZED' in ln else 'gave up'
            elif alarms and alarms[-1][2] == '?' and ('committed pose' in ln or 'low-confidence fix' in ln):    # localization_manager
                alarms[-1][2] = 'found' if 'committed' in ln else 'gave up'
        name = os.path.basename(os.path.dirname(f))
        e = np.array([a[1] for a in alarms])
        total += [a + [name] for a in alarms]
        print(f'{name:30s} {am[-1, 0] / 60:4.0f} min  error median {100 * np.median(err):4.1f} cm, 90 % {100 * np.quantile(err, .9):5.1f}, 99 % {100 * np.quantile(err, .99):6.1f}'
              f'   alarms {len(alarms):3d}, with an error < 0.3 m {int(np.sum(e < .3)):3d}, gave up {sum(a[2] == "gave up" for a in alarms):3d}')
e = np.array([a[1] for a in total])
if len(e):
    print(f'\n{len(e)} alarms; true error then: median {np.nanmedian(e):.2f} m; < 0.1 m {np.mean(e < .1):.0%}, < 0.3 m {np.mean(e < .3):.0%}, > 1 m {np.mean(e > 1):.0%}')
    for how in ('found', 'gave up', '?'):
        v = np.array([a[1] for a in total if a[2] == how])
        if len(v):
            print(f'  {how:8s} {len(v):4d}  error before: median {np.nanmedian(v):.2f} m')
