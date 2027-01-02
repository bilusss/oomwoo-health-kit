#!/usr/bin/env python3
"""How much the wheels turned for nothing, in runs on odom_source:=robot_wheels:

  uv run --no-project --with numpy python bench/fullstack/slip.py NAME=results/fullstack/push1/1 ...

From a trace.jsonl: the way by the twist of /odom (the wheels) against the true way (gt), and the same for the turning.
"""
import glob
import json
import sys

import numpy as np


def one(f):
    gt, od, bp = [], [], []
    for ln in open(f):
        k = ln[2:4]
        if k in ('gt', 'od', 'bu'):
            r = json.loads(ln)
            {'gt': gt, 'od': od, 'bu': bp}[k].append(r[2:3] if k == 'bu' else r[2:6])
    gt, od = np.array(gt, float), np.array([(r + [0, 0])[:3] for r in od], float)
    t, i = np.unique(gt[:, 0], return_index=True)
    g = gt[i]
    true = np.hypot(np.diff(g[:, 1]), np.diff(g[:, 2])).sum()
    turn = np.abs(np.diff(np.unwrap(g[:, 3]))).sum()
    t, i = np.unique(od[:, 0], return_index=True)
    o = od[i]
    dt = np.minimum(np.diff(t), 0.5)
    return true, (np.abs(o[1:, 1]) * dt).sum(), np.degrees(turn), np.degrees((np.abs(o[1:, 2]) * dt).sum()), (g[-1, 0] - g[0, 0]) / 60


for arg in sys.argv[1:]:
    name, d = arg.split('=', 1)
    rows = {}
    for f in sorted(glob.glob(f'{d}/*/run*/trace.jsonl')):
        rows.setdefault(f.split('/')[-3], []).append(one(f))
    print(f'{name}: true way, and what the wheels counted beyond it')
    flats = []
    for k, v in rows.items():
        v = np.array(v)
        if k[0] == 'a':
            flats += list(v)
        print(f'  {k:14s} {len(v)} runs  {v[:, 0].mean():5.0f} m  + {(v[:, 1] - v[:, 0]).mean():5.1f} m  ({(v[:, 1] - v[:, 0]).sum() / v[:, 0].sum():4.0%})   turning {v[:, 2].mean():7.0f}  + {(v[:, 3] - v[:, 2]).mean():6.0f} deg')
    if flats:
        v = np.array(flats)
        print(f'  flats together {len(v)} runs  {v[:, 0].mean():5.0f} m  + {(v[:, 1] - v[:, 0]).mean():5.1f} m  ({(v[:, 1] - v[:, 0]).sum() / v[:, 0].sum():4.0%})')
