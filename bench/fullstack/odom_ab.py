#!/usr/bin/env python3
"""Coverage and AMCL's error, per case and arm, of several batches side by side:

  uv run --no-project --with numpy python bench/fullstack/odom_ab.py NAME=results/fullstack/<batch>/<inst> ...
"""
import glob
import json
import os
import re
import sys

import numpy as np


def run(d):
    """coverage, AMCL's error: median, 99 %, most (cm), seconds over 30 cm."""
    cov = np.nan
    for f in sorted(glob.glob(f'{d}/cov.log*')) + [f'{d}/run.out', f'{d}/runner.out', f'{d}/loop.log']:
        if os.path.exists(f):
            m = re.findall(r'COVERAGE_SUMMARY coverage=([\d.]+)', open(f, errors='replace').read())
            cov = float(m[-1]) if m else cov
    f = f'{d}/report.json'
    if os.path.exists(f):
        r = json.load(open(f))
        cov = r.get('coverage', r.get('final_coverage', cov))
    gt, am = [], []
    f = f'{d}/trace.jsonl'
    if os.path.exists(f):
        for ln in open(f):
            if ln[2:4] in ('gt', 'am'):
                r = json.loads(ln)
                (gt if r[0] == 'gt' else am).append(r[2:6])
    if len(am) < 5:
        return cov, np.nan, np.nan, np.nan, np.nan
    gt, am = np.array(gt, float), np.array(am, float)
    e = 100 * np.hypot(am[:, 1] - np.interp(am[:, 0], gt[:, 0], gt[:, 1]), am[:, 2] - np.interp(am[:, 0], gt[:, 0], gt[:, 2]))
    dt = np.minimum(np.diff(am[:, 0], append=am[-1, 0]), 5.0)
    return cov, np.median(e), np.percentile(e, 99), e.max(), dt[e > 30].sum()


if __name__ == '__main__':
    arms = [a.split('=', 1) for a in sys.argv[1:]]
    data = {n: {} for n, _ in arms}
    for n, d in arms:
        for r in sorted(glob.glob(f'{d}/*/run*/')):
            data[n].setdefault(r.split('/')[-3], []).append(run(r.rstrip('/')))
    labels = sorted({k for v in data.values() for k in v}, key=lambda k: (k[0] == 'a', k))
    for n, _ in arms:
        print(f'\n{n}:   coverage of each run | AMCL: median, 99 %, most (cm), seconds over 30 cm')
        flats = []
        for k in labels:
            v = np.array(data[n].get(k, []), float)
            if not len(v):
                continue
            if k[0] == 'a':
                flats += list(v[:, 0])
            print(f'  {k:16s} {" ".join("%.2f" % c for c in v[:, 0]):26s} | {np.nanmedian(v[:, 1]):5.1f} {np.nanmedian(v[:, 2]):6.1f} {np.nanmax(v[:, 3]):6.0f}  {" ".join("%.0f" % s for s in v[:, 4])}')
        if flats:
            print(f'  flats: {len(flats)} runs, mean {np.nanmean(flats):.3f}, 90 % reached {np.nansum(np.array(flats) >= 0.9):.0f}, below 30 % {np.nansum(np.array(flats) < 0.3):.0f}')
