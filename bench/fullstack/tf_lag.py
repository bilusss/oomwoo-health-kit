#!/usr/bin/env python3
"""The error of the pose that Nav2 sees, for different values of AMCL's transform_tolerance, from recorded runs.

  uv run --no-project --with numpy python bench/fullstack/tf_lag.py results/fullstack/base1 [results/fullstack/...]

AMCL dates map -> odom `transform_tolerance` seconds into the future, and who asks TF for the latest pose gets the
transform for the time of the odometry. So the correction it uses is that many seconds old: pose(t) = the last estimate of
AMCL from before t - tolerance, moved on by the odometry since. That pose is rebuilt here from wedge_trace's rows (amcl,
odom twist at 10 Hz) and compared with the true one (gt).
"""
import glob
import json
import sys

import numpy as np

TAUS = 5.0, 1.0, 0.5, 0.0


def load(f):
    gt, am, od, bp = [], [], [], []
    for ln in open(f):
        k = ln[2:4]
        if k not in ('gt', 'am', 'od', 'bu'):
            continue
        r = json.loads(ln)
        {'gt': gt, 'amcl': am, 'odom': od, 'bump': bp}[r[0]].append(r[2:3] if r[0] == 'bump' else r[2:])
    return [np.array(v, float).reshape(len(v), -1) for v in (gt, am, od, bp)]


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def track(od):
    """Integrate the twist: t, x, y, yaw of the odometry (only short pieces of it are used)."""
    t, keep = np.unique(od[:, 0], return_index=True)
    v, w = od[keep, 1], od[keep, 2]
    dt = np.diff(t)
    yaw = np.r_[0.0, np.cumsum(dt * (w[1:] + w[:-1]) / 2)]
    mid, dist = (yaw[1:] + yaw[:-1]) / 2, dt * (v[1:] + v[:-1]) / 2
    return t, np.r_[0.0, np.cumsum(dist * np.cos(mid))], np.r_[0.0, np.cumsum(dist * np.sin(mid))], yaw


def seen(tau, gt, am, tr):
    """Position and heading error of the pose in TF at every true sample."""
    k = np.searchsorted(am[:, 0], gt[:, 0] - tau, side='right') - 1
    ok = k >= 0
    t, a = gt[ok, 0], am[k[ok]]
    at = [np.interp(t, tr[0], c) for c in tr[1:]]
    was = [np.interp(a[:, 0], tr[0], c) for c in tr[1:]]
    turn = a[:, 3] - was[2]
    dx, dy = at[0] - was[0], at[1] - was[1]
    x = a[:, 1] + np.cos(turn) * dx - np.sin(turn) * dy
    y = a[:, 2] + np.sin(turn) * dx + np.cos(turn) * dy
    e = np.full(len(gt), np.nan), np.full(len(gt), np.nan)
    e[0][ok] = np.hypot(x - gt[ok, 1], y - gt[ok, 2])
    e[1][ok] = np.degrees(np.abs(wrap(at[2] + turn - gt[ok, 3])))
    return e


def main():
    rows = {}
    runs = 0
    for d in sys.argv[1:]:
        for f in sorted(glob.glob(f'{d}/**/trace.jsonl', recursive=True)):
            gt, am, od, bp = load(f)
            if len(gt) < 300 or len(am) < 20 or len(od) < 300:
                continue
            runs += 1
            tr = track(od)
            bt = np.unique(bp[:, 0]) if len(bp) else np.array([-1e9])
            since = gt[:, 0] - bt[np.maximum(np.searchsorted(bt, gt[:, 0], side='right') - 1, 0)]
            near = (since >= 0) & (since < 10.0)
            for tau in TAUS:
                e = seen(tau, gt, am, tr)
                good = np.isfinite(e[0]) & (gt[:, 0] > 15.0)
                for name, m in (('all', good), ('10 s after a contact', good & near), ('otherwise', good & ~near)):
                    rows.setdefault((name, tau), []).append((e[0][m], e[1][m]))
    print(f'{runs} runs')
    print(f'{"":22s} tolerance   median    90 %    99 %   > 5 cm  > 10 cm  > 30 cm   heading 90 %  99 %')
    for (name, tau), v in sorted(rows.items(), key=lambda kv: (kv[0][0], -kv[0][1])):
        p, a = (np.concatenate(c) for c in zip(*v))
        print(f'{name:22s} {tau:6.1f} s  {100 * np.median(p):6.1f} {100 * np.quantile(p, .9):7.1f} {100 * np.quantile(p, .99):7.1f} cm'
              f' {100 * np.mean(p > .05):6.1f} % {100 * np.mean(p > .1):6.1f} % {100 * np.mean(p > .3):6.1f} %'
              f' {np.quantile(a, .9):10.1f} {np.quantile(a, .99):7.1f} deg')


main()
