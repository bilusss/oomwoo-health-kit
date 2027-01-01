#!/usr/bin/env python3
"""Does a scan tell whether the pose is right? The fit of every scan with the map at AMCL's pose, at the true one and at wrong ones.

  uv run --no-project --with numpy --with mcap-ros2-support --with zstandard python bench/amcl/fit_score.py data/bags/NAME MAP.yaml
"""
import sys

import numpy as np
from bag import load_map, messages, stamp, yaw

N, TOL, LIDAR = 72, 0.15, 0.0745


def binned(scan):
    """Median range in every 5 degrees, nan without a return."""
    r = np.asarray(scan.ranges, float)
    k = ((scan.angle_min + np.arange(r.size) * scan.angle_increment + np.pi) / (2 * np.pi / N)).astype(int) % N
    good = np.isfinite(r) & (r > scan.range_min) & (r < 0.99 * scan.range_max)
    return np.array([np.median(r[good & (k == i)]) if (good & (k == i)).any() else np.nan for i in range(N)])


def fit(occ, res, ox, oy, meas, pose, far=8.0):
    x, y, th = pose
    x, y = x + LIDAR * np.cos(th), y + LIDAR * np.sin(th)
    a = th - np.pi + (np.arange(N) + 0.5) * 2 * np.pi / N
    s = np.arange(1, int(far / res / 0.5)) * res * 0.5
    gx = np.floor((x + np.cos(a)[:, None] * s - ox) / res).astype(int)
    gy = np.floor((y + np.sin(a)[:, None] * s - oy) / res).astype(int)
    ok = (gx >= 0) & (gy >= 0) & (gx < occ.shape[1]) & (gy < occ.shape[0])
    hit = np.zeros(ok.shape, bool)
    hit[ok] = occ[gy[ok], gx[ok]]
    want = np.where(hit.any(1), s[hit.argmax(1)], np.nan)
    both = np.isfinite(want) & np.isfinite(meas)
    return (np.abs(want - meas)[both] < TOL).sum() / max(both.sum(), 8)


if __name__ == '__main__':
    occ, free, res, ox, oy = load_map(sys.argv[2])
    scans, truth, amcl = {}, [], []
    for topic, m in messages(sys.argv[1], ['/scan', '/ground_truth/pose', '/amcl_pose']):
        if topic == '/scan':
            scans[round(stamp(m.header), 3)] = m
        elif topic == '/amcl_pose':
            p, c = m.pose.pose, m.pose.covariance
            amcl.append([stamp(m.header), p.position.x, p.position.y, yaw(p.orientation), c[0] + c[7], c[35]])
        else:
            truth.append([stamp(m.header), m.pose.position.x, m.pose.position.y, yaw(m.pose.orientation)])
    t, am = np.array(truth), np.array(amcl)
    t[:, 3] = np.unwrap(t[:, 3])
    first = next(iter(scans.values()))
    print(len(scans), 'scans', len(t), 'true poses', len(am), 'poses of AMCL;', len(first.ranges), 'beams', first.range_min, first.range_max)
    rng, rows = np.random.default_rng(1), []
    fy, fx = np.nonzero(free)
    for a in am:
        s = scans.get(round(a[0], 3))
        if s is None or a[0] < t[0, 0] or a[0] > t[-1, 0]:
            continue
        g = [np.interp(a[0], t[:, 0], t[:, c]) for c in (1, 2, 3)]
        meas = binned(s)
        k = rng.integers(len(fx))
        wrong = (ox + (fx[k] + .5) * res, oy + (fy[k] + .5) * res, rng.uniform(-np.pi, np.pi))
        d, u = rng.uniform(0.3, 1.0), rng.uniform(-np.pi, np.pi)
        near = (g[0] + d * np.cos(u), g[1] + d * np.sin(u), g[2] + rng.normal(0, .2))
        rows.append([np.hypot(a[1] - g[0], a[2] - g[1]), a[4], *(fit(occ, res, ox, oy, meas, p) for p in (a[1:4], g, near, wrong))])
    r = np.array(rows)
    print(f'AMCL off {100 * np.median(r[:, 0]):.1f} cm (median), {100 * np.quantile(r[:, 0], .9):.1f} (90 %), {100 * r[:, 0].max():.0f} (most); '
          f'x y variance >= 0.6 in {np.mean(r[:, 1] >= .6):.1%} of {len(r)}, median {np.median(r[:, 1]):.3f}')
    for name, v in (('at the pose of AMCL', r[:, 2]), ('where it says it is lost', r[r[:, 1] >= .6, 2]), ('at the true pose', r[:, 3]), ('0.3 to 1 m off', r[:, 4]),
                    ('anywhere', r[:, 5])):
        if len(v):
            print(f'{name:26s} {len(v):5d}  fit 1 % {np.quantile(v, .01):.2f}  10 % {np.quantile(v, .1):.2f}  median {np.median(v):.2f}  90 % {np.quantile(v, .9):.2f}  99 % {np.quantile(v, .99):.2f}  most {v.max():.2f}')
