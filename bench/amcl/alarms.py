#!/usr/bin/env python3
"""What AMCL says around the moments when its variance passes kidnap_recovery's limit.

  uv run --no-project --with numpy --with mcap-ros2-support --with zstandard python bench/amcl/alarms.py data/bags/NAME MAP.yaml
"""
import sys

import numpy as np
from bag import load_map, messages, stamp, yaw
from fit_score import binned, fit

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
bad = np.flatnonzero(am[:, 4] >= .6)
show = sorted({j for i in bad for j in range(max(0, i - 4), min(len(am), i + 5))})
last = None
print('   time   off cm  off deg  var xy  var yaw   fit at AMCL, at the truth')
for i in show:
    if last is not None and i != last + 1:
        print()
    last = i
    a = am[i]
    g = [np.interp(a[0], t[:, 0], t[:, c]) for c in (1, 2, 3)]
    s = scans.get(round(a[0], 3))
    f = [fit(occ, res, ox, oy, binned(s), p) for p in (a[1:4], g)] if s else [np.nan] * 2
    print(f'{a[0]:8.1f} {100 * np.hypot(a[1] - g[0], a[2] - g[1]):7.1f} {np.degrees((a[3] - g[2] + np.pi) % (2 * np.pi) - np.pi):8.1f} {a[4]:7.2f} {a[5]:8.2f}   {f[0]:6.2f} {f[1]:6.2f}'
          + ('  <- alarm' if i in bad else ''))
