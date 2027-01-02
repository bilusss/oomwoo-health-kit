#!/usr/bin/env python3
"""How wrong is the odometry of the wheels in a recording, and when?

  uv run --no-project --with numpy --with mcap-ros2-support --with zstandard python bench/amcl/wheels.py data/bags/NAME...
"""
import json
import os
import sys

import numpy as np
from bag import messages, stamp, yaw

for d in sys.argv[1:]:
    od, gt = [], []
    for topic, m in messages(d, ['/odom_wheel', '/ground_truth/pose']):
        p = m.pose if topic == '/ground_truth/pose' else m.pose.pose
        (gt if topic == '/ground_truth/pose' else od).append([stamp(m.header), p.position.x, p.position.y, yaw(p.orientation)])
    od, gt = (np.array(v)[np.unique(np.array(v)[:, 0], return_index=True)[1]] for v in (od, gt))
    for v in (od, gt):
        v[:, 3] = np.unwrap(v[:, 3])
    t = np.arange(max(od[0, 0], gt[0, 0]) + 1, min(od[-1, 0], gt[-1, 0]), 0.5)
    o, g = (np.stack([np.interp(t, v[:, 0], v[:, c]) for c in (1, 2, 3)], 1) for v in (od, gt))

    def body(v):
        """Motion in each half second, in the frame of the robot at its start: ahead, left, turn."""
        e = np.diff(v, axis=0)
        c, s = np.cos(v[:-1, 2]), np.sin(v[:-1, 2])
        return np.stack([c * e[:, 0] + s * e[:, 1], c * e[:, 1] - s * e[:, 0], e[:, 2]], 1)
    bo, bg = body(o), body(g)
    bump = []
    f = f'{d}/trace.jsonl'
    if os.path.exists(f):
        bump = [json.loads(ln)[2] for ln in open(f) if ln.startswith('["bump"')]
    b = np.zeros(len(bo), bool)
    k = np.searchsorted(t, np.array(bump)) - 1 if bump else np.array([], int)
    b[k[(k >= 0) & (k < len(b))]] = True
    e = bo - bg
    print(f'{os.path.basename(d)}: {t[-1] - t[0]:.0f} s, {np.abs(bg[:, 0]).sum():.0f} m, turned {np.degrees(np.abs(bg[:, 2]).sum()) / 360:.0f} times round; touching something in {b.mean():.0%} of the half seconds')
    for name, m in (('touching', b), ('free', ~b)):
        way, turn = np.abs(bg[m, 0]).sum(), np.degrees(np.abs(bg[m, 2]).sum())
        print(f'  {name:9s} true {way:6.1f} m {turn:7.0f} deg | the wheels are off by {np.abs(e[m, 0]).sum():6.2f} m ahead, {np.abs(e[m, 1]).sum():5.2f} m sideways, {np.degrees(np.abs(e[m, 2]).sum()):6.0f} deg'
              f' | in sum {e[m, 0].sum():+6.2f} m, {np.degrees(e[m, 2].sum()):+6.0f} deg')
    big = np.argsort(-np.abs(e[:, 2]))[:5]
    print('  worst half seconds (deg):', ', '.join(f'{t[i]:.0f} s {np.degrees(e[i, 2]):+.0f}{" touching" if b[i] else ""}' for i in big))
