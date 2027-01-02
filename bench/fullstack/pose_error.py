#!/usr/bin/env python3
"""The error of AMCL's pose along a run, every 30 s:  uv run --no-project --with numpy python bench/fullstack/pose_error.py RUN_DIR [STEP]"""
import json
import sys

import numpy as np

gt, am = [], []
for ln in open(sys.argv[1] + '/trace.jsonl'):
    if ln[2:4] in ('gt', 'am'):
        r = json.loads(ln)
        (gt if r[0] == 'gt' else am).append(r[2:])
gt, am = np.array(gt, float), np.array(am, float)
e = np.hypot(am[:, 1] - np.interp(am[:, 0], gt[:, 0], gt[:, 1]), am[:, 2] - np.interp(am[:, 0], gt[:, 0], gt[:, 2]))
step = float(sys.argv[2]) if len(sys.argv) > 2 else 30.0
print(f'{len(am)} poses over {am[-1, 0]:.0f} s: median {100 * np.median(e):.1f} cm, 90 % {100 * np.quantile(e, .9):.1f}, 99 % {100 * np.quantile(e, .99):.1f}, most {100 * e.max():.0f}')
print('most in each %.0f s (cm):' % step, ' '.join(f'{100 * e[(am[:, 0] >= t) & (am[:, 0] < t + step)].max():.0f}' if ((am[:, 0] >= t) & (am[:, 0] < t + step)).any() else '-' for t in np.arange(0, am[-1, 0], step)))
