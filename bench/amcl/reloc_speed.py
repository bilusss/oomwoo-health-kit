#!/usr/bin/env python3
"""Two versions of global_relocalizer's matcher on the same recorded scans: the time, and whether they give the same answer.

  uv run --no-project --with numpy --with mcap-ros2-support --with zstandard python bench/amcl/reloc_speed.py \\
      OLD_CHECKOUT NEW_CHECKOUT data/bags/NAME=MAP.yaml ...

Each scan is matched twice, as the node does it: for the best pose, and for the best one at least half a metre away from it.
"""
import importlib.util
import sys
import time

import numpy as np
from bag import load_map, messages, stamp, yaw


def matcher(checkout, name):
    spec = importlib.util.spec_from_file_location(name, f'{checkout}/src/oomwoo_localization/oomwoo_localization/bnb_relocalizer.py')
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


def both(m, prep, res, origin, xy):
    t = time.time()
    a = m.match_bnb(prep, res, origin, xy)
    b = m.match_bnb(prep, res, origin, xy, exclude=(a['pose'][0], a['pose'][1], 0.5))
    return a, b, time.time() - t


old, new = matcher(sys.argv[1], 'old'), matcher(sys.argv[2], 'new')
for arg in sys.argv[3:]:
    bag, path = arg.split('=')
    occ, _, res, ox, oy = load_map(path)
    scans, truth = [], []
    for topic, m in messages(bag, ['/scan', '/ground_truth/pose']):
        if topic == '/scan':
            scans.append(m)
        else:
            truth.append([stamp(m.header), m.pose.position.x, m.pose.position.y, yaw(m.pose.orientation)])
    t, rows = np.array(truth), []
    prep = old.prepare(old.build_likelihood_field(occ, res, 0.10), res, 8.0, 4)
    for m in [scans[i] for i in np.linspace(5, len(scans) - 1, 24).astype(int)]:
        r = np.asarray(m.ranges, float)
        a = m.angle_min + np.arange(r.size) * m.angle_increment
        ok = np.isfinite(r) & (r >= m.range_min) & (r <= 8.0)
        xy = np.stack([0.0745 + r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])], 1)       # in the frame of the base
        (a, b, tn), (c, d, to) = both(new, prep, res, (ox, oy), xy), both(old, prep, res, (ox, oy), xy)
        g = [np.interp(stamp(m.header), t[:, 0], t[:, k]) for k in (1, 2)]
        rows.append([to, tn, a['pose'] == c['pose'] and b['pose'] == d['pose'] and a['score'] == c['score'] and b['score'] == d['score'],
                     np.hypot(a['pose'][0] - g[0], a['pose'][1] - g[1]), (a['score'] - b['score']) / a['score']])
    r = np.array(rows, float)
    print(f'{bag.rsplit("/", 1)[-1]:20s} old {np.median(r[:, 0]):5.2f} s, at most {r[:, 0].max():5.2f};  new {np.median(r[:, 1]):5.2f} s, at most {r[:, 1].max():5.2f};'
          f'  same answer {int(r[:, 2].sum())} of {len(r)};  right (< 0.3 m) {int((r[:, 3] < .3).sum())}, confidence of the wrong ones {r[r[:, 3] >= .3, 4].round(2)}', flush=True)
