#!/usr/bin/env python3
"""The maintainer's global relocalizer (oomwoo_localization/bnb_relocalizer.py) on recorded scans: one scan against the whole map.

  uv run --no-project --with numpy --with scipy --with mcap-ros2-support --with zstandard python bench/amcl/reloc_bags.py ROS2_TOOLS data/bags/NAME MAP.yaml [N]

And localization_health's quality (share of beams that end within 0.10 m of a wall) at the true pose and at AMCL's.
"""
import importlib.util
import sys
import time

import numpy as np
from bag import load_map, messages, stamp, yaw
from scipy.ndimage import distance_transform_edt

spec = importlib.util.spec_from_file_location('bnb', sys.argv[1] + '/src/oomwoo_localization/oomwoo_localization/bnb_relocalizer.py')
bnb = importlib.util.module_from_spec(spec)
spec.loader.exec_module(bnb)
occ, free, res, ox, oy = load_map(sys.argv[3])
n = int(sys.argv[4]) if len(sys.argv) > 4 else 40
FAR = 8.0         # global_relocalizer pads the map for beams of this length (max_range) and dies of longer ones
scans, truth, amcl = [], [], {}
for topic, m in messages(sys.argv[2], ['/scan', '/ground_truth/pose', '/amcl_pose']):
    if topic == '/scan':
        scans.append(m)
    elif topic == '/amcl_pose':
        p = m.pose.pose
        amcl[round(stamp(m.header), 3)] = p.position.x, p.position.y, yaw(p.orientation)
    else:
        truth.append([stamp(m.header), m.pose.position.x, m.pose.position.y, yaw(m.pose.orientation)])
t = np.array(truth)
t[:, 3] = np.unwrap(t[:, 3])
dist = distance_transform_edt(~occ) * res


def points(m):
    r = np.asarray(m.ranges, float)
    a = m.angle_min + np.arange(r.size) * m.angle_increment
    ok = np.isfinite(r) & (r >= m.range_min) & (r <= FAR)
    return np.stack([0.0745 + r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])], 1)     # in the frame of the base


def quality(xy, pose):
    c, s = np.cos(pose[2]), np.sin(pose[2])
    gx = np.floor((pose[0] + c * xy[:, 0] - s * xy[:, 1] - ox) / res).astype(int)
    gy = np.floor((pose[1] + s * xy[:, 0] + c * xy[:, 1] - oy) / res).astype(int)
    ok = (gx >= 0) & (gy >= 0) & (gx < occ.shape[1]) & (gy < occ.shape[0])
    d = np.full(len(xy), np.inf)
    d[ok] = dist[gy[ok], gx[ok]]
    return (d <= 0.10).mean()


def at(when):
    return [np.interp(when, t[:, 0], t[:, c]) for c in (1, 2, 3)]


q = np.array([(quality(points(m), at(stamp(m.header))), quality(points(m), amcl[round(stamp(m.header), 3)])) for m in scans if round(stamp(m.header), 3) in amcl])
print(f'quality at the true pose: 1 % {np.quantile(q[:, 0], .01):.2f}  median {np.median(q[:, 0]):.2f};  at the pose of AMCL: 1 % {np.quantile(q[:, 1], .01):.2f}  10 % {np.quantile(q[:, 1], .1):.2f}'
      f'  median {np.median(q[:, 1]):.2f}, below 0.5: {np.mean(q[:, 1] < .5):.1%}')
prep = bnb.prepare(bnb.build_likelihood_field(occ, res, 0.10), res, 8.0, 4)
rows = []
for m in [scans[i] for i in np.linspace(5, len(scans) - 1, n).astype(int)]:
    g, xy, t0 = at(stamp(m.header)), points(m), time.time()
    best = bnb.match_bnb(prep, res, (ox, oy), xy)
    x, y, th = best['pose']
    other = bnb.match_bnb(prep, res, (ox, oy), xy, exclude=(x, y, 0.5))
    conf = (best['score'] - (other['score'] if other['pose'] is not None else 0.0)) / best['score']
    rows.append([np.hypot(x - g[0], y - g[1]), abs((th - g[2] + np.pi) % (2 * np.pi) - np.pi), conf, best['score'] / best['n_beams'], time.time() - t0])
r = np.array(rows)
right = r[:, 0] < 0.3
sure = r[:, 2] >= 0.15
print(f'{len(r)} scans matched against the whole map ({occ.shape[1] * res:.0f} x {occ.shape[0] * res:.0f} m): right (< 0.3 m) {right.sum()}, of them sure (confidence >= 0.15) {(right & sure).sum()};'
      f' wrong {(~right).sum()}, of them sure {(~right & sure).sum()}')
print(f'error where right: median {100 * np.median(r[right, 0]):.1f} cm, {np.degrees(np.median(r[right, 1])):.1f} deg; confidence median {np.median(r[:, 2]):.2f}; time median {np.median(r[:, 4]):.2f} s, longest {r[:, 4].max():.2f} s')
