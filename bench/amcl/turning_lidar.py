#!/usr/bin/env python3
"""Does ScanOdometry work with a LiDAR that turns? The one in the simulation sees all 360 beams at once.

  uv run --no-project --with numpy --with scipy python bench/amcl/turning_lidar.py REPO data/bags/NAME...

The scans are made again from the map, along the true way of the recording: every beam from where the LiDAR was when that beam was measured.
(Needs scans.npz of odom_kinds.py beside the bag.) "at once": as the simulation does it. "turning": one turn in 0.2 s, and ScanOdometry is
told when each beam was measured. "turning, not told": the same scans, taken for scans at once.
"""
import math
import re
import sys

import numpy as np
from bag import load_map
from scipy.ndimage import distance_transform_edt, gaussian_filter, map_coordinates, zoom

repo, bags = sys.argv[1], sys.argv[2:]
sys.path.insert(0, f'{repo}/src/oomwoo_localization/oomwoo_localization')
from scan_odometry import ScanOdometry                                                              # noqa: E402

UP = 4


class World:
    """The map, its walls made smooth, as the distance to the next wall."""

    def __init__(self, path):
        occ, _, res, self.ox, self.oy = load_map(path)
        fine = zoom(gaussian_filter(occ.astype(np.float32), 0.6), UP, order=1, grid_mode=True, mode='nearest')
        self.res = res / UP
        wall = fine > 0.4
        self.away = (distance_transform_edt(~wall) * self.res).astype(np.float32)

    def see(self, x, y, angle, most=10.0):
        r, c, s = np.zeros_like(x), np.cos(angle), np.sin(angle)
        for _ in range(80):
            d = map_coordinates(self.away, [(y + r * s - self.oy) / self.res - 0.5, (x + r * c - self.ox) / self.res - 0.5], order=1, mode='constant', cval=9.0)
            r = np.minimum(r + np.where(d > self.res, d, 0.0), most + 1)
        r[r > most] = np.inf
        return r


def body(v):
    e = np.diff(v, axis=0)
    c, s = np.cos(v[:-1, 2]), np.sin(v[:-1, 2])
    return np.stack([c * e[:, 0] + s * e[:, 1], c * e[:, 1] - s * e[:, 0], e[:, 2]], 1)


def after_ten(v, true, n):
    def path(w):
        h = np.concatenate([[0], np.cumsum(w[:, 2])])
        c, s = np.cos(h[:-1]), np.sin(h[:-1])
        return np.concatenate([[[0, 0]], np.cumsum(np.stack([c * w[:, 0] - s * w[:, 1], s * w[:, 0] + c * w[:, 1]], 1), 0)]), h
    (pv, hv), (pt, ht) = path(v), path(true)
    dv, dt = pv[n:] - pv[:-n], pt[n:] - pt[:-n]

    def rot(q, h):
        return np.stack([np.cos(h) * q[:, 0] + np.sin(h) * q[:, 1], np.cos(h) * q[:, 1] - np.sin(h) * q[:, 0]], 1)
    return np.hypot(*(rot(dv, hv[:-n]) - rot(dt, ht[:-n])).T), np.degrees(np.abs((hv[n:] - hv[:-n]) - (ht[n:] - ht[:-n])))


for b in bags:
    z = dict(np.load(f'{b}/scans.npz'))
    od, gt, ts, lidar = z['od'], z['gt'], z['ts'], z['sensor']
    for v in (od, gt):
        v[:, 3] = np.unwrap(v[:, 3])
    ts = np.unique(ts[(ts > max(od[0, 0], gt[0, 0]) + 0.5) & (ts < min(od[-1, 0], gt[-1, 0]) - 0.5)])
    name = re.sub(r'/$', '', b).split('/')[-1]
    base = name.replace('_day2', '')
    m = f'worlds/sd/{base}/{base}.yaml' if name.startswith('sd_') else f'{repo}/src/oomwoo_sim_support/maps/{name}.yaml'
    world = World(m)
    beams = np.arange(360) * math.radians(1.0)
    print(f'{name}: {len(ts)} scans')
    for label, turn, told in (('at once', 0.0, False), ('turning', 0.2, True), ('turning, not told', 0.2, False)):
        when = ts[:, None] + beams / (2 * math.pi) * turn
        x, y, h = (np.interp(when, gt[:, 0], gt[:, c]) for c in (1, 2, 3))
        r = world.see((x + lidar[0] * np.cos(h)).ravel(), (y + lidar[0] * np.sin(h)).ravel(), (h + beams).ravel()).reshape(x.shape)
        rng = np.random.default_rng(1)
        r += rng.normal(0, 0.01, r.shape)
        r[rng.random(r.shape) < 0.05] = np.inf
        so, j, poses, end = ScanOdometry(), 0, [], []
        for o in od:
            so.on_wheels(*o)
            while j < len(ts) and ts[j] + turn <= o[0]:
                hit = np.isfinite(r[j]) & (r[j] > 0.1)
                so.on_scan(ts[j], r[j][hit], beams[hit], lidar, beams[hit] / (2 * math.pi) * turn if told else None)
                end.append(so._last[0])
                poses.append(so._last[1])
                j += 1
        true = body(np.stack([np.interp(end, gt[:, 0], gt[:, c]) for c in (1, 2, 3)], 1))
        d, w = after_ten(body(np.array(poses)), true, 50)
        print(f'   {label:18s} after 10 s: median {100 * np.median(d):.1f} cm, 90 % {100 * np.percentile(d, 90):.1f}, 99 % {100 * np.percentile(d, 99):.1f}, most {100 * d.max():.1f} | heading median {np.median(w):.2f} deg, 99 % {np.percentile(w, 99):.2f}')
