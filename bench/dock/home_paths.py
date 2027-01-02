#!/usr/bin/env python3
"""Ways to the dock as Nav2's NavFn would choose them, on the maps of the ten flats, for different inflation layers.

  uv run --no-project --with numpy --with scipy python bench/dock/home_paths.py

NavFn adds 50 + 0.8 * cost per cell. For every setting: the share of starts (all places where the robot fits) on whose way
the robot would touch something (its centre comes nearer than 0.1745 m to an obstacle on the map), how many have no way
at all, and how much longer the ways are than with the settings of now.
"""
import glob
import math
import os
import re
import sys

import numpy as np
from scipy.ndimage import distance_transform_edt
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import dijkstra

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..')
sys.path.insert(0, os.path.join(ROOT, 'bench', 'amcl'))
BODY = 0.1745
# name: (inscribed radius = robot_radius of the costmap, inflation_radius, cost_scaling_factor)
SETTINGS = {'now': (0.1745, 0.10, 10.0), 'soft 0.35/6': (0.10, 0.35, 6.0), 'soft 0.35/3': (0.10, 0.35, 3.0), 'soft 0.25/3': (0.10, 0.25, 3.0),
            'soft 0.50/3': (0.10, 0.50, 3.0), 'soft 0.25/1': (0.10, 0.25, 1.0), 'soft 0.25/6': (0.10, 0.25, 6.0), 'soft 0.25/10': (0.10, 0.25, 10.0),
            'soft 0.35/10': (0.10, 0.35, 10.0), 'soft 0.20/1': (0.10, 0.20, 1.0), 'hard 0.175': (0.1745, 0.1745, 10.0)}


def load_map(path):
    info = dict(ln.split(':', 1) for ln in open(path) if ':' in ln)
    b = open(os.path.join(os.path.dirname(path), info['image'].strip()), 'rb').read()
    head = re.match(rb'P5\s+(?:#.*\n)*\s*(\d+)\s+(\d+)\s+(\d+)\s', b)
    w, h = int(head[1]), int(head[2])
    px = np.frombuffer(b, np.uint8, w * h, head.end()).reshape(h, w)[::-1]
    o = [float(v) for v in info['origin'].strip().strip('[]').split(',')]
    return px < 90, float(info['resolution']), o[0], o[1]


def ways(cost, goal):
    """Dijkstra from the goal over the free cells: length-weighted cost, and the next cell on the way."""
    h, w = cost.shape
    ok = np.isfinite(cost)
    ids = np.arange(h * w).reshape(h, w)
    r, c, v = [], [], []
    for di, dj in ((0, 1), (1, 0), (1, 1), (1, -1)):
        a = (slice(0, h - di), slice(max(0, -dj), w - max(0, dj)))
        b = (slice(di, h), slice(max(0, dj), w + min(0, dj)))
        k = ok[a] & ok[b]
        r.append(ids[a][k])
        c.append(ids[b][k])
        v.append((cost[a][k] + cost[b][k]) / 2 * math.hypot(di, dj))
    g = coo_matrix((np.concatenate(v), (np.concatenate(r), np.concatenate(c))), shape=(h * w, h * w)).tocsr()
    return dijkstra(g, directed=False, indices=goal, return_predecessors=True)


def flat(path):
    """The map, the distance to the nearest obstacle, and the cell in front of the dock."""
    occ, res, ox, oy = load_map(path)
    args = open(os.path.join(os.path.dirname(path), 'dock.args')).read()
    dx, dy, yaw = (float(re.search(rf'{k}:=(\S+)', args)[1]) for k in ('dock_x', 'dock_y', 'dock_yaw_deg'))
    gx, gy = dx - 0.8 * math.cos(math.radians(yaw)), dy - 0.8 * math.sin(math.radians(yaw))
    return occ, res, ox, oy, distance_transform_edt(~occ) * res, int((gy - oy) / res) * occ.shape[1] + int((gx - ox) / res)


def prices(occ, d, inscribed, radius, scale):
    """What NavFn adds per cell, inf where it does not go."""
    cost = np.where(d <= radius, 252.0 * np.exp(-scale * (d - inscribed)), 0.0)
    cost = np.where(d <= min(inscribed, radius), np.inf, 50 + 0.8 * np.minimum(cost, 252.0))
    cost[occ] = np.inf
    return cost


def main():
    total = {n: [0, 0, 0, 0.0, 0.0] for n in SETTINGS}
    for f in sorted(glob.glob(f'{ROOT}/worlds/sd/*/sd_*_dock.yaml')):
        occ, res, _, _, d, goal = flat(f)
        fits = None
        for n, (inscribed, radius, scale) in SETTINGS.items():
            dist, prev = ways(prices(occ, d, inscribed, radius, scale), goal)
            if fits is None:        # the robot fits there, and stock Nav2 finds a way
                fits = np.flatnonzero((d.ravel() >= BODY) & np.isfinite(dist))
                starts = np.random.default_rng(1).choice(fits, 400, replace=False)
            for s in starts:
                total[n][0] += 1
                if not np.isfinite(dist[s]):
                    total[n][1] += 1
                    continue
                p, narrow, length = s, 9.0, 0.0
                while p != goal and p >= 0:
                    q = prev[p]
                    narrow = min(narrow, d.flat[p])
                    length += res * (math.sqrt(2) if abs(q // d.shape[1] - p // d.shape[1]) + abs(q % d.shape[1] - p % d.shape[1]) == 2 else 1)
                    p = q
                total[n][2] += narrow < BODY - 1e-6
                total[n][3] += length
                total[n][4] += narrow < BODY + 0.05
    base = total['now'][3] / (total['now'][0] - total['now'][1])
    for n, (k, none, tight, length, close) in total.items():
        print(f'{n:14s} {k} starts: no way {none / k:6.1%}   the robot would touch something {tight / k:6.1%}, pass with less than 5 cm to spare {close / k:6.1%}   length {length / max(k - none, 1):5.2f} m ({length / max(k - none, 1) / base - 1:+.0%})')


if __name__ == '__main__':
    main()
