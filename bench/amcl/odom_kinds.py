#!/usr/bin/env python3
"""Kinds of odometry on a recording, each against the truth, from scan to scan:

  uv run --no-project --with numpy --with mcap-ros2-support --with zstandard python bench/amcl/odom_kinds.py data/bags/NAME... [--keep 0]

  wheels  the way and the turns from the encoders          gyro   the way from the encoders, the turns from a gyro
  bumper  the same, no way ahead while a bumper is pressed  node   scan_odometry of oomwoo_localization (--repo), message by message
The gyro is made from the truth: 0.5 % scale error, 0.02 deg/s of bias. The scans get 1 cm of noise and lose 5 % of their beams.
"""
import argparse
import json
import math
import os
import time

import sys

import numpy as np
from bag import messages, stamp, yaw

ap = argparse.ArgumentParser()
ap.add_argument('bags', nargs='+')
ap.add_argument('--noise', type=float, default=0.01)
ap.add_argument('--drop', type=float, default=0.05)
ap.add_argument('--until', type=float, default=1e9)
ap.add_argument('--repo', help='a checkout of oomwoo-ros2-tools: also its ScanOdometry, fed message by message')
a = ap.parse_args()


def load(d):
    """Scans, encoders, truth and the place of the LiDAR, as arrays; kept beside the bag, a zstd bag takes half a minute."""
    f = f'{d}/scans.npz'
    if not os.path.exists(f):
        od, gt, ts, ranges, tf, ang = [], [], [], [], {}, None
        for topic, m in messages(d, ['/scan', '/odom_wheel', '/ground_truth/pose', '/tf_static']):
            if topic == '/scan':
                ts.append(stamp(m.header)); ranges.append(np.array(m.ranges, np.float32))
                ang = m.angle_min, m.angle_increment, m.header.frame_id
            elif topic == '/tf_static':
                for t in m.transforms:
                    v, q = t.transform.translation, t.transform.rotation
                    tf[t.child_frame_id] = (t.header.frame_id, v.x, v.y, yaw(q))
            else:
                p = m.pose if topic == '/ground_truth/pose' else m.pose.pose
                (gt if topic == '/ground_truth/pose' else od).append([stamp(m.header), p.position.x, p.position.y, yaw(p.orientation)])
        x = y = w = 0.0
        k = ang[2]
        while k in tf:
            k, tx, ty, tw = tf[k]
            x, y, w = tx + math.cos(tw) * x - math.sin(tw) * y, ty + math.sin(tw) * x + math.cos(tw) * y, tw + w
        od, gt = (np.array(v)[np.unique(np.array(v)[:, 0], return_index=True)[1]] for v in (od, gt))
        np.savez_compressed(f, ts=np.array(ts), ranges=np.array(ranges), angles=np.array(ang[:2]), sensor=np.array([x, y, w]), od=od, gt=gt)
    return dict(np.load(f))


def body(v):
    e = np.diff(v, axis=0)
    c, s = np.cos(v[:-1, 2]), np.sin(v[:-1, 2])
    return np.stack([c * e[:, 0] + s * e[:, 1], c * e[:, 1] - s * e[:, 0], e[:, 2]], 1)


for d in a.bags:
    z = load(d)
    od, gt, ts = z['od'], z['gt'], z['ts']
    for v in (od, gt):
        v[:, 3] = np.unwrap(v[:, 3])
    good = (ts > max(od[0, 0], gt[0, 0])) & (ts < min(od[-1, 0], gt[-1, 0], ts[0] + a.until))
    ts, rg = ts[good], z['ranges'][good]
    ts, first = np.unique(ts, return_index=True); rg = rg[first]
    rng = np.random.default_rng(1)
    rg = rg + rng.normal(0, a.noise, rg.shape)
    rg[rng.random(rg.shape) < a.drop] = np.inf
    at = lambda v, t: np.stack([np.interp(t, v[:, 0], v[:, c]) for c in (1, 2, 3)], 1)              # noqa: E731
    true = body(at(gt, ts))
    # the encoders between two scans, at 50 Hz, with the heading of the gyro
    fine = body(od[:, 1:])
    tm = (od[1:, 0] + od[:-1, 0]) / 2
    hd = np.interp(od[:, 0], gt[:, 0], gt[:, 3])
    hd = 1.005 * (hd - hd[0]) + math.radians(0.02) * (od[:, 0] - od[0, 0])
    bump = np.array([json.loads(ln)[2] for ln in open(f'{d}/trace.jsonl') if ln.startswith('["bump"')] or [-9.0])
    k = np.searchsorted(bump, tm + 0.02)
    pressed = (k > 0) & (tm - bump[np.maximum(k - 1, 0)] < 0.15)
    i = np.clip(np.searchsorted(ts, tm) - 1, -1, len(ts) - 2)
    seg = lambda w: np.bincount(i[i >= 0], w[i >= 0], len(ts) - 1)                                   # noqa: E731
    h0 = np.interp(ts, od[:, 0], hd)
    rel = (hd[1:] + hd[:-1]) / 2 - h0[np.maximum(i, 0)]

    def way(ahead):
        return np.stack([seg(ahead * np.cos(rel)), seg(ahead * np.sin(rel)), np.diff(h0)], 1)
    kinds = {'wheels': body(at(od, ts)), 'gyro': way(fine[:, 0]), 'bumper': way(np.where(pressed, np.minimum(fine[:, 0], 0), fine[:, 0]))}
    if a.repo:
        sys.path.insert(0, f'{a.repo}/src/oomwoo_localization/oomwoo_localization')
        from scan_odometry import ScanOdometry
        so, t1, poses, seen, took = ScanOdometry(), time.time(), [], [], 0.0
        ang = z['angles'][0] + np.arange(rg.shape[1]) * z['angles'][1]
        j = 0
        for o in od:
            so.on_wheels(*o)
            while j < len(ts) and ts[j] <= o[0]:
                ok = np.isfinite(rg[j]) & (rg[j] > 0.1) & (rg[j] < 9.9)
                seen.append(so.at(ts[j]))
                t2 = time.time()
                so.on_scan(ts[j], rg[j][ok], ang[ok], z['sensor'])
                took += time.time() - t2
                poses.append(so.at(ts[j]))
                j += 1
        kinds['node'] = body(np.array(poses))
        # what AMCL gets: the pose at the time of the scan, before that scan has put it right
        kinds['amcl'] = body(np.array(seen))
        print(f'  ScanOdometry {1000 * took / len(ts):.1f} ms a scan')
    touch = seg(pressed.astype(float)) > 0
    print(f'{os.path.basename(d)}: {ts[-1] - ts[0]:.0f} s, scan every {np.median(np.diff(ts)):.2f} s; touching in {touch.mean():.0%} of the steps')
    for name, v in kinds.items():
        e = v - true
        xy = np.hypot(e[:, 0], e[:, 1])
        out = []
        for m in (touch, ~touch):
            out.append(f'{xy[m].sum():6.2f} m {np.degrees(np.abs(e[m, 2]).sum()):6.0f} deg, 99 % of the steps < {100 * np.percentile(xy[m], 99):4.1f} cm, worst {100 * xy[m].max():5.1f}')
        # how far off after ten seconds, from any start
        n = int(round(10 / np.median(np.diff(ts))))

        def path(w):
            h = np.concatenate([[0], np.cumsum(w[:, 2])])
            c, s = np.cos(h[:-1]), np.sin(h[:-1])
            return np.concatenate([[[0, 0]], np.cumsum(np.stack([c * w[:, 0] - s * w[:, 1], s * w[:, 0] + c * w[:, 1]], 1), 0)]), h
        (pv, hv), (pt, ht) = path(v), path(true)
        dv, dt = pv[n:] - pv[:-n], pt[n:] - pt[:-n]
        rot = lambda q, h: np.stack([np.cos(h) * q[:, 0] + np.sin(h) * q[:, 1], np.cos(h) * q[:, 1] - np.sin(h) * q[:, 0]], 1)   # noqa: E731
        ten = np.hypot(*(rot(dv, hv[:-n]) - rot(dt, ht[:-n])).T)
        print(f'  {name:7s} touching: {out[0]} | free: {out[1]} | after 10 s: median {100 * np.median(ten):5.1f} cm, 99 % {100 * np.percentile(ten, 99):6.1f}')
