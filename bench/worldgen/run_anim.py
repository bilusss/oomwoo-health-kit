#!/usr/bin/env python3
"""Animate a sim run over its apartment plan: the robot (ground truth), its path and the floor it has cleaned.

    uv run --no-project --with pandas --with pyarrow --with shapely --with numpy --with scipy --with matplotlib \
        --with pillow python -I bench/worldgen/run_anim.py CANDIDATES.parquet APARTMENT_ID TRACE.jsonl OUT.gif \
        [--day2] [--seed 1] [--step 8] [--title TEXT] [--dock DOCK.jsonl X Y YAW_DEG]
The plan is rebuilt with bench/worldgen/sd2gz.py (same seed, so the same furniture as the world the run used). The
trace is bench/fullstack/wedge_trace.py output ('gt' rows: wall time, sim time, x, y, yaw; 'bump' rows). One frame
per STEP seconds of sim time from the coverage plan on; bumper contacts flash red. --dock takes the log of
tools/dock_probe.py and the mouth of the dock (worlds/sd/*/dock.args): it draws the dock, the battery and the robot's state.
"""
import argparse
import hashlib
import json
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(1, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'fullstack'))
import sd2gz as S  # noqa: E402
from simtime import UNIX, clock  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('candidates')
    ap.add_argument('apartment')
    ap.add_argument('trace')
    ap.add_argument('out')
    ap.add_argument('--day2', action='store_true')
    ap.add_argument('--seed', type=int, default=1)
    ap.add_argument('--step', type=float, default=8.0)
    ap.add_argument('--title', default='')
    ap.add_argument('--dock', nargs=4, metavar=('LOG', 'X', 'Y', 'YAW'))
    a = ap.parse_args()
    import pandas as pd
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation, PillowWriter
    df = pd.read_parquet(a.candidates)
    ids = [i for i in df.apartment_id.unique() if i.startswith(a.apartment)]
    apt = S.Apartment(S.load(df, ids[0]), ids[0], a.seed)
    apt.build()
    apt.sdf('x')          # names the models as in the world file
    if a.day2:
        apt.day2(int(hashlib.sha256(f'{ids[0]}:day2'.encode()).hexdigest()[:8], 16))
    rows = [json.loads(line) for line in open(a.trace)]
    plan = next(r for r in rows if r[0] == 'log' and r[3].endswith('coverage_planner') and 'coverage plan:' in r[5])
    t0 = plan[2]
    gt = np.array([[r[2], r[3], r[4], r[5]] for r in rows if r[0] == 'gt' and r[2] >= t0 - 1])
    bumps = np.array([r[2] for r in rows if r[0] == 'bump' and r[2] >= t0]) if any(r[0] == 'bump' for r in rows) \
        else np.zeros(0)
    t_end, log = gt[-1, 0], []
    if a.dock:
        log = [r for r in map(json.loads, open(a.dock[0])) if r.get('battery') is not None and r.get('pose')]
        # the log counts from its own start: shift it to where its poses are those of the trace
        full = np.array([[r[2], r[3], r[4]] for r in rows if r[0] == 'gt'])
        at = np.array([[r['t'], *r['pose'][:2]] for r in log])
        miss = {o: np.median(np.hypot(*(np.interp(at[:, 0] + o, full[:, 0], full[:, c]) - at[:, c] for c in (1, 2))))
                for o in np.arange(0, 60, 0.25)}
        late = min(miss, key=miss.get)
        for r in log:
            r['t'] += late
        t_end = min(t_end, log[-1]['t'] + 2)
        cov_log = os.path.join(os.path.dirname(a.trace), 'cov.log')
        sim, floor = clock(cov_log), []
        for ln in open(cov_log, errors='replace'):
            if 'COVERAGE_REPORT coverage=' in ln:
                floor.append((float(sim(float(UNIX.search(ln)[1]))), float(ln.split('coverage=')[1].split()[0])))
    fig, ax = plt.subplots(figsize=(8, 8 * (apt.floor.bounds[3] - apt.floor.bounds[1] + 1) /
                                    (apt.floor.bounds[2] - apt.floor.bounds[0] + 1)))

    def fill(g, **kw):
        for p in getattr(g, 'geoms', [g]):
            if not p.is_empty and p.geom_type == 'Polygon':
                x, y = p.exterior.xy
                ax.fill(x, y, **kw)
    fill(apt.floor, fc='#f4ede2', ec='none', zorder=0)
    for x0, y0, x1, y1 in apt.wall_rects:
        ax.fill([x0, x1, x1, x0], [y0, y0, y1, y1], fc='#3d3d3d', ec='none', zorder=1)
    parts = sorted([p for it in apt.items for p in it.parts], key=lambda p: p.z1)
    for p in parts:
        r, g, b = S.MAT[p.mat]
        fill(p.footprint(), fc=(r, g, b), ec='#3a3a3a', lw=0.3, zorder=4, alpha=0.9)
    if a.dock:
        x, y, yaw = float(a.dock[1]), float(a.dock[2]), math.radians(float(a.dock[3]))
        for u0, u1, v0, v1 in ((0.0, 0.34, -0.23, -0.20), (0.0, 0.34, 0.20, 0.23), (0.24, 0.34, -0.23, 0.23)):
            c, n = math.cos(yaw), math.sin(yaw)
            box = [(x + c * u - n * v, y + n * u + c * v) for u, v in ((u0, v0), (u1, v0), (u1, v1), (u0, v1))]
            ax.fill(*zip(*box), fc='#2e7d32', ec='none', zorder=5)
    # cleaned floor, on the map grid
    res = S.MAP_RES
    H, W = apt.map_img.shape
    cleaned = np.zeros((H, W), bool)
    yy, xx = np.mgrid[-4:5, -4:5]
    disk = yy ** 2 + xx ** 2 <= 16
    ext = (apt.ox, apt.ox + W * res, apt.oy, apt.oy + H * res)
    overlay = np.zeros((H, W, 4))
    im = ax.imshow(overlay, origin='lower', extent=ext, zorder=3, interpolation='nearest')
    path, = ax.plot([], [], color='#1f6fd1', lw=0.8, alpha=0.7, zorder=5)
    robot = plt.Circle((0, 0), S.ROBOT_R, fc='#1f6fd1', ec='white', lw=1.0, zorder=6)
    ax.add_patch(robot)
    head, = ax.plot([], [], color='white', lw=1.5, zorder=7)
    fig.subplots_adjust(0.0, 0.0, 1.0, 0.92)
    txt = fig.text(0.05, 0.955, '', va='center', fontsize=15)
    ax.set_xlim(apt.floor.bounds[0] - 0.4, apt.floor.bounds[2] + 0.4)
    ax.set_ylim(apt.floor.bounds[1] - 0.4, apt.floor.bounds[3] + 0.4)
    ax.set_aspect('equal')
    ax.axis('off')
    if a.title:
        ax.set_title(a.title, fontsize=10)
    times = np.arange(t0, t_end + a.step, a.step)
    state = dict(i=0)

    def frame(t):
        i = state['i']
        while i < len(gt) and gt[i, 0] <= t:
            x, y = gt[i, 1], gt[i, 2]
            cx, cy = int((x - apt.ox) / res), int((y - apt.oy) / res)
            if 4 <= cx < W - 4 and 4 <= cy < H - 4:
                cleaned[cy - 4:cy + 5, cx - 4:cx + 5] |= disk
            i += 1
        state['i'] = i
        j = max(0, i - 1)
        x, y, yaw = gt[j, 1], gt[j, 2], gt[j, 3]
        ov = np.zeros((H, W, 4))
        ov[cleaned & (apt.map_img == 254)] = (0.25, 0.65, 0.95, 0.35)
        im.set_data(ov)
        path.set_data(gt[:i, 1], gt[:i, 2])
        robot.center = (x, y)
        hit = bumps.size and np.any((bumps > t - a.step) & (bumps <= t))
        robot.set_facecolor('#d62728' if hit else '#1f6fd1')
        head.set_data([x, x + S.ROBOT_R * math.cos(yaw)], [y, y + S.ROBOT_R * math.sin(yaw)])
        txt.set_text(f'{int(t - t0) // 60}:{int(t - t0) % 60:02d} min')
        now = [r for r in log if r['t'] <= t]
        if now:
            level = np.interp(t, *zip(*((r['t'], r['battery']) for r in log)))
            doing = next((r['state'] for r in reversed(now) if r.get('state')), '')
            txt.set_text(f'{txt.get_text()}, {doing}     battery {level:.0%}     floor {np.interp(t, *zip(*floor)):.0%}')
        return im, path, robot, head, txt
    anim = FuncAnimation(fig, frame, frames=times, blit=False)
    anim.save(a.out, writer=PillowWriter(fps=12), dpi=80)
    print(a.out, len(times), 'frames')


if __name__ == '__main__':
    main()
