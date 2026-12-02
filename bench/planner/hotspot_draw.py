#!/usr/bin/env python3
"""M22: zoom on one floor box, both plans with waypoint numbers, plus a sim run's ground-truth path and bumps.

    uv run --no-project --with numpy --with matplotlib python bench/planner/hotspot_draw.py \
        PLANNER_A.py PLANNER_B.py OUT.png X0 X1 Y0 Y1 [TRACE_A T0 T1] [TRACE_B T0 T1]
Planner A is drawn with row_lattice=False, B with row_lattice=True (planners without the parameter ignore it).
"""
import json
import os
import sys

import matplotlib
import numpy as np

import plan_bench as pb

matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402


def trace(path, t0, t1):
    xy, bumps = [], []
    gt = None
    for line in open(path):
        r = json.loads(line)
        if r[0] == 'gt':
            gt = (r[3], r[4])
            if t0 <= r[2] <= t1:
                xy.append(gt)
        elif r[0] == 'bump' and t0 <= r[2] <= t1 and gt:
            bumps.append((gt[0], gt[1], r[3], ','.join(sorted(set(n.split('::')[0] for n in r[4])))))
    return np.array(xy), bumps


def main():
    pa, pb_, out = sys.argv[1:4]
    x0, x1, y0, y1 = map(float, sys.argv[4:8])
    rest = sys.argv[8:]
    traces = [(rest[i], float(rest[i + 1]), float(rest[i + 2])) for i in range(0, len(rest), 3)]
    ymap, sx, sy, rr = pb.WORLDS['living_room']
    grid, res, ox, oy = pb.load_map(os.path.join(pb.TOOLS, 'src/oomwoo_sim_support/maps', ymap))
    ext = [ox, ox + grid.shape[1] * res, oy, oy + grid.shape[0] * res]
    fig, axs = plt.subplots(1, 2, figsize=(16, 8))
    for k, (path, lat) in enumerate(((pa, False), (pb_, True))):
        mod = pb.load_planner(path)
        wps, free, reach, logs = pb.stock_plan(mod, grid, res, ox, oy, (sx, sy), rr, row_lattice=lat)
        ax = axs[k]
        img = np.where(grid == 100, 0.0, np.where(grid == 0, 1.0, 0.55))
        img = np.where((grid == 0) & ~free, 0.85, img)
        ax.imshow(img, origin='lower', extent=ext, cmap='gray', vmin=0, vmax=1)
        p = np.array(wps)
        ax.plot(p[:, 0], p[:, 1], '-', lw=1.0, color='tab:blue', alpha=0.8)
        for i, (x, y) in enumerate(wps):
            if x0 <= x <= x1 and y0 <= y <= y1:
                ax.plot(x, y, '.', ms=5, color='tab:red')
                ax.annotate(str(i), (x, y), fontsize=7, color='tab:red', xytext=(2, 2), textcoords='offset points')
        if k < len(traces):
            xy, bumps = trace(*traces[k])
            if len(xy):
                ax.plot(xy[:, 0], xy[:, 1], '-', lw=0.8, color='tab:green', alpha=0.9)
            for bx, by, side, objs in bumps:
                ax.plot(bx, by, 'x', ms=4, color='tab:orange' if side == 'L' else 'tab:purple')
            names = sorted(set(b[3] for b in bumps))
            ax.set_xlabel('bumps (x orange L, purple R): ' + '; '.join(names)[:120], fontsize=8)
        ax.set_xlim(x0, x1)
        ax.set_ylim(y0, y1)
        ax.set_title(f'{os.path.basename(path)} row_lattice={lat}: {len(wps)} wps, {pb.plan_len(wps):.0f} m',
                     fontsize=10)
        ax.grid(True, lw=0.3)
    plt.tight_layout()
    plt.savefig(out, dpi=100)
    print(out)


if __name__ == '__main__':
    main()
