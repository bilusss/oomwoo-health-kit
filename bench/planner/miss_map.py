#!/usr/bin/env python3
"""M20: where runs leave the floor uncovered. Replays each run's ground-truth path through the meter model
(bench/planner/plan_bench.py) and maps, per arm, the share of runs that left each cleanable cell uncovered.

    uv run --no-project --with numpy --with matplotlib python bench/planner/miss_map.py OUT.png ARM_A_GLOB ARM_B_GLOB
"""
import glob
import json
import os
import sys

import matplotlib
import numpy as np

import plan_bench as pb

matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402


def replay(trace, run):
    plan = None
    for line in open(trace):
        r = json.loads(line)
        if r[0] == 'plan' and plan is None:
            plan = r[3]
        if r[0] == 'gt':
            run.stamp((r[3], r[4]))
    return plan


def main():
    out, globs = sys.argv[1], sys.argv[2:]
    ymap, sx, sy, rr = pb.WORLDS['living_room']
    grid, res, ox, oy = pb.load_map(os.path.join(pb.TOOLS, 'src/oomwoo_sim_support/maps', ymap))
    free = pb.planner_free(grid, res, rr)
    ext = [ox, ox + grid.shape[1] * res, oy, oy + grid.shape[0] * res]
    fig, axs = plt.subplots(1, len(globs) + 1, figsize=(7 * (len(globs) + 1), 7.2))
    miss = []
    for k, g in enumerate(globs):
        runs = sorted(glob.glob(g))
        acc = None
        covs = []
        plan = None
        for d in runs:
            run = pb.Run(grid, res, ox, oy, (sx, sy), free, free)
            plan = replay(os.path.join(d, 'trace.jsonl'), run) or plan
            m = run.meter & ~run.cov
            acc = m.astype(float) if acc is None else acc + m
            covs.append(run.ncov / run.total)
        acc /= len(runs)
        miss.append(acc)
        ax = axs[k]
        img = np.where(grid == 100, 0.0, np.where(grid == 0, 1.0, 0.55))
        ax.imshow(img, origin='lower', extent=ext, cmap='gray', vmin=0, vmax=1)
        ax.imshow(np.ma.masked_where(acc == 0, acc), origin='lower', extent=ext, cmap='Reds', vmin=0, vmax=1,
                  alpha=0.9)
        if plan:
            p = np.array(plan)
            ax.plot(p[:, 0], p[:, 1], '-', lw=0.5, color='tab:blue', alpha=0.6)
        ax.set_title(f'{g.split("/")[-3]}/{g.split("/")[-2]}: {len(runs)} runs, replayed coverage '
                     f'{np.median(covs):.3f} median\nred = share of runs leaving the cell uncovered', fontsize=10)
        print(g, 'runs', len(runs), 'replayed coverage', [round(c, 3) for c in covs],
              'mean uncovered cells', round(float(acc.sum()), 1))
    d = miss[0] - miss[1]
    ax = axs[-1]
    img = np.where(grid == 100, 0.0, np.where(grid == 0, 1.0, 0.55))
    ax.imshow(img, origin='lower', extent=ext, cmap='gray', vmin=0, vmax=1)
    ax.imshow(np.ma.masked_where(np.abs(d) < 0.25, d), origin='lower', extent=ext, cmap='bwr', vmin=-1, vmax=1)
    ax.set_title('first minus second (red: missed more often by the first)', fontsize=10)
    plt.tight_layout()
    plt.savefig(out, dpi=80)


if __name__ == '__main__':
    main()
