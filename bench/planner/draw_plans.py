#!/usr/bin/env python3
"""M20: draw the planner's plan with and without the pass lattice, and its cells, on a regression map.

    uv run --no-project --with numpy --with matplotlib python bench/planner/draw_plans.py PLANNER.py OUT.png [world]
"""
import os
import sys

import matplotlib
import numpy as np

import plan_bench as pb

matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402


def main():
    planner, out = sys.argv[1], sys.argv[2]
    world = sys.argv[3] if len(sys.argv) > 3 else 'living_room'
    ymap, sx, sy, rr = pb.WORLDS[world]
    grid, res, ox, oy = pb.load_map(os.path.join(pb.TOOLS, 'src/oomwoo_sim_support/maps', ymap))
    mod = pb.load_planner(planner)
    plans = {}
    for lat in (False, True):
        wps, free, reach, logs = pb.stock_plan(mod, grid, res, ox, oy, (sx, sy), rr, row_lattice=lat)
        plans[lat] = (wps, logs[0] if logs else '')
    step = int(round(2 * pb.CLEAN_R / res))
    cells = [c for c in mod._decompose_cells(reach) if max(len(c), max(b - a + 1 for _, a, b in c)) > step]
    ext = [ox, ox + grid.shape[1] * res, oy, oy + grid.shape[0] * res]
    fig, axs = plt.subplots(1, 3, figsize=(21, 7.4))
    titles = [f'per-cell passes (jazzy): {len(plans[False][0])} waypoints, {pb.plan_len(plans[False][0]):.0f} m',
              f'pass lattice: {len(plans[True][0])} waypoints, {pb.plan_len(plans[True][0]):.0f} m',
              f'{len(cells)} cells (light grey: free floor the robot centre may not enter)']
    for k, ax in enumerate(axs):
        img = np.where(grid == 100, 0.0, np.where(grid == 0, 1.0, 0.55))
        img = np.where((grid == 0) & ~free, 0.85, img)
        ax.imshow(img, origin='lower', extent=ext, cmap='gray', vmin=0, vmax=1)
        if k < 2:
            p = np.array(plans[bool(k)][0])
            ax.plot(p[:, 0], p[:, 1], '-', lw=0.9, color='tab:blue')
            ax.plot(p[:, 0], p[:, 1], '.', ms=2.5, color='tab:red')
            ax.plot(sx, sy, 'o', color='tab:green', ms=7)
        else:
            lab = np.zeros(grid.shape)
            for i, c in enumerate(cells):
                for r, a, b in c:
                    lab[r, a:b + 1] = i + 1
            ax.imshow(np.ma.masked_where(lab == 0, lab), origin='lower', extent=ext, cmap='tab20', alpha=0.75)
        ax.set_title(titles[k], fontsize=11)
        ax.set_xlabel('x (m)')
    plt.tight_layout()
    plt.savefig(out, dpi=90)


if __name__ == '__main__':
    main()
