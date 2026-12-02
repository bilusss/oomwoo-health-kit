#!/usr/bin/env python3
"""M22: several planners' living_room plans side by side; legs over 1 m (transits) in orange.

    uv run --no-project --with numpy --with matplotlib python bench/planner/legs_draw.py OUT.png NAME=PLANNER.py[:lattice] ...
"""
import os
import sys

import matplotlib
import numpy as np

import plan_bench as pb

matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402


def main():
    out, specs = sys.argv[1], sys.argv[2:]
    ymap, sx, sy, rr = pb.WORLDS['living_room']
    g, res, ox, oy = pb.load_map(os.path.join(pb.TOOLS, 'src/oomwoo_sim_support/maps', ymap))
    ext = [ox, ox + g.shape[1] * res, oy, oy + g.shape[0] * res]
    fig, axs = plt.subplots(1, len(specs), figsize=(7 * len(specs), 7.2))
    for ax, spec in zip(np.atleast_1d(axs), specs):
        name, path = spec.split('=', 1)
        lat = not path.endswith(':nolattice')
        path = path.split(':')[0]
        m = pb.load_planner(path)
        w, f, r, _ = pb.stock_plan(m, g, res, ox, oy, (sx, sy), rr, row_lattice=lat)
        img = np.where(g == 100, 0.0, np.where(g == 0, 1.0, 0.55))
        img = np.where((g == 0) & ~f, 0.85, img)
        ax.imshow(img, origin='lower', extent=ext, cmap='gray', vmin=0, vmax=1)
        p = np.array(w)
        ax.plot(p[:, 0], p[:, 1], '-', lw=0.9, color='tab:blue')
        ax.plot(p[:, 0], p[:, 1], '.', ms=2.5, color='tab:red')
        legs = 0.0
        for i, (a, b) in enumerate(zip(w, w[1:])):
            d = float(np.hypot(b[0] - a[0], b[1] - a[1]))
            if d > 1.0:
                legs += d
                ax.plot([a[0], b[0]], [a[1], b[1]], '-', lw=2, color='tab:orange')
                ax.annotate(str(i + 1), ((a[0] + b[0]) / 2, (a[1] + b[1]) / 2), fontsize=7, color='tab:orange')
        ax.set_title(f'{name}: {len(w)} wps, {pb.plan_len(w):.0f} m, legs>1m {legs:.0f} m')
    plt.tight_layout()
    plt.savefig(out, dpi=80)
    print(out)


if __name__ == '__main__':
    main()
