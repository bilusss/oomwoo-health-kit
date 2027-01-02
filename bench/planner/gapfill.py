#!/usr/bin/env python3
"""
What the gap-fill passes leave behind, and what other rules for their targets would give (no ROS, model of plan_bench.py).

    uv run --no-project --with numpy python bench/planner/gapfill.py PLANNER.py [noise]

Rules:
  stock      every uncovered cell on a 0.3 m grid is a target; on the way a target is skipped if more than 60 % of the
             square around it is clean (the planner's _covered_at)
  own cell   the same targets, skipped only if the cell itself is clean by then
  gain N     targets that would clean at least N cells each, the best first, skipped if it is fewer by then
"""
import glob
import math
import os
import re
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import plan_bench as pb  # noqa: E402

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..')


class Fill(pb.Run):
    """The run of plan_bench with a choice of rules for the gap-fill passes."""

    def __init__(self, rule, *a):
        super().__init__(*a)
        self.rule = rule

    def gain(self, cell):
        y, x = cell
        r = self.rad
        unc = self.reach_p & ~self.cov
        h, w = unc.shape
        y0, y1, x0, x1 = max(0, y - r), min(h, y + r + 1), max(0, x - r), min(w, x + r + 1)
        return int((unc[y0:y1, x0:x1] & self.disk[y0 - y + r:y1 - y + r, x0 - x + r:x1 - x + r]).sum())

    def targets(self):
        if self.rule in ('stock', 'own cell'):
            return self.gapfill_waypoints()
        least = int(self.rule.split()[1])
        unc = (self.reach_p & ~self.cov).astype(np.int32)
        r, out = self.rad, []
        k = self.disk.astype(np.int32)
        pad = np.pad(unc, r)
        # cells of uncovered floor inside the disk around every reachable cell
        g = sum(pad[r + dy:r + dy + unc.shape[0], r + dx:r + dx + unc.shape[1]] for dy in range(-r, r + 1) for dx in range(-r, r + 1)
                if k[dy + r, dx + r]) * self.reach_p
        while len(out) < 60 and g.max() >= least:
            y, x = np.unravel_index(int(g.argmax()), g.shape)
            out.append((y, x))
            # take the cells that this target cleans out of everybody's count
            ys, xs = np.nonzero(pad[y:y + 2 * r + 1, x:x + 2 * r + 1] * k)
            for cy, cx in zip(ys + y - r, xs + x - r):
                pad[cy + r, cx + r] = 0
                y0, x0 = max(cy - r, 0), max(cx - r, 0)
                y1, x1 = min(cy + r + 1, unc.shape[0]), min(cx + r + 1, unc.shape[1])
                g[y0:y1, x0:x1] -= k[y0 - cy + r:y1 - cy + r, x0 - cx + r:x1 - cx + r] * self.reach_p[y0:y1, x0:x1]
        cur, order = self.cell(self.pos), []
        while out:
            j = min(range(len(out)), key=lambda i: math.dist(out[i], cur))
            cur = out.pop(j)
            order.append(cur)
        return [(self.ox + (x + 0.5) * self.res, self.oy + (y + 0.5) * self.res) for y, x in order]

    def fill(self, wps):
        for wp in wps:
            c = self.cell(wp)
            skip = (self.covered_at(wp) if self.rule == 'stock' else bool(self.cov[c]) if self.rule == 'own cell'
                    else self.gain(c) < int(self.rule.split()[1]))
            if not skip:
                self.goto(wp)


def worlds(maps):
    for n, (y, sx, sy, rr) in pb.WORLDS.items():
        yield n, os.path.join(maps, y), sx, sy, rr
    for d in sorted(glob.glob(f'{ROOT}/worlds/sd/sd_????????/')):
        n = d.rstrip('/').rsplit('/', 1)[-1]
        a = open(d + 'spawn.args').read()
        yield n[3:], f'{d}{n}.yaml', float(re.search(r'x_pose:=(\S+)', a)[1]), float(re.search(r'y_pose:=(\S+)', a)[1]), 0.18


if __name__ == '__main__':
    mod = pb.load_planner(sys.argv[1])
    os.environ['OHK_NOISE'] = sys.argv[2] if len(sys.argv) > 2 else '0.03'
    rules = ('stock', 'own cell', 'gain 20', 'gain 12', 'gain 6')
    maps = os.path.join(os.path.dirname(sys.argv[1]), '../../oomwoo_sim_support/maps')
    print(f'{"":12s} {"sweep":>12s}' + ''.join(f'{r:>18s}' for r in rules))
    tot = {r: [] for r in rules}
    for n, y, sx, sy, rr in worlds(maps):
        grid, res, ox, oy = pb.load_map(y)
        wps, free, reach, _ = pb.stock_plan(mod, grid, res, ox, oy, (sx, sy), rr, row_lattice=False)
        row = None
        for rule in rules:
            run = Fill(rule, grid, res, ox, oy, (sx, sy), free, reach)
            run.execute(wps)
            if row is None:
                row = f'{n:12s} {run.ncov / run.total:.3f} {run.path:4.0f} m'
            p0 = run.path
            for _ in range(3):
                t = run.targets()
                if not t:
                    break
                run.fill(t)
            tot[rule].append((run.ncov / run.total, run.path - p0, run.path))
            row += f'   {run.ncov / run.total:.3f} {run.path - p0:+5.0f} m'
        print(row, flush=True)
    for r in rules:
        v = np.array(tot[r][2:])
        print(f'  flats, {r:9s} coverage {v[:, 0].mean():.3f}, {v[:, 1].mean():5.1f} m of gap filling in {v[:, 2].mean():.0f} m')
