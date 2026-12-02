"""M23 prep: how far the bump_map contact estimates lie from the static map's occupied cells (living_room).

Run from the kit root: uv run --no-project --with numpy python bench/fullstack/contact_map_distance.py SUB LABEL INST
For every registered bump (bump_map's rule: one per 0.8 s while pressed) it rebuilds bump_map's estimate (0.18 m from the
ground-truth pose along the heading, +-45 deg for a single side) and measures the distance from it to the nearest occupied
cell of the living_room map. Split by object and by repeat (a spot touched > 5 s earlier within 0.25 m).
"""
import collections
import glob
import json
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'planner'))
import plan_bench as pb  # noqa: E402


def main():
    sub, label, inst = sys.argv[1:4]
    grid, res, ox, oy = pb.load_map(os.path.join(pb.TOOLS, 'src/oomwoo_sim_support/maps/living_room.yaml'))
    occ = np.argwhere(grid == 100)                       # (row, col)
    occ_xy = np.stack([ox + (occ[:, 1] + 0.5) * res, oy + (occ[:, 0] + 0.5) * res], axis=1)
    by_obj = collections.defaultdict(list)
    rep_d, first_d = [], []
    for f in sorted(glob.glob(f'results/fullstack/{sub}/{inst}/{label}/run*/trace.jsonl')):
        gt, last_t, pts = None, -9.0, []
        pend = {}
        for line in open(f):
            r = json.loads(line)
            if r[0] == 'gt':
                gt = (r[3], r[4], r[5])
            elif r[0] == 'bump' and gt:
                pend[r[3]] = (r[2], r[4])
                sides = {s for s, (t, _) in pend.items() if r[2] - t < 0.3}
                if r[2] - last_t < 0.8:
                    continue
                last_t = r[2]
                side = 'both' if sides == {'L', 'R'} else ('left' if 'L' in sides else 'right')
                phi = math.radians(45) * (1 if side == 'left' else -1 if side == 'right' else 0)
                cx, cy = gt[0] + 0.18 * math.cos(gt[2] + phi), gt[1] + 0.18 * math.sin(gt[2] + phi)
                d = float(np.min(np.hypot(occ_xy[:, 0] - cx, occ_xy[:, 1] - cy)))
                obj = ','.join(sorted(set(n.split('::')[0] for n in r[4])))
                by_obj[obj].append(d)
                repeat = any(r[2] - t > 5 and (cx - x) ** 2 + (cy - y) ** 2 < 0.0625 for t, x, y in pts)
                (rep_d if repeat else first_d).append(d)
                pts.append((r[2], cx, cy))
    q = lambda v: (f'n={len(v):4d} median {np.median(v):.3f}  <0.05 {np.mean(np.array(v) < 0.05):.0%}'
                   f'  <0.10 {np.mean(np.array(v) < 0.10):.0%}  <0.15 {np.mean(np.array(v) < 0.15):.0%}') if v else 'n=0'
    print(f'{sub}/{inst}/{label}: distance from the bump_map estimate to the nearest occupied map cell')
    print(f'  first touches   {q(first_d)}')
    print(f'  repeat touches  {q(rep_d)}')
    for obj, v in sorted(by_obj.items(), key=lambda kv: -len(kv[1]))[:12]:
        print(f'  {obj[:34]:34s} {q(v)}')


if __name__ == '__main__':
    main()
