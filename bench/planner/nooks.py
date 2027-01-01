#!/usr/bin/env python3
"""From how much of the free floor the coverage planner would plan only a nook, before and after plan-from-a-nook.

  uv run --no-project --with numpy python bench/planner/nooks.py COVERAGE_PLANNER_NODE.PY MAP.yaml [MAP.yaml ...]

A robot on a cell of the free floor sweeps the part of the grown-free floor nearest to it. Counted are the cells from which
that part is less than a tenth of the largest part of the same open floor. The planner file has to have _floor_to_clean.
"""
import pathlib
import sys

import numpy as np

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
from plan_bench import load_map, load_planner                                                        # noqa: E402

planner = load_planner(sys.argv[1])
total = []
print(f'{"map":22s} {"free m2":>8s} {"parts":>6s} {"before":>8s} {"after":>7s}')
for path in sys.argv[2:]:
    m = load_map(path)
    grid, res = m[0], m[1]
    free = planner._free_mask(grid, max(1, round(0.18 / res)))
    label, sizes, left = np.zeros(grid.shape, int), [0], free.copy()
    while left.any():
        part = planner._flood_fill(left, tuple(int(v) for v in np.argwhere(left)[0]))
        label[part] = len(sizes)
        sizes.append(int(part.sum()))
        left &= ~part
    big = int(np.argmax(sizes))
    home = planner._flood_fill(grid == 0, tuple(int(v) for v in np.argwhere(label == big)[0]))
    chosen, bad = {}, [0, 0]
    cells = np.argwhere(home)
    for r, c in cells:
        seed = planner._nearest_true(free, int(c), int(r))
        k = label[seed] if seed else 0
        if k not in chosen:
            part, _ = planner._floor_to_clean(free, grid == 0, int(c), int(r))
            chosen[k] = 0 if part is None else int(part.sum())
        bad[0] += 10 * sizes[k] < sizes[big]
        bad[1] += 10 * chosen[k] < sizes[big]
    total.append(bad + [len(cells)])
    print(f'{pathlib.Path(path).stem:22s} {len(cells) * res * res:8.1f} {len(sizes) - 1:6d} '
          f'{100 * bad[0] / len(cells):7.1f}% {100 * bad[1] / len(cells):6.1f}%')
