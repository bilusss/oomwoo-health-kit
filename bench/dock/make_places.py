#!/usr/bin/env python3
"""Random places for tools/seek_probe.py, one line "x,y,yaw x,y,yaw ..." per flat: worlds/sd/<flat>/seek.places

  uv run --no-project --with numpy python bench/dock/make_places.py [PLACES PER FLAT]

Places the robot can get to from its dock, 5 cm clear of everything, at least 1.5 m from the mouth, 1 m from each other.
"""
import math
import sys

import numpy as np

from search_rig import BODY, FLATS, RES, ROOT, World

count = int(sys.argv[1]) if len(sys.argv) > 1 else 8
for flat in FLATS:
    world, rng = World(flat), np.random.default_rng(int(flat, 16) + 7)
    cells = np.argwhere(world.reachable())
    rng.shuffle(cells)
    places = []
    for row, col in cells:
        x, y = world.box[0] + (col + 0.5) * RES, world.box[1] + (row + 0.5) * RES
        r = int((BODY + 0.05) / RES) + 1
        near = np.argwhere(world.low[max(0, row - r):row + r + 1, max(0, col - r):col + r + 1])
        clear = np.hypot(near[:, 0] - min(r, row), near[:, 1] - min(r, col)).min(initial=99) * RES
        if (clear > BODY + 0.05 and math.dist((x, y), world.dock[:2]) > 1.5
                and all(math.dist((x, y), p[:2]) > 1.0 for p in places)):
            places.append((x, y, rng.uniform(-math.pi, math.pi)))
        if len(places) == count:
            break
    text = ' '.join(f'{x:.2f},{y:.2f},{yaw:.2f}' for x, y, yaw in places)
    (ROOT / f'worlds/sd/sd_{flat}/seek.places').write_text(text + '\n')
    print(flat, len(places), text)
