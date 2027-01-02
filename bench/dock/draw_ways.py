#!/usr/bin/env python3
"""The ways to the dock in one flat with two inflation settings, side by side (the ways of home_paths.py):

  uv run --no-project --with numpy --with scipy --with pillow python bench/dock/draw_ways.py 4a785828 docs/m33/ways.png
"""
import glob
import os
import sys

import numpy as np
from PIL import Image, ImageDraw, ImageFont

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from home_paths import BODY, ROOT, SETTINGS, flat, prices, ways  # noqa: E402

WAY, NARROW, WALL, FLOOR, INK, SOFT = '#257de0', '#f47230', '#8a8a8a', '#ffffff', '#191919', '#666666'
S, N = 7, 60            # pixels a cell, ways a picture


def font(size, bold=False):
    return ImageFont.truetype(f'/usr/share/fonts/truetype/dejavu/DejaVuSans{"-Bold" if bold else ""}.ttf', size)


def panel(path, setting, title, box):
    occ, res, _, _, d, goal = flat(path)
    dist0, _ = ways(prices(occ, d, *SETTINGS['now']), goal)
    starts = np.random.default_rng(3).choice(np.flatnonzero((d.ravel() >= BODY) & np.isfinite(dist0)), N, replace=False)
    _, prev = ways(prices(occ, d, *SETTINGS[setting]), goal)
    r0, r1, c0, c1 = box
    im = Image.new('RGB', ((c1 - c0) * S, (r1 - r0) * S), FLOOR)
    g = ImageDraw.Draw(im)

    def xy(p):
        return ((p % d.shape[1] - c0 + 0.5) * S, (r1 - 1 - p // d.shape[1] + 0.5) * S)
    for r, c in zip(*np.nonzero(occ[r0:r1, c0:c1])):
        y = (r1 - r0 - 1 - r) * S
        g.rectangle((c * S, y, c * S + S - 1, y + S - 1), fill=WALL)
    narrow = 0
    tight = []
    for s in starts:
        p, hit = s, False
        while p != goal and p >= 0:
            q = prev[p]
            here = d.flat[p] < BODY - 1e-6
            hit |= here
            (tight.append((xy(p), xy(q))) if here else g.line((xy(p), xy(q)), fill=WAY, width=3))
            p = q
        narrow += hit
    for a, b in tight:
        g.line((a, b), fill=NARROW, width=7)
    for s in starts:
        x, y = xy(s)
        g.ellipse((x - 5, y - 5, x + 5, y + 5), fill=WAY, outline=FLOOR, width=1)
    x, y = xy(goal)
    g.ellipse((x - 11, y - 11, x + 11, y + 11), fill=INK, outline=FLOOR, width=2)
    out = Image.new('RGB', (im.width, im.height + 74), FLOOR)
    out.paste(im, (0, 74))
    g = ImageDraw.Draw(out)
    g.text((0, 0), title, font=font(25, True), fill=INK)
    g.text((0, 36), f'on {narrow} of {N} ways to the dock the robot would touch something', font=font(19), fill=SOFT)
    return out


name, target = sys.argv[1:3]
path = glob.glob(f'{ROOT}/worlds/sd/sd_{name}/sd_*_dock.yaml')[0]
occ = flat(path)[0]
rr, cc = np.nonzero(occ)
box = (max(rr.min() - 1, 0), rr.max() + 2, max(cc.min() - 1, 0), cc.max() + 2)
a, b = panel(path, 'now', 'Now', box), panel(path, 'soft 0.25/3', 'With a price on tight places', box)
im = Image.new('RGB', (a.width + b.width + 90, a.height + 110), FLOOR)
im.paste(a, (30, 24))
im.paste(b, (60 + a.width, 24))
g = ImageDraw.Draw(im)
y, x = im.height - 48, 30
robot = 0.349 / 0.05 * S / 2
g.ellipse((x, y - robot + 8, x + 2 * robot, y + robot + 8), outline=INK, width=3)
x += 2 * robot + 12
for kind, text in (('', 'the robot'), (WAY, 'way to the dock'), (NARROW, 'the robot would touch something here'), (INK, 'in front of the dock')):
    if kind == INK:
        g.ellipse((x, y - 3, x + 22, y + 19), fill=INK)
    elif kind:
        g.line((x, y + 8, x + 34, y + 8), fill=kind, width=3 if kind == WAY else 7)
    x += 0 if not kind else 32 if kind == INK else 44
    g.text((x, y - 4), text, font=font(19), fill=SOFT)
    x += g.textlength(text, font=font(19)) + 40
im.save(target, optimize=True)
print(target, im.size, os.path.getsize(target) // 1024, 'kB')
