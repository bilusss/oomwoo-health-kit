#!/usr/bin/env python3
"""Draw the LiDAR cross-section of oomwoo_gazebo's vacuum_dock into a saved map.

  python3 draw_dock_map.py IN.yaml OUT.yaml X Y YAW_DEG     (pose of model://vacuum_dock in the world)
"""
import math
import pathlib
import re
import sys

src, dst = pathlib.Path(sys.argv[1]), pathlib.Path(sys.argv[2])
px, py, yaw = float(sys.argv[3]), float(sys.argv[4]), math.radians(float(sys.argv[5]))
text = src.read_text()
res = float(re.search(r'resolution:\s*([\d.]+)', text)[1])
ox, oy = (float(v) for v in re.search(r'origin:\s*\[([-\d.]+),\s*([-\d.]+)', text).groups())
name = re.search(r'image:\s*(\S+)', text)[1]
raw = (src.parent / name).read_bytes()
head = re.match(rb'P5\s+(?:#.*\n)*\s*(\d+)\s+(\d+)\s+(\d+)\s', raw)
w, h, px_ = int(head[1]), int(head[2]), bytearray(raw[head.end():])
# side plates and back spacer below 0.17 m, model frame (the bay opens towards -y)
boxes = [(-0.230, -0.200, -0.340, 0.0), (0.200, 0.230, -0.340, 0.0), (-0.215, 0.215, -0.100, 0.0)]
n = 0
for r in range(h):
    for c in range(w):
        # a cell counts when a 3 x 3 grid of points in it, edges left out, touches a box
        for i in (-0.4, 0.0, 0.4):
            for j in (-0.4, 0.0, 0.4):
                dx = ox + (c + 0.5 + i) * res - px
                dy = oy + (h - 1 - r + 0.5 + j) * res - py
                mx, my = math.cos(yaw) * dx + math.sin(yaw) * dy, math.cos(yaw) * dy - math.sin(yaw) * dx
                if any(a <= mx <= b and p <= my <= q for a, b, p, q in boxes) and px_[r * w + c]:
                    px_[r * w + c] = 0
                    n += 1
(dst.with_suffix('.pgm')).write_bytes(raw[:head.end()] + bytes(px_))
dst.write_text(text.replace(name, dst.with_suffix('.pgm').name))
print(n, 'cells drawn into', dst)
for r in range(h):
    y = oy + (h - 1 - r + 0.5) * res
    if abs(y - py) < 0.45:
        print('%7.3f ' % y + ''.join('#' if px_[r * w + c] == 0 else '.' if px_[r * w + c] > 200 else '?' for c in range(w)
                                     if abs(ox + (c + 0.5) * res - px) < 0.75))
