#!/usr/bin/env python3
"""Put oomwoo_gazebo's big dock (model://vacuum_dock) into the furnished flats, in place of their small charging dock.

  python3 add_dock.py WORLDS_DIR [NAME...]      writes NAME_dock.world, NAME_dock.pgm/.yaml and dock.args into each flat

The new dock stands at the same wall, as near to the old place as it fits: 0.46 m wide, 0.34 m deep and 0.58 m high,
nothing solid in it, 1.0 m of floor as wide as the robot plus 10 cm on each side free in front of it. dock.args has the
pose of its mouth (yaw into the bay) and of a robot standing in it, for dock_cycle.launch.py.
"""
import math
import pathlib
import re
import subprocess
import sys

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
RES = 0.02
W, D = 0.46, 0.34               # the dock
FRONT, WIDE = 1.0, 0.56         # free floor in front of the mouth
SEAT = 0.0505                   # robot's centre, from the mouth into the bay


def numbers(text):
    return [float(v) for v in text.split()]


def parts(world):
    """Yield (x, y, z, yaw, half sizes, model) of every solid box and cylinder."""
    for model in re.finditer(r'<model name="([^"]+)">(.*?)</model>', world, re.S):
        body = model[2]
        own = re.search(r'^\s*<pose>([^<]+)</pose>', body.split('<link')[0], re.M)
        mx, my, mz, _, _, mw = numbers(own[1]) if own else [0.0] * 6
        for c in re.finditer(r'<collision[^>]*>(.*?)</collision>', body, re.S):
            pose = re.search(r'<pose>([^<]+)</pose>', c[1])
            x, y, z, roll, pitch, yaw = numbers(pose[1]) if pose else [0.0] * 6
            wx = mx + math.cos(mw) * x - math.sin(mw) * y
            wy = my + math.sin(mw) * x + math.cos(mw) * y
            box = re.search(r'<box><size>([^<]+)</size>', c[1])
            cyl = re.search(r'<cylinder>\s*<radius>([^<]+)</radius>\s*<length>([^<]+)</length>', c[1])
            if box:
                sx, sy, sz = numbers(box[1])
            elif cyl:
                sx = sy = 2 * float(cyl[1])
                sz = float(cyl[2])
                if abs(roll) > 0.5 or abs(pitch) > 0.5:         # lying: take its bounding box
                    sx, sy, sz = (sz, sy, sx) if abs(pitch) > 0.5 else (sx, sz, sy)
            else:
                continue
            yield wx, wy, mz + z, mw + yaw, (sx / 2, sy / 2, sz / 2), model[1]


def solid(world, lo, hi, skip, box):
    """Raster of everything solid between the heights lo and hi."""
    x0, y0, x1, y1 = box
    nx, ny = int((x1 - x0) / RES), int((y1 - y0) / RES)
    xs, ys = np.meshgrid(x0 + (np.arange(nx) + 0.5) * RES, y0 + (np.arange(ny) + 0.5) * RES)
    out = np.zeros((ny, nx), bool)
    for x, y, z, yaw, (a, b, c), model in parts(world):
        if model in skip or z + c < lo or z - c > hi:
            continue
        dx, dy = xs - x, ys - y
        out |= (np.abs(math.cos(yaw) * dx + math.sin(yaw) * dy) < a) & (np.abs(math.cos(yaw) * dy - math.sin(yaw) * dx) < b)
    return out


def free(raster, box, at, yaw, x0, x1, half):
    """True if the rectangle from x0 to x1 along yaw and half to each side of it is empty."""
    n, m = int((x1 - x0) / RES) + 1, int(2 * half / RES) + 1
    u, v = np.meshgrid(np.linspace(x0, x1, n), np.linspace(-half, half, m))
    c = ((at[0] + math.cos(yaw) * u - math.sin(yaw) * v - box[0]) / RES).astype(int)
    r = ((at[1] + math.sin(yaw) * u + math.cos(yaw) * v - box[1]) / RES).astype(int)
    ok = (c >= 0) & (r >= 0) & (c < raster.shape[1]) & (r < raster.shape[0])
    return ok.all() and not raster[r, c].any()


def place(world, name):
    old = re.search(r'<model name="dock_1">.*?<pose>([^<]+)</pose>.*?</model>\n?', world, re.S)
    x, y, _, _, _, yaw = numbers(old[1])
    out = yaw + math.pi / 2                                     # from the wall into the room
    back = (x - 0.06 * math.cos(out), y - 0.06 * math.sin(out))
    box = (x - 5, y - 5, x + 5, y + 5)
    tall = solid(world, 0.0, 0.58, ('ground_plane', 'dock_1'), box)
    low = solid(world, 0.0125, 0.10, ('ground_plane', 'dock_1'), box)
    for k in range(0, 161):                                     # along the wall, nearest first
        s = (k + 1) // 2 * 0.025 * (1 if k % 2 else -1)
        at = (back[0] - math.sin(out) * s, back[1] + math.cos(out) * s)
        wall = not free(tall, box, at, out, -0.06, -0.04, 0.01) and all(
            not free(tall, box, (at[0] - math.sin(out) * o, at[1] + math.cos(out) * o), out, -0.06, -0.04, 0.01)
            for o in (-W / 2, W / 2))
        if (wall and free(tall, box, at, out, 0.01, D + 0.02, W / 2 + 0.01)
                and free(low, box, at, out, D, D + FRONT, WIDE / 2)):
            return old, at, out, s
    raise RuntimeError(f'{name}: no room for the dock at its wall')


def main():
    root = pathlib.Path(sys.argv[1])
    for d in sorted(p for p in root.iterdir() if p.is_dir()):
        name = d.name
        if len(sys.argv) > 2 and name not in sys.argv[2:]:
            continue
        world = (d / f'{name}.world').read_text()
        try:
            old, at, out, s = place(world, name)
        except RuntimeError as e:
            print(e)
            continue
        yaw = out + math.pi / 2                                 # the model opens towards its -y
        include = (f'<include>\n      <uri>model://vacuum_dock</uri>\n      <name>vacuum_dock</name>\n'
                   f'      <pose>{at[0]:.4f} {at[1]:.4f} 0 0 0 {yaw:.5f}</pose>\n    </include>\n')
        (d / f'{name}_dock.world').write_text(world[:old.start()] + include + world[old.end():])
        mouth = (at[0] + D * math.cos(out), at[1] + D * math.sin(out))
        seat = (mouth[0] - SEAT * math.cos(out), mouth[1] - SEAT * math.sin(out))
        into = math.degrees(math.remainder(out + math.pi, 2 * math.pi))
        (d / 'dock.args').write_text(
            f'x_pose:={seat[0]:.3f} y_pose:={seat[1]:.3f} yaw:={math.remainder(out, 2 * math.pi):.4f} '
            f'dock_x:={mouth[0]:.3f} dock_y:={mouth[1]:.3f} dock_yaw_deg:={into:.2f}\n')
        subprocess.run([sys.executable, str(HERE.parent.parent / 'tools/draw_dock_map.py'), str(d / f'{name}.yaml'),
                        str(d / f'{name}_dock.yaml'), f'{at[0]:.4f}', f'{at[1]:.4f}', f'{math.degrees(yaw):.3f}'],
                       check=True, stdout=subprocess.DEVNULL)
        print(f'{name}: moved {s:+.2f} m along the wall, mouth at ({mouth[0]:.2f}, {mouth[1]:.2f}), {into:.0f} deg')


if __name__ == '__main__':
    main()
