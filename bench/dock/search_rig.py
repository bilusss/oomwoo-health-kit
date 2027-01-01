#!/usr/bin/env python3
"""Find the dock from random places in the furnished flats, in a 2D simulation of oomwoo_dock.dock_search (no ROS).

  uv run --no-project --with numpy python bench/dock/search_rig.py SRC_OF_OOMWOO_DOCK [--flats d41feb2e ...] [--poses 10]
      [--draw FOLDER] [--drift 0.02]

The world is cut from the .world files at two heights, every 2 cm: what the LiDAR sees (8.8 cm) and what the body hits
(1 to 9.5 cm). Scans as in Gazebo: 5 per second, 360 beams, 1 cm of noise, 10 m. The beacon as in ir_beacon_sim, but
walls and furniture hide it. --drift adds an error to the odometry, as a share of the way and of the turns.
"""
import argparse
import importlib
import math
import multiprocessing
import pathlib
import re
import sys
import time

import numpy as np

ROOT = pathlib.Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'bench/worldgen'))
import add_dock                                                                                      # noqa: E402

RES = add_dock.RES
BODY, LIDAR_X, RX = 0.1745, 0.0745, -0.164
FLATS = '01e6ff14 43f2fe58 4622525a 4a785828 9a72d277 9f259b03 ac7ce973 c75a7f14 d41feb2e f9cb46b7'.split()


class World:
    def __init__(self, flat):
        d = ROOT / f'worlds/sd/sd_{flat}'
        text = (d / f'sd_{flat}.world').read_text()
        args = dict(a.split(':=') for a in (d / 'dock.args').read_text().split())
        self.dock = float(args['dock_x']), float(args['dock_y']), math.radians(float(args['dock_yaw_deg']))
        yaml = (d / f'sd_{flat}_dock.yaml').read_text()
        ox, oy = [float(v) for v in re.search(r'origin: \[([^\]]+)\]', yaml)[1].split(',')[:2]]
        w, h = [int(v) for v in (d / f'sd_{flat}_dock.pgm').read_bytes()[:40].split()[1:3]]
        self.box = ox, oy, ox + w * 0.05, oy + h * 0.05
        self.low = add_dock.solid(text, 0.0125, 0.095, ('ground_plane', 'dock_1'), self.box)
        self.scan_plane = add_dock.solid(text, 0.083, 0.093, ('ground_plane', 'dock_1'), self.box)
        ny, nx = self.low.shape
        xs, ys = np.meshgrid(ox + (np.arange(nx) + 0.5) * RES, oy + (np.arange(ny) + 0.5) * RES)
        c, s = math.cos(self.dock[2]), math.sin(self.dock[2])
        u, v = c * (xs - self.dock[0]) + s * (ys - self.dock[1]), c * (ys - self.dock[1]) - s * (xs - self.dock[0])
        plates = (u > 0) & (u < 0.34) & (np.abs(v) > 0.2) & (np.abs(v) < 0.23) | (u > 0.24) & (u < 0.34) & (np.abs(v) < 0.23)
        self.low |= plates
        self.scan_plane |= plates
        r = int(BODY / RES) + 1
        yy, xx = np.mgrid[-r:r + 1, -r:r + 1] * RES
        disc = np.argwhere(np.hypot(yy, xx) < BODY) - r
        self.blocked = np.zeros_like(self.low)                  # where the robot's centre can't be
        rows, cols = np.nonzero(self.low)
        for dr, dc in disc:
            ok = (rows + dr >= 0) & (rows + dr < ny) & (cols + dc >= 0) & (cols + dc < nx)
            self.blocked[rows[ok] + dr, cols[ok] + dc] = True

    def at(self, grid, x, y):
        r = ((np.asarray(y) - self.box[1]) / RES).astype(int)
        c = ((np.asarray(x) - self.box[0]) / RES).astype(int)
        inside = (r >= 0) & (c >= 0) & (r < grid.shape[0]) & (c < grid.shape[1])
        return np.where(inside, grid[np.clip(r, 0, grid.shape[0] - 1), np.clip(c, 0, grid.shape[1] - 1)], True)

    def scan(self, pose, angles, rng):
        x, y = pose[0] + LIDAR_X * math.cos(pose[2]), pose[1] + LIDAR_X * math.sin(pose[2])
        t = np.arange(0.1, 10.0, RES)
        a = angles + pose[2]
        hit = self.at(self.scan_plane, x + np.outer(np.cos(a), t), y + np.outer(np.sin(a), t))
        r = np.where(hit.any(axis=1), t[np.argmax(hit, axis=1)], np.inf)
        return r + rng.normal(0.0, 0.01, len(r))

    def bearing(self, pose, rng):
        """The beacon's, as both receivers see it: None outside of its light or behind something."""
        x, y = pose[0] + RX * math.cos(pose[2]), pose[1] + RX * math.sin(pose[2])
        bx, by = self.dock[0] + 0.235 * math.cos(self.dock[2]), self.dock[1] + 0.235 * math.sin(self.dock[2])
        d, to = math.hypot(x - bx, y - by), math.atan2(y - by, x - bx)
        if d > 3.0 or abs(math.remainder(to - self.dock[2] - math.pi, 2 * math.pi)) > math.radians(40):
            return None
        b = math.remainder(to + math.pi - pose[2], 2 * math.pi)
        if abs(math.remainder(b - math.pi, 2 * math.pi)) > math.radians(25):
            return None
        t = np.arange(0.0, d - 0.03, RES)
        if self.at(self.scan_plane, x + t / d * (bx - x), y + t / d * (by - y)).any():
            return None
        return b + rng.normal(0.0, math.radians(2))

    def reachable(self):
        """Where the robot can get to from in front of the dock."""
        x, y = self.dock[0] - 0.8 * math.cos(self.dock[2]), self.dock[1] - 0.8 * math.sin(self.dock[2])
        out = np.zeros_like(self.blocked)
        out[int((y - self.box[1]) / RES), int((x - self.box[0]) / RES)] = True
        free, n = ~self.blocked, 0
        while out.sum() != n:
            n = out.sum()
            for _ in range(20):
                new = out.copy()
                new[1:] |= out[:-1]
                new[:-1] |= out[1:]
                new[:, 1:] |= out[:, :-1]
                new[:, :-1] |= out[:, 1:]
                out = new & free
        return out


def run(job):
    flat, k, limit, drift, folder = job
    search = importlib.import_module('oomwoo_dock.dock_search')
    world, rng = World(flat), np.random.default_rng([int(flat, 16), k])
    places = np.argwhere(world.reachable())
    row, col = places[rng.integers(len(places))]
    x, y, th = world.box[0] + (col + 0.5) * RES, world.box[1] + (row + 0.5) * RES, rng.uniform(-math.pi, math.pi)
    start, track = (x, y, th), []
    ox, oy, oth = 3.0, -2.0, 1.0                                # the odometry has its own idea of zero
    seeker = search.Seeker((ox, oy, oth))
    angles = np.arange(360) * 2 * math.pi / 360
    dt, v, w, t, path, bumps, looks, cpu, worst = 0.1, 0.0, 0.0, 0.0, 0.0, 0, 1, 0.0, 0.0
    slip_v, slip_w = 1 + rng.normal(0, drift), rng.normal(0, drift)
    while t < limit and seeker.state not in ('FOUND', 'NOTHING'):
        contact = None
        for _ in range(4):                                      # 40 Hz
            h = dt / 4
            nx, ny, nth = x + v * h * math.cos(th), y + v * h * math.sin(th), th + w * h
            if world.at(world.blocked, nx, ny) and not world.at(world.blocked, x, y):
                near = np.argwhere(world.low[max(0, int((ny - world.box[1]) / RES) - 10):int((ny - world.box[1]) / RES) + 11,
                                             max(0, int((nx - world.box[0]) / RES) - 10):int((nx - world.box[0]) / RES) + 11])
                off = (near - 10) * RES
                a = off[np.argmin(np.hypot(off[:, 0], off[:, 1]))]
                side = math.remainder(math.atan2(a[0], a[1]) - th, 2 * math.pi)
                contact = side if v > 0 and abs(side) < math.pi / 2 else contact
                nx, ny = x, y
            path += math.hypot(nx - x, ny - y)
            ds = math.hypot(nx - x, ny - y) * (1 if v >= 0 else -1) * slip_v
            oth += w * h * (1 + slip_w) + ds * slip_w * 0.5
            ox, oy = ox + ds * math.cos(oth), oy + ds * math.sin(oth)
            x, y, th = nx, ny, nth
        t += dt
        odom = ox, oy, oth
        track.append((x, y))
        t0 = time.perf_counter()
        if round(t / dt) % 2 == 0:
            r = world.scan((x, y, th), angles, rng)
            t0 = time.perf_counter()
            seeker.scan(odom, angles, r)
        if contact is not None:
            bumps += 1
            seeker.bumped(odom, 0 if abs(contact) < 0.2 else math.copysign(1, contact))
        was = seeker.state
        v, w = seeker.step(odom, world.bearing((x, y, th), rng), dt)
        looks += was == 'GO' and seeker.state == 'LOOK'
        spent = time.perf_counter() - t0
        cpu, worst = cpu + spent, max(worst, spent)
    bx = world.dock[0] + 0.235 * math.cos(world.dock[2]), world.dock[1] + 0.235 * math.sin(world.dock[2])
    d = math.hypot(x - bx[0], y - bx[1])
    off = math.degrees(abs(math.remainder(math.atan2(y - bx[1], x - bx[0]) - world.dock[2] - math.pi, 2 * math.pi)))
    if folder:
        draw(world, seeker, start, track, (x, y, th), (ox, oy, oth), pathlib.Path(folder) / f'{flat}_{k}.png')
    return flat, k, seeker.state, t, path, bumps, looks, d, off, cpu / t, worst


def draw(world, seeker, start, track, now, odom, out):
    from PIL import Image, ImageDraw
    a = np.full((*world.low.shape, 3), 255, np.uint8)
    a[world.blocked] = (236, 236, 236)
    a[world.low] = (170, 150, 120)
    a[world.scan_plane] = (60, 60, 60)
    im = Image.fromarray(a[::-1])
    pen = ImageDraw.Draw(im)

    def px(x, y):
        return (x - world.box[0]) / RES, world.low.shape[0] - (y - world.box[1]) / RES
    pen.line([px(*p) for p in track], fill=(30, 110, 220), width=2)
    x, y = px(*start[:2])
    pen.ellipse([x - 5, y - 5, x + 5, y + 5], fill=(20, 160, 60))
    x, y = px(*now[:2])
    pen.ellipse([x - 5, y - 5, x + 5, y + 5], fill=(220, 40, 40))
    left = seeker.map.left()                                    # what it had not looked at, in red
    th = now[2] - odom[2]
    for b, qx, qy in list(zip(left[0], *seeker.map.point(left[1], left[2])))[::2]:
        dx, dy = qx - odom[0], qy - odom[1]
        p = px(now[0] + math.cos(th) * dx - math.sin(th) * dy, now[1] + math.sin(th) * dx + math.cos(th) * dy)
        pen.point(p, fill=(230, 60, 60) if b >= 0 else (240, 170, 40))
    im.save(out)


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('src', help='.../src/oomwoo_dock')
    ap.add_argument('--flats', nargs='*', default=FLATS)
    ap.add_argument('--poses', type=int, default=10)
    ap.add_argument('--first', type=int, default=0)
    ap.add_argument('--limit', type=float, default=1800.0)
    ap.add_argument('--drift', type=float, default=0.0)
    ap.add_argument('--draw')
    ap.add_argument('-j', type=int, default=8)
    a = ap.parse_args()
    sys.path.insert(0, a.src)
    if a.draw:
        pathlib.Path(a.draw).mkdir(parents=True, exist_ok=True)
    jobs = [(f, k, a.limit, a.drift, a.draw) for f in a.flats for k in range(a.first, a.first + a.poses)]
    with multiprocessing.Pool(a.j) as pool:
        rows = pool.map(run, jobs, chunksize=1)
    print(f'{"flat":10s} {"found":>7s} {"median s":>9s} {"longest":>8s} {"path m":>7s} {"bumps":>6s} {"looks":>6s}')
    for f in a.flats:
        mine = [r for r in rows if r[0] == f]
        ok = [r for r in mine if r[2] == 'FOUND']
        print(f'{f:10s} {len(ok):4d}/{len(mine):<2d} {np.median([r[3] for r in ok] or [0]):9.0f} {max([r[3] for r in mine]):8.0f} '
              f'{np.median([r[4] for r in ok] or [0]):7.1f} {sum(r[5] for r in mine):6d} {np.median([r[6] for r in mine]):6.0f}')
    ok = [r for r in rows if r[2] == 'FOUND']
    t = sorted(r[3] for r in ok)
    print(f'all: {len(ok)} of {len(rows)} found; median {np.median(t):.0f} s, 9 of 10 within {t[int(0.9 * len(t))]:.0f} s, '
          f'longest {t[-1]:.0f} s; handed over {np.median([r[7] for r in ok]):.2f} m (most {max(r[7] for r in ok):.2f}) from the beacon, '
          f'at most {max(r[8] for r in ok):.0f} deg off its axis')
    print(f'cpu: {1000 * np.mean([r[9] for r in rows]):.0f} ms per second, longest step {1000 * max(r[10] for r in rows):.0f} ms')
    for r in rows:
        if r[2] == 'FOUND' and r[7] > 1.3:
            print(f'  from afar: {r[0]} pose {r[1]}, {r[7]:.2f} m from the beacon')
        if r[2] != 'FOUND':
            print('  not found:', r[0], 'pose', r[1], r[2], f'after {r[3]:.0f} s, {r[4]:.0f} m, {r[5]} bumps, {r[7]:.1f} m from the beacon')
