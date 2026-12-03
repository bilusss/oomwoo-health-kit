#!/usr/bin/env python3
"""Offline bench of the tactile layer's "does the map explain this contact?" rule, on recorded sim runs.

    uv run --no-project --with numpy --with scipy python -I bench/fullstack/contact_rules.py RUN_DIR... \
        [--pose gt|amcl|amcl_nobias] [--list RULE]

RUN_DIR is a results/fullstack/<sub>/<inst>/<label>/runN directory of a furnished-apartment run (worlds/sd): its
trace.jsonl (bench/fullstack/wedge_trace.py) has 'bump' rows with the touched collision's name and the contact point
from Gazebo; loop.log names the world; refs names the kit commit whose worlds/sd map the run used.

For every contact the robot made, emulate bump_map's registration (a bumper counts as pressed for 0.3 s after its
last contact message, one registration per 0.8 s, side left/right/both; robot pose from ground truth, or with
--pose amcl ground truth plus AMCL's last error) and ask each rule whether the contact is new information (kept)
or a brush against something the map already has (dropped). Truth: the contact is "mapped" when one of its true
contact points lies within TRUTH_TOL of an occupied or unknown cell of the run's map. --pose amcl_nobias takes the
run's median AMCL error out first: nav2_amcl puts a cell's centre on its corner (navigation2 issue #6833), so its
pose sits about half a cell low in x and y (measured here: about -0.02, -0.025 m).

Rules:
  est<cm>   bump_map's estimate (0.18 m out along the approach, 45 deg to the side for one switch) is dropped
            when it lies within <cm> of an occupied/unknown cell (tactile-obstacle-layer uses 10 cm). Suffix o:
            the approach from the smooth track (odom) with only the position from the map pose; h: along the
            heading instead of the approach; g: the approach when within 30 deg of the heading, else the heading.
  arc<cm>   the bumper half that fired (left 0..90 deg, right -90..0 deg from the heading, both: the front
            +-25 deg or both halves) is dropped when a point of it at the bumper radius lies within <cm> of
            an occupied/unknown cell (tactile-v2: arc5).
Output: per rule, mapped contacts kept (phantom obstacles next to mapped things) and unmapped contacts kept
(the information the layer exists for), overall and per run.
"""
import argparse
import bisect
import json
import math
import os
import re
import subprocess
import sys
from collections import defaultdict

import numpy as np
from scipy import ndimage

KIT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
FRESH = 0.3          # bump_map bumper_fresh_sec
REFRACTORY = 0.8     # bump_map refractory_sec
APPROACH = 0.5       # bump_map approach_dt
RADIUS = 0.18        # bump_map contact_radius
SIDE_DEG = 45.0      # bump_map contact_offset_deg
BUMPER_R = 0.175     # bumper face radius (front 180 deg of the body, two 90 deg halves)
TRUTH_TOL = 0.075    # a true contact point this close to an occupied/unknown cell is "mapped"
PUSHABLE = ('shoes', 'toy', 'bag', 'laundry_basket', 'pet_bowls', 'scale', 'bin', 'umbrella_stand', 'bean_bag')


def read_pgm(data):
    """Return (width, height, maxval, pixels as uint8 rows top first) of a binary PGM."""
    toks, i = [], 0
    while len(toks) < 4:
        while data[i:i + 1].isspace():
            i += 1
        if data[i:i + 1] == b'#':
            while data[i:i + 1] not in (b'\n', b''):
                i += 1
            continue
        j = i
        while not data[j:j + 1].isspace():
            j += 1
        toks.append(data[i:j])
        i = j
    assert toks[0] == b'P5', toks[0]
    w, h, mx = int(toks[1]), int(toks[2]), int(toks[3])
    px = np.frombuffer(data[i + 1:i + 1 + w * h], dtype=np.uint8).reshape(h, w)
    return w, h, mx, px


class Map:
    def __init__(self, yaml_text, pgm_bytes):
        meta = {}
        for line in yaml_text.splitlines():
            if ':' in line:
                k, v = line.split(':', 1)
                meta[k.strip()] = v.strip()
        self.res = float(meta['resolution'])
        org = [float(v) for v in meta['origin'].strip('[]').split(',')]
        self.ox, self.oy = org[0], org[1]
        _, h, _, px = read_pgm(pgm_bytes)
        img = px[::-1]                       # row 0 = lowest y
        self.blocked = img != 254            # occupied (0) or unknown (205)
        self.occ = img == 0
        self.h, self.w = img.shape
        # distance (m) from each cell centre to the nearest occupied/unknown cell centre
        self.dist = ndimage.distance_transform_edt(~self.blocked) * self.res

    def d(self, x, y):
        cx = int(math.floor((x - self.ox) / self.res))
        cy = int(math.floor((y - self.oy) / self.res))
        if not (0 <= cx < self.w and 0 <= cy < self.h):
            return 0.0                       # off the map: treat as explained (bump_map: not explained)
        return float(self.dist[cy, cx])

    def d_cells(self, x, y):
        cx = int(math.floor((x - self.ox) / self.res))
        cy = int(math.floor((y - self.oy) / self.res))
        if not (0 <= cx < self.w and 0 <= cy < self.h):
            return 1e9                       # bump_map: a point off the map is not explained
        return float(self.dist[cy, cx]) / self.res


def git_show(ref, path):
    return subprocess.run(['git', '-C', KIT, 'show', f'{ref}:{path}'], check=True, capture_output=True).stdout


_maps = {}


MAP_OVERRIDE = None    # --map: a map yaml on disk for runs outside worlds/sd (test_room_low, living_room)


def run_map(run_dir):
    loop = open(os.path.join(run_dir, 'loop.log')).read() if os.path.exists(os.path.join(run_dir, 'loop.log')) else ''
    m = re.search(r'world=sd:(\S+)', loop)
    if MAP_OVERRIDE:
        key = ('file', MAP_OVERRIDE)
        if key not in _maps:
            y = open(MAP_OVERRIDE).read()
            img = re.search(r'image:\s*(\S+)', y).group(1)
            _maps[key] = Map(y, open(os.path.join(os.path.dirname(MAP_OVERRIDE), img), 'rb').read())
        return _maps[key], os.path.basename(MAP_OVERRIDE)
    if not m:
        return None, None
    parts = m.group(1).split(':')
    name, var = parts[0], (parts[1] if len(parts) > 1 else '')
    kit = re.search(r'kit (\w+)', open(os.path.join(run_dir, 'refs')).read()).group(1)
    stem = f'worlds/sd/{name}/{name}'
    key = (kit, name, var)
    if key not in _maps:
        cand = [f'{stem}_{var}'] if var == 'tidy' else []
        for s in cand + [stem]:
            try:
                y = git_show(kit, s + '.yaml').decode()
            except subprocess.CalledProcessError:
                continue
            _maps[key] = Map(y, git_show(kit, s + '.pgm'))
            break
    return _maps[key], f'{name[3:]}{":" + var if var else ""}'


class Traj:
    def __init__(self, rows):
        a = np.array(rows, dtype=float)
        o = np.argsort(a[:, 0], kind='stable')
        a = a[o]
        self.t, self.x, self.y = a[:, 0], a[:, 1], a[:, 2]
        self.yaw = np.unwrap(a[:, 3])

    def at(self, t):
        return (float(np.interp(t, self.t, self.x)), float(np.interp(t, self.t, self.y)),
                float(np.interp(t, self.t, self.yaw)))


def kind_of(name):
    model = name.split('::')[0]
    if model == 'walls':
        return 'wall'
    if model.startswith('door_leaf'):
        return 'door'
    base = re.sub(r'_\d+$', '', model)
    if model.endswith('_chair'):
        return 'pushable:office_chair'
    if base in PUSHABLE:
        return 'pushable:' + base
    return 'static:' + base


def contacts(run_dir, pose_src):
    rows = [json.loads(line) for line in open(os.path.join(run_dir, 'trace.jsonl'))]
    gt = Traj([[r[2], r[3], r[4], r[5]] for r in rows if r[0] == 'gt'])
    pose = gt.at
    if pose_src in ('amcl', 'amcl_nobias'):
        am = [(r[2], r[3], r[4], r[5]) for r in rows if r[0] == 'amcl']
        at = [a[0] for a in am]
        err = []
        for (t, x, y, yaw) in am:
            gx, gy, gyaw = gt.at(t)
            err.append((x - gx, y - gy, math.atan2(math.sin(yaw - gyaw), math.cos(yaw - gyaw))))
        if pose_src == 'amcl_nobias' and err:
            # nav2_amcl puts a map cell's centre on its lower corner (MAP_WXGX), so its pose sits about half a
            # cell low in x and y; take the run's median error out to see the rules with the noise alone
            bx, by = float(np.median([e[0] for e in err])), float(np.median([e[1] for e in err]))
            err = [(ex - bx, ey - by, eyaw) for ex, ey, eyaw in err]

        def pose(t):  # noqa: F811
            gx, gy, gyaw = gt.at(t)
            i = bisect.bisect_right(at, t) - 1
            if i < 0:
                return gx, gy, gyaw
            ex, ey, eyaw = err[i]
            return gx + ex, gy + ey, gyaw + eyaw
    bumps = sorted([(r[2], r[3], r[4], r[5], r[6]) for r in rows if r[0] == 'bump' and r[5] is not None])
    if not bumps:
        return []
    side_t = {'L': [b[0] for b in bumps if b[1] == 'L'], 'R': [b[0] for b in bumps if b[1] == 'R']}
    times = [b[0] for b in bumps]

    def pressed(s, t):
        ts = side_t[s]
        i = bisect.bisect_right(ts, t)
        return i > 0 and t - ts[i - 1] < FRESH

    out = []
    last = -1e9
    t = bumps[0][0]
    t_end = bumps[-1][0] + FRESH
    while t <= t_end:
        left, right = pressed('L', t), pressed('R', t)
        if (left or right) and t - last >= REFRACTORY:
            last = t
            side = 'both' if left and right else ('left' if left else 'right')
            rx, ry, rth = pose(t)
            ax, ay, _ = pose(t - APPROACH)
            dx, dy = rx - ax, ry - ay
            adir = math.atan2(dy, dx) if math.hypot(dx, dy) > 1e-3 else rth
            # the same direction from the smooth odom-like track (ground truth here): what bump_map would get if
            # it took the approach in odom and only the position in map
            gx, gy, gth = gt.at(t)
            hx, hy, _ = gt.at(t - APPROACH)
            odir = math.atan2(gy - hy, gx - hx) if math.hypot(gx - hx, gy - hy) > 1e-3 else gth
            odir += rth - gth
            phi = math.radians(SIDE_DEG) * (1.0 if side == 'left' else -1.0 if side == 'right' else 0.0)
            ex, ey = rx + RADIUS * math.cos(adir + phi), ry + RADIUS * math.sin(adir + phi)
            ox_, oy_ = rx + RADIUS * math.cos(odir + phi), ry + RADIUS * math.sin(odir + phi)
            hx_, hy_ = rx + RADIUS * math.cos(rth + phi), ry + RADIUS * math.sin(rth + phi)
            gdir = adir if abs(math.atan2(math.sin(adir - rth), math.cos(adir - rth))) <= math.radians(30) else rth
            gx_, gy_ = rx + RADIUS * math.cos(gdir + phi), ry + RADIUS * math.sin(gdir + phi)
            i0, i1 = bisect.bisect_right(times, t - FRESH), bisect.bisect_right(times, t)
            truth = [b for b in bumps[i0:i1] if (side == 'both' or b[1] == side[0].upper())]
            out.append(dict(t=t, side=side, rx=rx, ry=ry, rth=rth, adir=adir, ex=ex, ey=ey, ox=ox_, oy=oy_,
                            hx=hx_, hy=hy_, gx=gx_, gy=gy_,
                            pts=[(b[3], b[4]) for b in truth], names=sorted({n for b in truth for n in b[2]})))
        if not (left or right):
            # jump to the next contact message
            i = bisect.bisect_right(times, t)
            if i >= len(times):
                break
            t = max(t + 0.05, times[i])
            continue
        t += 0.05
    return out


def arc_explained(mp, c, lo, hi, tol):
    for a in np.linspace(lo, hi, 10):
        th = c['rth'] + math.radians(a)
        if mp.d(c['rx'] + BUMPER_R * math.cos(th), c['ry'] + BUMPER_R * math.sin(th)) <= tol + 1e-9:
            return True
    return False


def rules():
    def est(cm, k='e'):
        r = cm / 100.0

        def f(mp, c):
            return mp.d_cells(c[k + 'x'], c[k + 'y']) <= round(r / mp.res) + 1e-9
        return f

    def arc(cm):
        tol = cm / 100.0

        def f(mp, c):
            if c['side'] == 'left':
                return arc_explained(mp, c, 0, 90, tol)
            if c['side'] == 'right':
                return arc_explained(mp, c, -90, 0, tol)
            return arc_explained(mp, c, -25, 25, tol) or (
                arc_explained(mp, c, 0, 90, tol) and arc_explained(mp, c, -90, 0, tol))
        return f
    return {'est10': est(10), 'est15': est(15), 'est20': est(20), 'est10o': est(10, 'o'), 'est10h': est(10, 'h'),
            'est10g': est(10, 'g'), 'est5h': est(5, 'h'),
            'arc2': arc(2.5), 'arc5': arc(5), 'arc7': arc(7.5), 'arc10': arc(10)}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('runs', nargs='+')
    ap.add_argument('--pose', default='gt', choices=('gt', 'amcl', 'amcl_nobias'))
    ap.add_argument('--list', default='', help='print every kept mapped contact of this rule')
    ap.add_argument('--map', default='', help='map yaml for runs outside worlds/sd')
    a = ap.parse_args()
    global MAP_OVERRIDE
    MAP_OVERRIDE = a.map or None
    R = rules()
    tot = defaultdict(lambda: [0, 0, 0, 0])     # rule -> [mapped, mapped kept, unmapped, unmapped kept]
    kinds = defaultdict(lambda: [0, 0])          # kind -> [mapped, unmapped]
    err = []
    dev = []
    per_run = []
    for d in a.runs:
        mp, world = run_map(d)
        if mp is None:
            continue
        cs = contacts(d, a.pose)
        row = defaultdict(lambda: [0, 0, 0, 0])
        for c in cs:
            if not c['pts']:
                continue
            dt = min(mp.d(x, y) for x, y in c['pts'])
            mapped = dt <= TRUTH_TOL
            for n in c['names']:
                kinds[kind_of(n)][0 if mapped else 1] += 1
            if not mapped:
                err.append([min(math.hypot(c[k + 'x'] - x, c[k + 'y'] - y) for x, y in c['pts']) for k in 'ehg'])
            dev.append(abs(math.degrees(math.atan2(math.sin(c['adir'] - c['rth']), math.cos(c['adir'] - c['rth'])))))
            for name, f in R.items():
                kept = not f(mp, c)
                k = 0 if mapped else 2
                tot[name][k] += 1
                tot[name][k + 1] += kept
                row[name][k] += 1
                row[name][k + 1] += kept
                if a.list == name and kept and mapped:
                    print(f'  {d}  t={c["t"]:.1f} {c["side"]:5s} {",".join(c["names"])[:50]:50s} '
                          f'robot ({c["rx"]:.2f},{c["ry"]:.2f}) est ({c["ex"]:.2f},{c["ey"]:.2f}) '
                          f'true ({c["pts"][0][0]:.2f},{c["pts"][0][1]:.2f})')
        per_run.append((d, world, row))
    print(f'pose: {a.pose}; truth: a true contact point within {TRUTH_TOL} m of an occupied/unknown cell = mapped')
    print(f'{"rule":7s} {"mapped":>7s} {"kept":>6s} {"(%)":>5s}   {"unmapped":>8s} {"kept":>6s} {"(%)":>5s}')
    for name, (m, mk, u, uk) in tot.items():
        print(f'{name:7s} {m:7d} {mk:6d} {100 * mk / max(m, 1):5.1f}   {u:8d} {uk:6d} {100 * uk / max(u, 1):5.1f}')
    if err:
        e = np.array(err)
        for i, k in enumerate(('approach', 'heading', 'approach within 30 deg of the heading, else heading')):
            print(f'unmapped contacts, estimate along the {k}: to the true point median {np.median(e[:, i]):.3f} m, '
                  f'p90 {np.percentile(e[:, i], 90):.3f} m')
    if dev:
        d = np.array(dev)
        print(f'approach vs heading at a contact: over 30 deg {100 * np.mean(d > 30):.0f} %, '
              f'over 90 deg {100 * np.mean(d > 90):.0f} % of {len(d)}')
    print('\ntouched kinds (mapped / unmapped contacts):')
    for k, (m, u) in sorted(kinds.items(), key=lambda kv: -sum(kv[1])):
        print(f'  {k:28s} {m:5d} {u:5d}')
    print('\nper run: mapped kept / mapped, unmapped kept / unmapped')
    names = list(R)
    print(f'{"run":44s} ' + ' '.join(f'{n:>12s}' for n in names))
    for d, world, row in per_run:
        cells = []
        for n in names:
            m, mk, u, uk = row[n]
            cells.append(f'{mk:2d}/{m:<3d}{uk:2d}/{u:<3d}')
        tag = (world + ' ' + d.split('/')[-3] + '/' + d.split('/')[-2])[:44]
        print(f'{tag:44s} ' + ' '.join(f'{c:>12s}' for c in cells))


if __name__ == '__main__':
    sys.exit(main())
