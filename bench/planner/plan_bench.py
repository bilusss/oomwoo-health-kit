#!/usr/bin/env python3
"""
M20: offline coverage-planner bench (no ROS, no sim).

    uv run --no-project --with numpy python bench/planner/plan_bench.py [--world living_room] [--variant stock ...]

Loads oomwoo_coverage's coverage_planner_node.py from an oomwoo-ros2-tools checkout (or a file) with the ROS imports
stubbed out, plans on the same map the regression loads, then replays the plan through a model of the run:
- coverage is scored like coverage_meter (cleanable cells, edge band excluded, 0.20 m disk stamped along the path);
- the executor skips a waypoint whose disk is already >60 % clean (the planner's _covered_at), drives legs up to
  min_transit_len straight (reactive passes) and longer ones along a grid A* path on the planner's free mask (a Nav2
  transit stand-in), then runs the planner's gap-fill passes;
- no collisions, escapes, wedges or localization error: the bench is an upper bound on what a plan can score.
Prints plan length, path at 90 % coverage, efficiency at 90 % (ideal / path, as the meter), final coverage.
"""
import argparse
import heapq
import importlib.util
import math
import os
import sys
import types
from types import SimpleNamespace

import numpy as np

TOOLS = os.path.expanduser('~/projects/oomwoo-ros2-tools')
WORLDS = {
    # name: (map yaml relative to oomwoo_sim_support/maps, start x, y, planner robot_radius)
    'test_room': ('test_room.yaml', 0.0, 0.0, 0.18),
    'living_room': ('living_room.yaml', 0.32, 1.59, 0.18),
}
CLEAN_R = 0.20          # coverage_regression.launch.py cleaning_radius (planner and meter)
METER_ROBOT_R = 0.1745  # coverage_regression.launch.py true_robot_radius (meter)
EDGE_MARGIN = 0.15      # coverage_meter default
MIN_TRANSIT = 0.7       # coverage_regression.launch.py min_transit_len
TARGET = 0.90


# ------------------------------------------------------------------ planner module with ROS stubbed out
class _Dummy:
    """Stands in for any ROS class: instances grow attributes on access (p.header.frame_id = ...)."""

    def __init__(self, *a, **k):
        pass

    def __getattr__(self, k):
        if k.startswith('__'):
            raise AttributeError(k)
        v = _Dummy()
        object.__setattr__(self, k, v)
        return v


def _stub_module(name):
    m = types.ModuleType(name)
    m.__path__ = []
    m.__getattr__ = lambda k: type(k, (_Dummy,), {}) if not k.startswith('__') else None
    return m


def load_planner(path):
    for name in ('rclpy', 'rclpy.node', 'rclpy.action', 'rclpy.qos', 'rclpy.time', 'rclpy.duration',
                 'rclpy.executors', 'geometry_msgs', 'geometry_msgs.msg', 'nav_msgs', 'nav_msgs.msg',
                 'nav2_msgs', 'nav2_msgs.action', 'std_msgs', 'std_msgs.msg', 'ros_gz_interfaces',
                 'ros_gz_interfaces.msg', 'tf2_ros', 'action_msgs', 'action_msgs.msg', 'builtin_interfaces',
                 'builtin_interfaces.msg', 'sensor_msgs', 'sensor_msgs.msg', 'visualization_msgs',
                 'visualization_msgs.msg', 'lifecycle_msgs', 'lifecycle_msgs.msg'):
        sys.modules.setdefault(name, _stub_module(name))
    sys.modules['rclpy.node'].Node = type('Node', (), {})
    spec = importlib.util.spec_from_file_location('ohk_coverage_planner', path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


# ------------------------------------------------------------------ map + masks
def load_map(yaml_path):
    meta = {}
    for line in open(yaml_path):
        if ':' in line:
            k, v = line.split(':', 1)
            meta[k.strip()] = v.strip()
    origin = [float(x) for x in meta['origin'].strip('[]').split(',')]
    res = float(meta['resolution'])
    raw = open(os.path.join(os.path.dirname(yaml_path), meta['image']), 'rb').read()
    # P5: magic, width height, maxval, then bytes (comments not handled: none in these maps)
    parts = raw.split(b'\n', 3)
    w, h = (int(x) for x in parts[1].split())
    img = np.frombuffer(parts[3][:w * h], dtype=np.uint8).reshape(h, w)
    p = (255.0 - img) / 255.0 if int(meta.get('negate', 0)) == 0 else img / 255.0
    grid = np.full((h, w), -1, dtype=np.int16)
    grid[p > float(meta['occupied_thresh'])] = 100
    grid[p < float(meta['free_thresh'])] = 0
    grid = grid[::-1].copy()                     # map_server: image row 0 is the top (max y)
    return grid, res, origin[0], origin[1]


def dilate(mask, r):          # the planner's and meter's _dilate: r rounds of 4-neighbour growth
    out = mask.copy()
    for _ in range(r):
        s = out.copy()
        s[1:, :] |= out[:-1, :]
        s[:-1, :] |= out[1:, :]
        s[:, 1:] |= out[:, :-1]
        s[:, :-1] |= out[:, 1:]
        out = s
    return out


def flood(mask, start):
    out = np.zeros_like(mask, dtype=bool)
    st = [start]
    out[start] = True
    h, w = mask.shape
    while st:
        y, x = st.pop()
        for dy, dx in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            ny, nx = y + dy, x + dx
            if 0 <= ny < h and 0 <= nx < w and mask[ny, nx] and not out[ny, nx]:
                out[ny, nx] = True
                st.append((ny, nx))
    return out


def meter_mask(grid, res, start_cell):
    free = grid == 0
    reach = flood(free, start_cell)
    drivable = reach & ~dilate(~free, max(1, round(METER_ROBOT_R / res)))
    cleanable = dilate(drivable, max(1, round(CLEAN_R / res))) & reach
    em = round(EDGE_MARGIN / res)
    if em > 0:
        cleanable &= ~dilate(~free, em)
    return cleanable


def planner_free(grid, res, robot_r):
    blocked = dilate((grid >= 65) | (grid == -1), max(1, round(robot_r / res)))
    return (grid == 0) & ~blocked


# ------------------------------------------------------------------ run model
class Run:
    def __init__(self, grid, res, ox, oy, start_xy, free, reachable_planner):
        self.res, self.ox, self.oy = res, ox, oy
        self.free = free
        self.reach_p = reachable_planner
        sc = self.cell(start_xy)
        self.meter = meter_mask(grid, res, sc)
        self.total = int(self.meter.sum())
        self.ideal = self.total * res * res / (2 * CLEAN_R)
        self.cov = np.zeros_like(self.meter)
        self.rad = max(1, round(CLEAN_R / res))
        yy, xx = np.mgrid[-self.rad:self.rad + 1, -self.rad:self.rad + 1]
        self.disk = yy * yy + xx * xx <= self.rad * self.rad
        self.pos = start_xy
        self.path = 0.0
        self.path_at_target = None
        self.ncov = 0
        self.legs = {'pass': 0.0, 'transit': 0.0}
        self.transits = []            # (from, to, path length, straight distance, phase)
        self.noise = float(os.environ.get('OHK_NOISE', '0'))
        self.rng = np.random.default_rng(int(os.environ.get('OHK_SEED', '0')))
        self.phase = 'main'
        self.stamp(start_xy)

    def cell(self, xy):
        return (int((xy[1] - self.oy) / self.res), int((xy[0] - self.ox) / self.res))

    def stamp(self, xy):
        cy, cx = self.cell(xy)
        r = self.rad
        h, w = self.cov.shape
        y0, y1, x0, x1 = max(0, cy - r), min(h, cy + r + 1), max(0, cx - r), min(w, cx + r + 1)
        if y0 >= y1 or x0 >= x1:
            return
        d = self.disk[y0 - (cy - r):y1 - (cy - r), x0 - (cx - r):x1 - (cx - r)]
        add = d & self.meter[y0:y1, x0:x1] & ~self.cov[y0:y1, x0:x1]
        n = int(add.sum())
        if n:
            self.cov[y0:y1, x0:x1] |= add
            self.ncov += n
            if self.path_at_target is None and self.ncov >= TARGET * self.total:
                self.path_at_target = self.path

    def covered_at(self, xy):            # the planner's _covered_at on the meter's covered grid
        cy, cx = self.cell(xy)
        r = self.rad
        h, w = self.cov.shape
        y0, y1, x0, x1 = max(0, cy - r), min(h, cy + r + 1), max(0, cx - r), min(w, cx + r + 1)
        if y0 >= y1 or x0 >= x1:
            return False
        return float(self.cov[y0:y1, x0:x1].mean()) > 0.6

    def drive_line(self, a, b, kind):
        d = math.dist(a, b)
        n = max(1, int(d / (self.res * 0.5)))
        # tracking error: the robot drives the leg offset sideways by a constant drawn per leg (OHK_NOISE m, sigma)
        off = self.rng.normal(0.0, self.noise) if self.noise > 0 and d > 0 else 0.0
        nx, ny = ((-(b[1] - a[1]) / d, (b[0] - a[0]) / d) if d > 0 else (0.0, 0.0))
        for i in range(1, n + 1):
            p = (a[0] + (b[0] - a[0]) * i / n + off * nx, a[1] + (b[1] - a[1]) * i / n + off * ny)
            self.path += d / n
            self.legs[kind] += d / n
            self.stamp(p)

    def astar(self, a, b):
        """8-connected A* on the planner's free mask (center positions); returns world points."""
        s, g = self.cell(a), self.cell(b)
        m = self.free
        h, w = m.shape
        if not (0 <= s[0] < h and 0 <= s[1] < w and 0 <= g[0] < h and 0 <= g[1] < w):
            return None
        free = m.copy()
        free[s] = free[g] = True
        openq = [(0.0, 0.0, s)]
        came = {s: None}
        gs = {s: 0.0}
        while openq:
            _, gc, c = heapq.heappop(openq)
            if c == g:
                break
            if gc > gs.get(c, 1e18):
                continue
            for dy in (-1, 0, 1):
                for dx in (-1, 0, 1):
                    if not dy and not dx:
                        continue
                    n = (c[0] + dy, c[1] + dx)
                    if not (0 <= n[0] < h and 0 <= n[1] < w) or not free[n]:
                        continue
                    if dy and dx and not (free[c[0] + dy, c[1]] and free[c[0], c[1] + dx]):
                        continue
                    ng = gc + (1.4142 if dy and dx else 1.0)
                    if ng < gs.get(n, 1e18):
                        gs[n] = ng
                        came[n] = c
                        heapq.heappush(openq, (ng + math.dist(n, g), ng, n))
        if g not in came:
            return None
        cells = []
        c = g
        while c is not None:
            cells.append(c)
            c = came[c]
        cells.reverse()
        pts = [(self.ox + (x + 0.5) * self.res, self.oy + (y + 0.5) * self.res) for y, x in cells]
        pts[0], pts[-1] = a, b
        return pts

    def goto(self, wp):
        if math.dist(self.pos, wp) <= MIN_TRANSIT:
            self.drive_line(self.pos, wp, 'pass')
        else:
            pts = self.astar(self.pos, wp) or [self.pos, wp]
            p0 = self.path
            for p, q in zip(pts, pts[1:]):
                self.drive_line(p, q, 'transit')
            self.transits.append((self.pos, wp, self.path - p0, math.dist(self.pos, wp), self.phase))
        self.pos = wp

    def execute(self, wps):
        for wp in wps:
            if self.covered_at(wp):
                continue
            self.goto(wp)

    def gapfill_waypoints(self):        # the planner's _gapfill_waypoints
        unc = self.reach_p & ~self.cov
        ys, xs = np.where(unc)
        keep = (ys % 6 == 0) & (xs % 6 == 0)
        pts = list(zip(xs[keep].tolist(), ys[keep].tolist()))
        cy, cx = self.cell(self.pos)
        cur, order = (cx, cy), []
        while pts and len(order) < 60:
            j = min(range(len(pts)), key=lambda k: (pts[k][0] - cur[0]) ** 2 + (pts[k][1] - cur[1]) ** 2)
            cur = pts.pop(j)
            order.append(cur)
        return [(self.ox + (x + 0.5) * self.res, self.oy + (y + 0.5) * self.res) for x, y in order]


# ------------------------------------------------------------------ planners
def stock_plan(mod, grid, res, ox, oy, start_xy, robot_r, **over):
    free = planner_free(grid, res, robot_r)
    logs = []
    fake = SimpleNamespace(
        map_msg=SimpleNamespace(info=SimpleNamespace(
            resolution=res, origin=SimpleNamespace(position=SimpleNamespace(x=ox, y=oy)),
            width=grid.shape[1], height=grid.shape[0])),
        free_mask=free, robot_xy=start_xy, cleaning_radius=CLEAN_R, row_overlap=0.0, min_segment_len=0.2,
        row_substep_m=0.4, long_axis_sweep=True, row_lattice=True, global_frame='map',
        get_logger=lambda: SimpleNamespace(info=logs.append, warn=logs.append))
    for k, v in over.items():
        setattr(fake, k, v)
    poses = mod.CoveragePlanner._plan_waypoints(fake)
    wps = [(p.pose.position.x, p.pose.position.y) for p in poses]
    return wps, free, fake.reachable_mask, logs


def plan_len(wps):
    return sum(math.dist(a, b) for a, b in zip(wps, wps[1:]))


def evaluate(name, wps, grid, res, ox, oy, start_xy, free, reach, gapfill=3):
    run = Run(grid, res, ox, oy, start_xy, free, reach)
    run.execute(wps)
    main_cov, main_path = run.ncov / run.total, run.path
    run.phase = 'gapfill'
    for _ in range(gapfill):
        if run.ncov >= run.total:
            break
        g = run.gapfill_waypoints()
        if not g:
            break
        run.execute(g)
    p90 = run.path_at_target
    eff = run.ideal / p90 if p90 else float('nan')
    print(f'{name:28s} wps {len(wps):4d}  plan {plan_len(wps):6.1f} m  main pass: cov {main_cov:.3f} '
          f'path {main_path:5.1f} m (pass {run.legs["pass"]:.1f}, transit {run.legs["transit"]:.1f})  '
          f'path@90 {p90 if p90 else float("nan"):5.1f} m  eff@90 {eff:.3f}  final cov {run.ncov / run.total:.3f} '
          f'path {run.path:5.1f}  ideal {run.ideal:.1f}')
    if os.environ.get('OHK_LEGS'):
        tr = sorted(run.transits, key=lambda t: -t[2])
        tot = sum(t[2] for t in tr)
        print(f'    transits: {len(tr)} legs, {tot:.1f} m; main {sum(t[2] for t in tr if t[4] == "main"):.1f} m, '
              f'gap-fill {sum(t[2] for t in tr if t[4] == "gapfill"):.1f} m; before 90 %: '
              f'{sum(1 for t in tr)}')
        for f, t, L, d, ph in tr[:int(os.environ['OHK_LEGS'])]:
            print(f'      {ph:7s} ({f[0]:+.2f},{f[1]:+.2f}) -> ({t[0]:+.2f},{t[1]:+.2f}) path {L:.2f} straight {d:.2f}')
    return run


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--world', default='living_room', choices=sorted(WORLDS))
    ap.add_argument('--planner', default=os.path.join(
        TOOLS, 'src/oomwoo_coverage/oomwoo_coverage/coverage_planner_node.py'))
    ap.add_argument('--maps', default=os.path.join(TOOLS, 'src/oomwoo_sim_support/maps'))
    ap.add_argument('--set', action='append', default=[],
                    help='planner attribute override for the loaded planner, e.g. row_lattice=false')
    ap.add_argument('--variant', action='append',
                    help='comma list of opts, e.g. rows=lattice,order=greedy_path,merge=true')
    a = ap.parse_args()
    ymap, sx, sy, rr = WORLDS[a.world]
    grid, res, ox, oy = load_map(os.path.join(a.maps, ymap))
    mod = load_planner(a.planner)
    over = {k: (v == 'true') if v in ('true', 'false') else float(v)
            for k, v in (kv.split('=') for kv in a.set)}
    wps, free, reach, logs = stock_plan(mod, grid, res, ox, oy, (sx, sy), rr, **over)
    print(a.world, '|', '; '.join(str(x) for x in logs))
    evaluate('stock', wps, grid, res, ox, oy, (sx, sy), free, reach)
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    import variants
    seed = mod._nearest_true(free, int((sx - ox) / res), int((sy - oy) / res))
    mine, desc = variants.plan(mod, free, reach, res, ox, oy, seed, {})
    same = len(mine) == len(wps) and all(math.dist(p, q) < 1e-9 for p, q in zip(mine, wps))
    print(f'reimplementation identical to stock: {same} ({desc})')
    for name in (a.variant or []):
        opts = dict(kv.split('=') for kv in name.split(',') if '=' in kv)
        opts = {k: (v == 'true' if v in ('true', 'false') else v) for k, v in opts.items()}
        v, desc = variants.plan(mod, free, reach, res, ox, oy, seed, opts)
        evaluate(name[:28], v, grid, res, ox, oy, (sx, sy), free, reach)
        print(f'    ({desc})')


if __name__ == '__main__':
    main()
