#!/usr/bin/env python3
"""
M20: coverage-plan variants for bench/planner/plan_bench.py.

plan(mod, free, reachable, res, ox, oy, seed_cell, opts) re-implements oomwoo_coverage's _plan_waypoints (cell
decomposition, per-cell serpentine, nearest-corner chaining, cost-based orientation) so each step can be swapped:
  rows      'cell'    stock: every cell lays rows from its own first row, step apart, plus its last row
            'lattice' rows on one map-wide lattice (step apart); a cell adds an edge row only where its edge faces
                      no reachable floor and the nearest lattice row is too far from it to clean the edge
  order     'greedy'  stock: nearest entry corner from where the sweep is (straight-line distance)
            'greedy_path' the same, with A* path distance on the free mask
  merge     False     stock
            True      merge vertically stacked cells whose shared boundary covers most of both spans
With the stock options it returns exactly the stock waypoints (checked by plan_bench.py --check).
"""
import heapq
import math

import numpy as np


def contiguous_runs(cols):
    if cols.size == 0:
        return []
    breaks = np.where(np.diff(cols) > 1)[0] + 1
    return np.split(cols, breaks)


def astar_len(free, s, g, cache):
    """8-connected grid path length (cells) between two cells of `free`; inf if none."""
    key = (s, g) if s <= g else (g, s)
    if key in cache:
        return cache[key]
    h, w = free.shape
    openq = [(0.0, 0.0, s)]
    gs = {s: 0.0}
    res = math.inf
    while openq:
        _, gc, c = heapq.heappop(openq)
        if c == g:
            res = gc
            break
        if gc > gs.get(c, 1e18):
            continue
        for dy in (-1, 0, 1):
            for dx in (-1, 0, 1):
                if not dy and not dx:
                    continue
                n = (c[0] + dy, c[1] + dx)
                if not (0 <= n[0] < h and 0 <= n[1] < w) or not (free[n] or n == g):
                    continue
                ng = gc + (1.4142 if dy and dx else 1.0)
                if ng < gs.get(n, 1e18):
                    gs[n] = ng
                    heapq.heappush(openq, (ng + math.dist(n, g), ng, n))
    cache[key] = res
    return res


def dijkstra(free, src):
    """8-connected path lengths (cells) from src to every cell of `free`."""
    h, w = free.shape
    dist = np.full((h, w), np.inf)
    dist[src] = 0.0
    q = [(0.0, src)]
    while q:
        d, c = heapq.heappop(q)
        if d > dist[c]:
            continue
        for dy in (-1, 0, 1):
            for dx in (-1, 0, 1):
                if not dy and not dx:
                    continue
                n = (c[0] + dy, c[1] + dx)
                if not (0 <= n[0] < h and 0 <= n[1] < w) or not free[n]:
                    continue
                nd = d + (1.4142 if dy and dx else 1.0)
                if nd < dist[n]:
                    dist[n] = nd
                    heapq.heappush(q, (nd, n))
    return dist


def optimise_order(cell_data, cell_waypoints, reachable, to_cell, start_xy, res, iters=4000, rng_seed=0):
    """
    Choose the cell order and each cell's entry corner to minimise transit (grid path length between one cell's
    last waypoint and the next cell's first). For a fixed order the corners are chosen exactly by DP (4 per cell);
    the order is improved by 2-opt and or-opt moves from the greedy order.
    """
    import random
    rnd = random.Random(rng_seed)
    n = len(cell_data)
    variants = []          # per cell: list of (pts, entry_cell, exit_cell)
    for cd in cell_data:
        vs = []
        for (r, c, maj_last, min_last) in cd['corners']:
            pts = cell_waypoints(cd, maj_last, min_last)
            if pts:
                vs.append((pts, to_cell(pts[0]), to_cell(pts[-1])))
        variants.append(vs)
    keep = [i for i in range(n) if variants[i]]
    srcs = {to_cell(start_xy)}
    for i in keep:
        for _, _, ex in variants[i]:
            srcs.add(ex)
    dmaps = {s: dijkstra(reachable | _point(reachable, s), s) for s in srcs}

    def d(a, b):
        v = dmaps[a][b]
        return v if np.isfinite(v) else 1e6

    s0 = to_cell(start_xy)

    def cost(order):
        # DP over entry corners: best[k] = (cost, back) for variant k of the current cell
        prev = [(0.0, None, s0)]                       # (cost, choice path, exit cell)
        for ci in order:
            cur = []
            for vi, (pts, en, ex) in enumerate(variants[ci]):
                best = min(prev, key=lambda p: p[0] + d(p[2], en))
                cur.append((best[0] + d(best[2], en), (best[1], vi), ex))
            prev = cur
        best = min(prev, key=lambda p: p[0])
        return best[0], best[1]

    # greedy start (nearest entry)
    order, cur, left = [], s0, set(keep)
    while left:
        i = min(left, key=lambda i: min(d(cur, en) for _, en, _ in variants[i]))
        v = min(variants[i], key=lambda v: d(cur, v[1]))
        order.append(i)
        left.remove(i)
        cur = v[2]
    best_c, best_ch = cost(order)
    for _ in range(iters):
        if len(order) < 3:
            break
        a, b = sorted(rnd.sample(range(len(order)), 2))
        if rnd.random() < 0.5:
            cand = order[:a] + order[a:b + 1][::-1] + order[b + 1:]
        else:
            x = order[a]
            rest = order[:a] + order[a + 1:]
            cand = rest[:b] + [x] + rest[b:]
        c, ch = cost(cand)
        if c < best_c - 1e-9:
            order, best_c, best_ch = cand, c, ch
    # unwind the choice chain
    picks = []
    ch = best_ch
    while ch is not None:
        ch, vi = ch
        picks.append(vi)
    picks.reverse()
    wps = []
    for ci, vi in zip(order, picks):
        wps.extend(variants[ci][vi][0])
    return wps


def _point(mask, cell):
    m = np.zeros_like(mask)
    if 0 <= cell[0] < mask.shape[0] and 0 <= cell[1] < mask.shape[1]:
        m[cell] = True
    return m


def plan(mod, free, reachable, res, ox, oy, seed, opts):
    if opts.get('phase') == 'auto' and opts.get('rows') in ('lattice', 'anchored'):
        best = None
        step = max(1, int(round(2 * opts.get('cleaning_radius', 0.20) / res)))
        for ph in range(step):
            o = dict(opts, phase=ph)
            wps, desc = _plan(mod, free, reachable, res, ox, oy, seed, o)
            c = _sweep_cost(wps)
            if best is None or c < best[0]:
                best = (c, wps, f'{desc}, phase {ph}')
        return best[1], best[2]
    return _plan(mod, free, reachable, res, ox, oy, seed, opts)


def _sweep_cost(wps):
    if len(wps) < 3:
        return float(len(wps))
    p = np.asarray(wps)
    seg = np.diff(p, axis=0)
    length = float(np.hypot(seg[:, 0], seg[:, 1]).sum())
    head = np.arctan2(seg[:, 1], seg[:, 0])
    dh = np.abs((np.diff(head) + np.pi) % (2 * np.pi) - np.pi)
    return length + 0.3 * int((dh > 0.52).sum())


def _plan(mod, free, reachable, res, ox, oy, seed, opts):
    rows_mode = opts.get('rows', 'cell')
    order_mode = opts.get('order', 'greedy')
    clean_r = opts.get('cleaning_radius', 0.20)
    step = max(1, int(round(max(res, 2 * clean_r * (1 - opts.get('row_overlap', 0.0))) / res)))
    min_seg_cells = max(1, int(round(opts.get('min_segment_len', 0.2) / res)))
    substep = max(1, int(round(opts.get('row_substep_m', 0.4) / res)))
    # how far (cells) a row may sit inside an obstacle-facing edge and still clean it: the meter counts cells
    # beyond the edge_margin band, which starts edge_reach cells outside the planner's center-space edge
    edge_reach = int(opts.get('edge_reach', 3))

    cells = mod._decompose_cells(reachable)
    cells = [c for c in cells if max(len(c), max(b - a + 1 for _, a, b in c)) > step]
    if opts.get('merge'):
        cells = merge_stacked(cells, opts.get('merge_frac', 0.8))

    def cell_mask(cell):
        r0 = cell[0][0]
        c_lo = min(a for _, a, _ in cell)
        c_hi = max(b for _, _, b in cell)
        m = np.zeros((cell[-1][0] - r0 + 1, c_hi - c_lo + 1), dtype=bool)
        for (r, a, b) in cell:
            m[r - r0, a - c_lo:b - c_lo + 1] = True
        return r0, c_lo, m

    masks = [cell_mask(c) for c in cells]

    def build_cell_data(vertical_ok):
        data = []
        for (r0, c_lo, m) in masks:
            h, w = m.shape
            vertical = vertical_ok and h > w
            r1, c_hi = r0 + h - 1, c_lo + w - 1
            corners = []
            for (rr, cc) in ((r0, c_lo), (r0, c_hi), (r1, c_lo), (r1, c_hi)):
                if vertical:
                    corners.append((rr, cc, cc == c_hi, rr == r1))
                else:
                    corners.append((rr, cc, rr == r1, cc == c_hi))
            data.append({'r0': r0, 'c_lo': c_lo, 'm': m, 'vertical': vertical, 'corners': corners})
        return data

    def faces_floor(cd, i, side):
        """True if the cell's major line i's outside neighbour (side -1/+1) is reachable floor."""
        m, r0, c_lo, vertical = cd['m'], cd['r0'], cd['c_lo'], cd['vertical']
        line = m[:, i] if vertical else m[i, :]
        idx = np.where(line)[0]
        if vertical:
            col = c_lo + i + side
            if not (0 <= col < reachable.shape[1]):
                return False
            out = reachable[r0 + idx, col]
        else:
            row = r0 + i + side
            if not (0 <= row < reachable.shape[0]):
                return False
            out = reachable[row, c_lo + idx]
        return bool(out.mean() > 0.5) if out.size else False

    def major_lines(cd):
        m, vertical = cd['m'], cd['vertical']
        h, w = m.shape
        n_major = w if vertical else h
        if rows_mode == 'cell':
            major = list(range(0, n_major, step))
            if major[-1] != n_major - 1:
                major.append(n_major - 1)
            return major
        if rows_mode == 'anchored':
            # passes evenly spaced (at most step apart) between two anchors: an edge that faces an obstacle is its
            # own anchor; an edge that opens onto a neighbouring cell anchors on the cell's outermost lattice line,
            # so neighbours continue each other's spacing across the shared boundary
            base = cd['c_lo'] if vertical else cd['r0']
            phase = int(opts.get('phase', 0))
            lat = [i for i in range(n_major) if (base + i - phase) % step == 0]
            lo_open, hi_open = faces_floor(cd, 0, -1), faces_floor(cd, n_major - 1, +1)
            if not lat:
                return [n_major // 2]
            a = lat[0] if lo_open else 0
            b = lat[-1] if hi_open else n_major - 1
            if b <= a:
                return [a]
            k = -(-(b - a) // step)            # intervals, ceil
            return sorted({a + round(j * (b - a) / k) for j in range(k + 1)})
        # map-wide lattice: absolute index (row or column) % step == 0
        base = cd['c_lo'] if vertical else cd['r0']
        phase = int(opts.get('phase', 0))
        major = [i for i in range(n_major) if (base + i - phase) % step == 0]
        if not major:
            # a strip thinner than the lattice spacing: neighbours' lattice rows on both sides clean it unless an
            # edge faces an obstacle
            if opts.get('thin') == 'skip' and faces_floor(cd, 0, -1) and faces_floor(cd, n_major - 1, +1):
                return []
            return [n_major // 2]
        # an edge that faces no reachable floor needs a row within edge_reach of it
        gap = int(opts.get('edge_gap', edge_reach))    # tolerated uncovered edge strip before adding a row
        if major[0] > gap and not faces_floor(cd, 0, -1):
            major.insert(0, min(edge_reach, major[0] - 1))
        if major[-1] < n_major - 1 - gap and not faces_floor(cd, n_major - 1, +1):
            major.append(max(n_major - 1 - edge_reach, major[-1] + 1))
        return major

    def cell_waypoints(cd, major_last, minor_last):
        m, r0, c_lo, vertical = cd['m'], cd['r0'], cd['c_lo'], cd['vertical']
        major = major_lines(cd)
        if major_last:
            major = major[::-1]
        pts = []
        flip = minor_last
        for i in major:
            minor = np.where(m[:, i] if vertical else m[i, :])[0]
            for run in contiguous_runs(minor):
                a, b = int(run[0]), int(run[-1])
                if b - a + 1 < min_seg_cells:
                    continue
                ks = list(range(a, b + 1, substep))
                if ks[-1] != b:
                    ks.append(b)
                if flip:
                    ks.reverse()
                for k in ks:
                    if vertical:
                        pts.append((ox + (c_lo + i + 0.5) * res, oy + (r0 + k + 0.5) * res))
                    else:
                        pts.append((ox + (c_lo + k + 0.5) * res, oy + (r0 + i + 0.5) * res))
            flip = not flip
        return pts

    cache = {}

    def to_cell(xy):
        return (int((xy[1] - oy) / res), int((xy[0] - ox) / res))

    def build_sweep(cell_data):
        if order_mode == 'opt':
            start = (ox + (seed[1] + 0.5) * res, oy + (seed[0] + 0.5) * res)
            return optimise_order(cell_data, cell_waypoints, reachable, to_cell, start, res,
                                  iters=int(opts.get('iters', 3000)))
        wps = []
        cur = (ox + (seed[1] + 0.5) * res, oy + (seed[0] + 0.5) * res)
        remaining = list(cell_data)
        while remaining:
            best = None
            for ci, cd in enumerate(remaining):
                for (r, c, maj_last, min_last) in cd['corners']:
                    if order_mode == 'greedy':
                        dx = ox + (c + 0.5) * res - cur[0]
                        dy = oy + (r + 0.5) * res - cur[1]
                        d = dx * dx + dy * dy
                    else:
                        d = astar_len(reachable, to_cell(cur), (r, c), cache)
                    if best is None or d < best[0]:
                        best = (d, ci, maj_last, min_last)
            _, ci, maj_last, min_last = best
            cd = remaining.pop(ci)
            pts = cell_waypoints(cd, maj_last, min_last)
            if pts:
                wps.extend(pts)
                cur = pts[-1]
        return wps

    def sweep_cost(wps):
        if len(wps) < 3:
            return float(len(wps))
        p = np.asarray(wps)
        seg = np.diff(p, axis=0)
        length = float(np.hypot(seg[:, 0], seg[:, 1]).sum())
        head = np.arctan2(seg[:, 1], seg[:, 0])
        dh = np.abs((np.diff(head) + np.pi) % (2 * np.pi) - np.pi)
        return length + 0.3 * int((dh > 0.52).sum())

    waypoints = build_sweep(build_cell_data(False))
    mode = 'horizontal'
    if opts.get('long_axis', True):
        cand = build_sweep(build_cell_data(True))
        if sweep_cost(cand) < sweep_cost(waypoints):
            waypoints, mode = cand, 'long-axis'
    return waypoints, f'{len(cells)} cells, {mode}'


def merge_stacked(cells, frac):
    """Merge a cell into the one directly above it when their boundary spans mostly coincide (one interval/row)."""
    cells = [list(c) for c in cells]
    changed = True
    while changed:
        changed = False
        by_last = {}
        for i, c in enumerate(cells):
            by_last.setdefault(c[-1][0], []).append(i)
        for j, c in enumerate(cells):
            r, a, b = c[0]
            for i in by_last.get(r - 1, []):
                if i == j:
                    continue
                _, pa, pb = cells[i][-1]
                ov = min(b, pb) - max(a, pa) + 1
                if ov > 0 and ov >= frac * (b - a + 1) and ov >= frac * (pb - pa + 1):
                    cells[i] = cells[i] + c
                    cells.pop(j)
                    changed = True
                    break
            if changed:
                break
    return cells
