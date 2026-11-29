#!/usr/bin/env python3
"""M11: plan geometry and contacts against the living_room map.

  uv run --with numpy python bench/fullstack/m11_geometry.py [--res results/fullstack/m11] [LABEL ...]

1. Plan segments: rebuilds the planner's free mask (map FREE minus a 4-cell Manhattan dilation of occupied|unknown, as
   coverage_planner_node does for robot_radius 0.18 at 0.05 m) and lists the consecutive-waypoint segments of the first
   published plan that leave it. For each: length, share of the line in planner-blocked cells, share inside the
   meter's 3-cell inflation, and share where the robot centre is closer than the true radius (0.1745 m) to an occupied
   cell (distance to the cell's edge, and to its centre).
2. Coverage ceiling: share of the meter's serviceable floor that a 0.20 m cleaning disk can reach from any cell of the
   planner's free mask (connected to the spawn).
3. Contacts vs map: per touched object, how far the recorded contact points are from the nearest non-free map cell,
   and where the robot centre was for contacts more than 8 cm from any.
"""

import argparse
import collections
import glob
import json
import math
import os
import statistics as st
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import m11_cover as C  # noqa: E402

ROBOT_R, PLANNER_INFL, MIN_TRANSIT = 0.1745, 4, 0.7


def grids():
    data = open(C.MAP, "rb").read()
    parts, pos = [], 0
    while len(parts) < 4:
        while data[pos:pos + 1].isspace():
            pos += 1
        if data[pos:pos + 1] == b"#":
            pos = data.index(b"\n", pos) + 1
            continue
        end = pos
        while not data[end:end + 1].isspace():
            end += 1
        parts.append(data[pos:end])
        pos = end
    w, h = int(parts[1]), int(parts[2])
    img = np.frombuffer(data[pos + 1:pos + 1 + w * h], dtype=np.uint8).reshape(h, w)[::-1]
    occ = (255.0 - img) / 255.0
    grid = np.where(occ > 0.65, 100, np.where(occ < 0.196, 0, -1))
    return grid


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("labels", nargs="*", default=["stock_reactive", "stock_nav2"])
    ap.add_argument("--res", default="results/fullstack/m11")
    a = ap.parse_args()
    grid = grids()
    obst, unk = grid >= 65, grid == -1
    mask = (grid == 0) & ~C.dilate(obst | unk, PLANNER_INFL)
    meter_infl = C.dilate(obst | unk, round(ROBOT_R / C.RES))
    oy, ox = np.nonzero(obst)
    ocx, ocy = C.OX + (ox + 0.5) * C.RES, C.OY + (oy + 0.5) * C.RES
    ny, nx = np.nonzero(grid != 0)
    ncx, ncy = C.OX + (nx + 0.5) * C.RES, C.OY + (ny + 0.5) * C.RES

    def d_edge(x, y):
        dx = np.maximum(np.abs(ocx - x) - C.RES / 2, 0)
        dy = np.maximum(np.abs(ocy - y) - C.RES / 2, 0)
        return float(np.sqrt(dx * dx + dy * dy).min())

    def d_centre(x, y):
        return float(np.hypot(ocx - x, ocy - y).min())

    def at(m, x, y):
        cx, cy = C.cell(x, y)
        return bool(m[cy, cx])

    traces = sorted(glob.glob(f"{a.res}/*/{a.labels[0]}/run*/trace.jsonl"))
    plan = next(json.loads(ln)[3] for ln in open(traces[0]) if ln.startswith('["plan"'))
    print(f"== 1. plan segments ({a.labels[0]}, first plan: {len(plan)} waypoints)")
    print(f"   waypoints off the planner mask: {[i for i, p in enumerate(plan) if not at(mask, *p)]}")
    rows = []
    for i in range(len(plan) - 1):
        (x0, y0), (x1, y1) = plan[i], plan[i + 1]
        L = math.hypot(x1 - x0, y1 - y0)
        n = max(2, int(L / 0.005))
        pts = [(x0 + (x1 - x0) * k / n, y0 + (y1 - y0) * k / n) for k in range(n + 1)]
        off = sum(not at(mask, *p) for p in pts) / len(pts)
        if off == 0:
            continue
        rows.append((i, L, off, sum(at(meter_infl, *p) for p in pts) / len(pts),
                     sum(d_edge(*p) < ROBOT_R for p in pts) / len(pts),
                     sum(d_centre(*p) < ROBOT_R for p in pts) / len(pts)))
    short = [r for r in rows if r[1] < MIN_TRANSIT - 1e-9]
    at_limit = [r for r in rows if abs(r[1] - MIN_TRANSIT) < 0.01]
    print(f"   {len(rows)} of {len(plan) - 1} segments leave the mask; {len(short)} shorter than {MIN_TRANSIT} m,"
          f" {len(at_limit)} within 1 cm of it")
    print("   segment            length  in planner-blocked  in meter 3-cell  centre < 0.1745 m from occupied (edge / centre)")
    for i, L, off, mi, de, dc in rows:
        print(f"   wp{i:>3} -> wp{i + 1:<3}     {L:5.2f}  {off:6.0%}             {mi:6.0%}           {de:5.0%} / {dc:4.0%}")

    print("== 2. coverage ceiling")
    free = C.load_map()
    sx, sy = C.cell(0.32, 1.59)
    reach = C.flood(free, C.nearest_free(free, sx, sy))
    rr, rc, em = round(C.ROBOT_R / C.RES), round(C.CLEAN_R / C.RES), round(C.EDGE / C.RES)
    serv = C.dilate(reach & ~C.dilate(~free, max(1, rr)), max(1, rc)) & reach & ~C.dilate(~free, em)
    pl = free & ~C.dilate(~free, PLANNER_INFL)
    pr = C.flood(pl, C.nearest_free(pl, sx, sy))
    h, w = pr.shape
    reachable = np.zeros_like(pr)
    ys, xs = np.nonzero(pr)
    for dy in range(-rc, rc + 1):
        for dx in range(-rc, rc + 1):
            if dx * dx + dy * dy <= rc * rc:
                reachable[np.clip(ys + dy, 0, h - 1), np.clip(xs + dx, 0, w - 1)] = True
    print(f"   serviceable {int(serv.sum())} cells; reachable from the planner mask {(reachable & serv).sum() / serv.sum():.4f}")

    print("== 3. contacts vs map (distance from the contact point to the nearest non-free cell centre)")
    for lab in a.labels:
        dist = collections.defaultdict(list)
        far = collections.defaultdict(list)
        for f in sorted(glob.glob(f"{a.res}/*/{lab}/run*/trace.jsonl")):
            gt = []
            for ln in open(f):
                r = json.loads(ln)
                if r[0] == "gt":
                    gt.append(r)
                elif r[0] == "bump" and r[5] is not None:
                    obj = sorted({nm.split("::")[0] for nm in r[4]})
                    d = float(np.hypot(ncx - r[5], ncy - r[6]).min())
                    for o in obj:
                        dist[o].append(d)
                        if d > 0.08 and gt:
                            far[o].append((r[5], r[6], gt[-1][3], gt[-1][4]))
        print(f"   {lab}")
        for o in sorted(dist, key=lambda k: -len(dist[k])):
            line = f"     {o:28s} rows {len(dist[o]):5d}  median {st.median(dist[o]):.3f} m  >8 cm: {len(far[o])}"
            if far[o]:
                xs_ = [p[0] for p in far[o]]
                line += (f" (contact x {min(xs_):.2f}..{max(xs_):.2f}, y {st.median(p[1] for p in far[o]):.3f};"
                         f" robot y median {st.median(p[3] for p in far[o]):.3f})")
            print(line)


if __name__ == "__main__":
    main()
