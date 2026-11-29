#!/usr/bin/env python3
"""M13: does the coverage run stay out of a keepout zone?

  python3 bench/fullstack/m13_keepout.py [--res results/fullstack/m13] LABEL [LABEL...]

The test mask (docs/m13/living_room_keepout.*) forbids one 0.5 m square of 100 cells (exact bounds are read from the
PGM: x -0.849..-0.349, y 0.644..1.144).
Per run, from the recorder trace (ground-truth pose, 10 Hz, only after the planner started its plan):
  - centre in: samples with the robot centre inside the square, and the longest stay (s);
  - body in:   samples with the robot's disk (r 0.1745 m) overlapping it, and the deepest reach into it (m);
  - plan wps:  waypoints of the first plan inside the square;
  - the planner's own log: does it report the mask ("keepout mask: N no-go cells"), and the Nav2 goal failures.
"""

import argparse
import glob
import json
import math
import os
import re

ROBOT_R = 0.1745
RES, OX, OY = 0.05, -2.499, -2.456
MASK = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "docs", "m13", "living_room_keepout.pgm")


def _forbidden_cells():
    """Forbidden cells of the mask PGM as (x0, y0) lower-left corners in metres (exact cell bounds)."""
    data = open(MASK, "rb").read()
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
    pix = data[pos + 1:pos + 1 + w * h]
    cells = []
    for row in range(h):
        for col in range(w):
            if pix[row * w + col] == 0:
                cells.append((OX + col * RES, OY + (h - 1 - row) * RES))
    return cells


CELLS = _forbidden_cells()
X0 = min(c[0] for c in CELLS)
X1 = max(c[0] for c in CELLS) + RES
Y0 = min(c[1] for c in CELLS)
Y1 = max(c[1] for c in CELLS) + RES


def inside(x, y):
    return any(cx <= x < cx + RES and cy <= y < cy + RES for cx, cy in CELLS)


def depth(x, y):
    """How far the robot's disk reaches over a forbidden cell (m, > 0 = overlap; >= r when the centre is inside)."""
    d = min(math.hypot(max(cx - x, 0.0, x - cx - RES), max(cy - y, 0.0, y - cy - RES)) for cx, cy in CELLS)
    if d > 0:
        return ROBOT_R - d
    return ROBOT_R + min(x - X0, X1 - x, y - Y0, Y1 - y)    # centre inside the (rectangular) zone


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("labels", nargs="+")
    ap.add_argument("--res", default="results/fullstack/m13")
    a = ap.parse_args()
    for lab in a.labels:
        print(f"=== {lab}")
        for d in sorted(glob.glob(f"{a.res}/*/{lab}/run*"), key=lambda s: int(re.search(r"run(\d+)$", s).group(1))):
            tp = os.path.join(d, "trace.jsonl")
            if not os.path.exists(tp):
                continue
            rows = [json.loads(ln) for ln in open(tp)]
            log = open(os.path.join(d, "cov.log.1"), errors="replace").read() if os.path.exists(os.path.join(d, "cov.log.1")) else ""
            t0 = next((r[2] for r in rows if r[0] == "log" and r[3].endswith("coverage_planner")
                       and "coverage plan:" in r[5]), None)
            plan = next((r[3] for r in rows if r[0] == "plan"), [])
            gt = [r for r in rows if r[0] == "gt" and t0 is not None and r[2] >= t0]
            cin = [r for r in gt if inside(r[3], r[4])]
            body = [r for r in gt if depth(r[3], r[4]) > 0]
            deep = max((depth(r[3], r[4]) for r in gt), default=0.0)
            stay = best = 0.0
            last = None
            for r in gt:
                if inside(r[3], r[4]):
                    stay = stay + (r[2] - last if last is not None else 0.0)
                    best = max(best, stay)
                else:
                    stay = 0.0
                last = r[2]
            ko = re.findall(r"keepout mask: (\d+) no-go cells", log)
            forb = re.findall(r"KEEP_OUT_SIM_ONLY: (\d+) forbidden cells", log)
            rep = {}
            if os.path.exists(os.path.join(d, "report.json")):
                rep = json.load(open(os.path.join(d, "report.json")))
            print(f"  inst {os.path.basename(os.path.dirname(os.path.dirname(d)))} {os.path.basename(d):5s} cov {rep.get('coverage', float('nan')):.3f} {rep.get('end_reason', '?'):14s}"
                  f" plan wps in zone {sum(inside(x, y) for x, y in plan):2d};"
                  f" centre in {len(cin):4d} samples (longest {best:5.1f} s);"
                  f" body overlaps {len(body):4d} samples, deepest {max(deep, 0):.2f} m;"
                  f" planner mask {ko[:1] or '-'}, launch forbidden {forb[:1] or '-'};"
                  f" nav2 aborted {log.count('Goal failed') + log.count('aborted')}")


if __name__ == "__main__":
    main()
