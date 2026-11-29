#!/usr/bin/env python3
"""M13: does the coverage run stay out of a keepout zone?

  python3 bench/fullstack/m13_keepout.py [--res results/fullstack/m13] LABEL [LABEL...]

The test mask (docs/m13/living_room_keepout.*) forbids one 0.5 m square, x -0.85..-0.35, y 0.65..1.15 (100 cells).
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

X0, X1, Y0, Y1 = -0.85, -0.35, 0.65, 1.15
ROBOT_R = 0.1745


def inside(x, y):
    return X0 <= x <= X1 and Y0 <= y <= Y1


def depth(x, y):
    """How far the robot's disk reaches into the square (m, > 0 = overlap)."""
    dx = max(X0 - x, 0.0, x - X1)
    dy = max(Y0 - y, 0.0, y - Y1)
    if dx == 0 and dy == 0:                      # centre inside: reach = distance to the far edge, at least r
        return ROBOT_R + min(x - X0, X1 - x, y - Y0, Y1 - y)
    return ROBOT_R - math.hypot(dx, dy)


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
            print(f"  {os.path.basename(d):5s} cov {rep.get('coverage', float('nan')):.3f} {rep.get('end_reason', '?'):14s}"
                  f" plan wps in zone {sum(inside(x, y) for x, y in plan):2d};"
                  f" centre in {len(cin):4d} samples (longest {best:5.1f} s);"
                  f" body overlaps {len(body):4d} samples, deepest {max(deep, 0):.2f} m;"
                  f" planner mask {ko[:1] or '-'}, launch forbidden {forb[:1] or '-'};"
                  f" nav2 aborted {log.count('Goal failed') + log.count('aborted')}")


if __name__ == "__main__":
    main()
