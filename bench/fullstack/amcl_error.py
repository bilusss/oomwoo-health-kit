#!/usr/bin/env python3
"""Per run: AMCL position error against ground truth (median, max, seconds above 0.3 m) from a wedge_trace.

  python3 bench/fullstack/amcl_error.py RESDIR LABEL [LABEL...]
"""
import bisect
import glob
import json
import math
import re
import statistics as st
import sys

res = sys.argv[1]
for lab in sys.argv[2:]:
    print(f"=== {lab}")
    for f in sorted(glob.glob(f"{res}/*/{lab}/run*/trace.jsonl"), key=lambda s: int(re.search(r"run(\d+)", s).group(1))):
        gt, am = [], []
        for ln in open(f):
            if ln.startswith('["gt"'):
                gt.append(json.loads(ln))
            elif ln.startswith('["amcl"'):
                am.append(json.loads(ln))
        if not gt or not am:
            continue
        ts = [g[2] for g in gt]
        err, above, last = [], 0.0, None
        for a in am:
            g = gt[min(bisect.bisect_left(ts, a[2]), len(gt) - 1)]
            e = math.hypot(a[3] - g[3], a[4] - g[4])
            err.append(e)
            if e > 0.3 and last is not None:
                above += a[2] - last
            last = a[2]
        rep = {}
        try:
            rep = json.load(open(f.replace("trace.jsonl", "report.json")))
        except Exception:
            pass
        print(f"  {f.split('/')[-4]}/{f.split('/')[-2]:6s} cov {rep.get('coverage', float('nan')):.3f} {rep.get('end_reason', '?'):14s}"
              f" amcl err median {st.median(err):.2f} max {max(err):.2f} m, {above:5.0f} s above 0.3 m")
