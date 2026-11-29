#!/usr/bin/env python3
"""M11: stock vs patched planner, per executor, from the runs' report.json and planner logs.

  python3 bench/fullstack/m11_ab.py [--res results/fullstack/m11]

Pairs: stock_reactive vs patched_reactive, stock_nav2 vs patched_nav2. Per run: coverage, final efficiency, time to the 90 %
target, end reason, held-bumper peel-offs, sweep skips. Differences of the means with an exact (or 200k-sample Monte-Carlo)
permutation test.
"""

import argparse
import glob
import itertools
import json
import os
import random
import re
import statistics as st

PAIRS = (("stock_reactive", "patched_reactive"), ("stock_nav2", "patched_nav2"))


def runs(res, label):
    out = []
    for d in sorted(glob.glob(f"{res}/*/{label}/run*"), key=lambda s: int(re.search(r"run(\d+)$", s).group(1))):
        rp = os.path.join(d, "report.json")
        if not os.path.exists(rp):
            continue
        rep = json.load(open(rp))
        if not rep.get("measurement_valid", True):
            continue
        log = open(os.path.join(d, "cov.log.1"), errors="replace").read() if os.path.exists(os.path.join(d, "cov.log.1")) else ""
        if not re.search(r"waypoint \d+/\d+, coverage", log):
            # the stack never ran the plan (e.g. Nav2 lifecycle bring-up timed out, navigate_to_pose never came up)
            print(f"  {label}/{os.path.basename(d)}: left out, the planner never reached waypoint 10")
            continue
        out.append({"run": os.path.basename(d), "coverage": rep.get("coverage"), "eff": rep.get("efficiency_final"),
                    "t90": rep.get("time_to_target_s"), "end": rep.get("end_reason"), "pass": bool(rep.get("pass")),
                    "target": bool(rep.get("target_crossed")),
                    "peels": len(re.findall(r"bumper held near waypoint", log)),
                    "skips": len(re.findall(r"waypoint \d+ (?:stuck \([a-z ]+\)|unreachable after \d+ tries); skipping", log))})
    return out


def perm_p(a, b, n_mc=200000, seed=1):
    pooled, k = a + b, len(a)
    obs = abs(st.mean(b) - st.mean(a))
    combos = 1
    for i in range(k):
        combos = combos * (len(pooled) - i) // (i + 1)
    hits = tot = 0
    if combos <= 300000:
        for idx in itertools.combinations(range(len(pooled)), k):
            s = set(idx)
            d = abs(st.mean(pooled[i] for i in range(len(pooled)) if i not in s) - st.mean(pooled[i] for i in s))
            tot += 1
            hits += d >= obs - 1e-12
    else:
        rng = random.Random(seed)
        for _ in range(n_mc):
            rng.shuffle(pooled)
            d = abs(st.mean(pooled[k:]) - st.mean(pooled[:k]))
            tot += 1
            hits += d >= obs - 1e-12
    return hits / tot


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--res", default="results/fullstack/m11")
    ap.add_argument("--pairs", help="A:B[,C:D...] labels to compare instead of the M11 default")
    a = ap.parse_args()
    pairs = [tuple(x.split(":")) for x in a.pairs.split(",")] if a.pairs else PAIRS
    for la, lb in pairs:
        A, B = runs(a.res, la), runs(a.res, lb)
        if not A or not B:
            print(f"{la} {len(A)} runs, {lb} {len(B)} runs: nothing to compare yet")
            continue
        print(f"=== {la} ({len(A)}) vs {lb} ({len(B)})")
        for key in ("coverage", "eff", "peels", "skips"):
            va, vb = [r[key] for r in A if r[key] is not None], [r[key] for r in B if r[key] is not None]
            print(f"  {key:9s} {st.mean(va):7.4f} (median {st.median(va):.4f}, {min(va):.4f}-{max(va):.4f})  ->  "
                  f"{st.mean(vb):7.4f} (median {st.median(vb):.4f}, {min(vb):.4f}-{max(vb):.4f})   p {perm_p(va, vb):.4f}")
        for lab, R in ((la, A), (lb, B)):
            t90 = [r["t90"] for r in R if r["t90"] is not None]
            print(f"  {lab:17s} pass {sum(r['pass'] for r in R)}/{len(R)}, reached 90 % {sum(r['target'] for r in R)}/{len(R)}"
                  f" (time to 90 % median {st.median(t90) if t90 else float('nan'):.0f} s), end reasons "
                  f"{sorted({r['end'] for r in R})}")
            print("    coverage " + " ".join(f"{r['coverage']:.3f}" for r in R))


if __name__ == "__main__":
    main()
