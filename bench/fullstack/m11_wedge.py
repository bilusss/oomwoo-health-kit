#!/usr/bin/env python3
"""M11: where does the robot get stuck in living_room? Reads results/fullstack/m11/<i>/<label>/run*/trace.jsonl (wedge_trace.py).

  python3 bench/fullstack/m11_wedge.py [--res results/fullstack/m11] [--png out.png] LABEL [LABEL...]

Per run: contact episodes (bumper rows < 1 s apart), immobile episodes (planner running, ground truth moved < 5 cm in 4 s
although /cmd_vel was non-zero), skipped waypoints (planner log), Nav2 failure lines. Then clusters across runs (contact and
immobile episodes within 0.35 m of each other) and, for each cluster, how many runs hit it, the objects touched, the time lost.
"""

import argparse
import collections
import glob
import json
import math
import os
import re
import statistics as st

SKIP = re.compile(r"waypoint (\d+) (stuck \(reactive\)|stuck \(no progress\)|timed out|unreachable after \d+ tries); skipping")
PEEL = re.compile(r"bumper held near waypoint (\d+)")
NAV2_FAIL = ("collision ahead", "Collision Ahead", "patience exceeded", "Failed to make progress", "failed to create plan",
             "Failed to create plan", "No valid trajectories", "aborted")


def load(path):
    rows = collections.defaultdict(list)
    for ln in open(path):
        try:
            r = json.loads(ln)
        except ValueError:
            continue
        rows[r[0]].append(r)
    return rows


def nearest(rows, t):
    """Row of `rows` (sorted by t) closest in time to t."""
    lo, hi = 0, len(rows) - 1
    if hi < 0:
        return None
    while lo < hi:
        mid = (lo + hi) // 2
        if rows[mid][1] < t:
            lo = mid + 1
        else:
            hi = mid
    best = rows[lo]
    if lo > 0 and abs(rows[lo - 1][1] - t) < abs(best[1] - t):
        best = rows[lo - 1]
    return best


def episodes(ts, gap):
    out = []
    for t in ts:
        if out and t - out[-1][1] <= gap:
            out[-1][1] = t
        else:
            out.append([t, t])
    return out


def analyse_run(path):
    R = load(path)
    gt = R["gt"]
    if not gt:
        return None
    plans = R["plan"]                          # the sweep plan first, then each gap-fill pass's plan
    plan = max((r[3] for r in plans), key=len) if plans else []
    logs = R["log"]
    planner = [r for r in logs if r[3].endswith("coverage_planner")]
    t_plan = next((r[1] for r in planner if "coverage plan:" in r[5]), gt[0][1])
    t_end = next((r[1] for r in planner if "coverage complete" in r[5]), gt[-1][1])
    sim0 = nearest(gt, t_plan)[2]
    run = {"path": path, "plan_n": len(plan), "plan": plan, "t_plan": t_plan, "sim0": sim0,
           "sim_end": nearest(gt, t_end)[2] - sim0, "complete": any("coverage complete" in r[5] for r in planner)}
    # contact episodes
    bumps = [r for r in R["bump"] if t_plan <= r[1] <= t_end]
    eps = []
    for a, b in episodes([r[1] for r in bumps], 1.0):
        inside = [r for r in bumps if a <= r[1] <= b]
        names = collections.Counter(n for r in inside for n in r[4])
        g = nearest(gt, a)
        pts = [(r[5], r[6], r[7] if len(r) > 7 else None) for r in inside if r[5] is not None]
        cx = st.median(p[0] for p in pts) if pts else None
        cy = st.median(p[1] for p in pts) if pts else None
        zs = [p[2] for p in pts if p[2] is not None]
        eps.append({"t": a, "sim": g[2] - sim0, "dur": b - a, "x": g[3], "y": g[4], "yaw": g[5], "cx": cx, "cy": cy,
                    "cz": st.median(zs) if zs else None,
                    "objects": [n for n, _ in names.most_common(3)], "sides": "".join(sorted({r[3] for r in inside}))})
    run["contacts"] = eps
    # immobile while commanded: 4 s windows stepped by 1 s
    cmds = [r for r in R["cmd"] if t_plan <= r[1] <= t_end]
    imm_t = []
    i = 0
    for k, g in enumerate(gt):
        if not t_plan <= g[1] <= t_end - 4:
            continue
        while i < len(gt) and gt[i][1] < g[1] + 4:
            i += 1
        if i >= len(gt):
            break
        g2 = gt[i]
        if math.hypot(g2[3] - g[3], g2[4] - g[4]) >= 0.05:
            continue
        win = [c for c in cmds if g[1] <= c[1] <= g2[1]]
        if win and any(abs(c[3]) > 0.02 for c in win):
            imm_t.append(g[1])
    imm = []
    for a, b in episodes(imm_t, 1.5):
        g = nearest(gt, a)
        imm.append({"t": a, "sim": g[2] - sim0, "dur": b - a + 4, "x": g[3], "y": g[4]})
    run["immobile"] = imm
    # planner events
    run["skips"], run["peels"] = [], []
    for r in planner:
        m = SKIP.search(r[5])
        if m:
            idx = int(m.group(1))
            active = [p[3] for p in plans if p[1] <= r[1]]      # the plan in force when the skip was logged
            cur = active[-1] if active else plan
            xy = cur[idx] if idx < len(cur) else (None, None)
            g = nearest(gt, r[1])
            run["skips"].append({"sim": g[2] - sim0, "wp": idx, "why": m.group(2).split(" (")[0].split(" after")[0],
                                 "wx": xy[0], "wy": xy[1], "x": g[3], "y": g[4], "gapfill": len(cur) != len(plan)})
        m = PEEL.search(r[5])
        if m:
            g = nearest(gt, r[1])
            idx = int(m.group(1))
            active = [p[3] for p in plans if p[1] <= r[1]]
            cur = active[-1] if active else plan
            tx, ty = cur[idx] if idx < len(cur) else (None, None)
            run["peels"].append({"sim": g[2] - sim0, "wp": idx, "x": g[3], "y": g[4], "tx": tx, "ty": ty,
                                 "dist": math.hypot(tx - g[3], ty - g[4]) if tx is not None else None,
                                 "gapfill": len(cur) != len(plan)})
    run["nav2_fail"] = [(nearest(gt, r[1])[2] - sim0, r[3], r[5][:120]) for r in logs
                        if not r[3].endswith("coverage_planner") and any(k in r[5] for k in NAV2_FAIL)]
    run["meter"] = [r for r in logs if r[3].endswith("coverage_meter") and "COVERAGE" in r[5]][-1:]
    rep = os.path.join(os.path.dirname(path), "report.json")
    run["report"] = json.load(open(rep)) if os.path.exists(rep) else {}
    return run


def cluster(points, radius):
    """Greedy single-link clustering of dicts with x, y."""
    cl = []
    for p in sorted(points, key=lambda p: (p["x"], p["y"])):
        for c in cl:
            if any(math.hypot(p["x"] - q["x"], p["y"] - q["y"]) <= radius for q in c):
                c.append(p)
                break
        else:
            cl.append([p])
    merged = True
    while merged:
        merged = False
        for i in range(len(cl)):
            for j in range(i + 1, len(cl)):
                if any(math.hypot(p["x"] - q["x"], p["y"] - q["y"]) <= radius for p in cl[i] for q in cl[j]):
                    cl[i] += cl.pop(j)
                    merged = True
                    break
            if merged:
                break
    return cl


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("labels", nargs="+")
    ap.add_argument("--res", default="results/fullstack/m11")
    ap.add_argument("--radius", type=float, default=0.35)
    ap.add_argument("--png")
    ap.add_argument("--json")
    a = ap.parse_args()
    allruns = {}
    for lab in a.labels:
        runs = []
        for p in sorted(glob.glob(f"{a.res}/*/{lab}/run*/trace.jsonl"), key=lambda s: int(re.search(r"run(\d+)", s).group(1))):
            r = analyse_run(p)
            if r:
                r["run"] = os.path.relpath(os.path.dirname(p), a.res)
                runs.append(r)
        allruns[lab] = runs
        print(f"=== {lab}: {len(runs)} runs")
        plans = {tuple(map(tuple, r["plan"])) for r in runs}
        print(f"  distinct plans: {len(plans)} (waypoints {sorted({r['plan_n'] for r in runs})})")
        for r in runs:
            rep = r["report"]
            print(f"  {r['run']:22s} cov {rep.get('coverage', float('nan')):.3f} eff {rep.get('efficiency_final', float('nan')) or float('nan'):.3f}"
                  f" end {rep.get('end_reason', '?'):14s} complete {r['complete']!s:5s} sweep {r['sim_end']:6.0f} s"
                  f" contacts {len(r['contacts']):3d} ({sum(e['dur'] for e in r['contacts']):5.1f} s)"
                  f" immobile {len(r['immobile']):2d} ({sum(e['dur'] for e in r['immobile']):5.1f} s)"
                  f" skips {len(r['skips']):2d} peels {len(r['peels']):2d} nav2-fail lines {len(r['nav2_fail']):3d}")
        n = len(runs)
        pts = [dict(e, kind="contact", run=r["run"]) for r in runs for e in r["contacts"]]
        pts += [dict(e, kind="immobile", run=r["run"]) for r in runs for e in r["immobile"]]
        occ = map_obstacles()
        cls = cluster(pts, a.radius)
        cls.sort(key=lambda c: (-len({p["run"] for p in c}), -sum(p["dur"] for p in c)))
        print(f"  clusters of contact/immobile episodes within {a.radius} m (top 15 by runs hit):")
        for c in cls[:15]:
            runs_hit = {p["run"] for p in c}
            con = [p for p in c if p["kind"] == "contact"]
            imm = [p for p in c if p["kind"] == "immobile"]
            objs = collections.Counter(o.split("::")[0] for p in con for o in p["objects"][:1])
            print(f"   ({st.mean(p['x'] for p in c):+.2f}, {st.mean(p['y'] for p in c):+.2f})  runs {len(runs_hit)}/{n}"
                  f"  contacts {len(con)} ({sum(p['dur'] for p in con):.1f} s)  immobile {len(imm)} ({sum(p['dur'] for p in imm):.1f} s)"
                  f"  first sim s {sorted(round(p['sim']) for p in c)[:6]}  objects {dict(objs.most_common(3))}")
            cd = [map_dist(occ, p["cx"], p["cy"]) for p in con if p.get("cx") is not None]
            cz = [p["cz"] for p in con if p.get("cz") is not None]
            if cd:
                print(f"      contact point to the nearest map obstacle: median {st.median(cd):.2f} m (max {max(cd):.2f})"
                      + (f"; contact height median {st.median(cz):.3f} m" if cz else ""))
        sk = collections.defaultdict(list)
        for r in runs:
            for s in r["skips"]:
                if not s["gapfill"]:               # gap-fill indices refer to small per-pass plans
                    sk[s["wp"]].append(s)
        pe = [p for r in runs for p in r["peels"] if p["dist"] is not None]
        if pe:
            far = [p for p in pe if p["dist"] > 0.45]
            print(f"  held-bumper peel-offs: {len(pe)} ({len(pe) / max(1, n):.1f}/run); robot-to-blamed-waypoint distance median "
                  f"{st.median(p['dist'] for p in pe):.2f} m, > 0.45 m (the no-go radius) in {len(far)}")
        print("  skipped sweep waypoints (count, reasons, waypoint xy; gap-fill skips left out):")
        for wp, ss in sorted(sk.items(), key=lambda kv: -len({s_["sim"] for s_ in kv[1]})):
            rs = collections.Counter(s["why"] for s in ss)
            print(f"   wp {wp:3d} x{len(ss):2d} {dict(rs)}  at ({ss[0]['wx']}, {ss[0]['wy']})  robot at ({st.mean(s['x'] for s in ss):+.2f}, {st.mean(s['y'] for s in ss):+.2f})")
    if a.json:
        json.dump({k: [{kk: vv for kk, vv in r.items() if kk != "plan"} for r in v] for k, v in allruns.items()}, open(a.json, "w"))
    if a.png:
        plot(allruns, a.png)


def plot(allruns, png):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    import numpy as np
    here = os.path.dirname(os.path.abspath(__file__))
    mp = os.path.join(here, "..", "..", "docs", "m11", "living_room.pgm")
    fig, axes = plt.subplots(1, len(allruns), figsize=(6.5 * len(allruns), 6.5), squeeze=False)
    for ax, (lab, runs) in zip(axes[0], allruns.items()):
        if os.path.exists(mp):
            img, (ox, oy, res) = read_pgm(mp)
            h, w = img.shape
            ax.imshow(img, cmap="gray", origin="upper", extent=[ox, ox + w * res, oy, oy + h * res], vmin=0, vmax=255)
        if runs and runs[0]["plan"]:
            p = np.array(runs[0]["plan"])
            ax.plot(p[:, 0], p[:, 1], "-", color="#9bb", lw=0.6, zorder=1)
        for r in runs:
            for e in r["contacts"]:
                ax.plot(e["x"], e["y"], "o", ms=3 + min(8, e["dur"]), mfc="none", mec="#d95f02", alpha=0.6, zorder=3)
            for e in r["immobile"]:
                ax.plot(e["x"], e["y"], "s", ms=4 + min(10, e["dur"] / 2), mfc="#7570b3", mec="none", alpha=0.5, zorder=2)
            for s in r["skips"]:
                if s["wx"] is not None:
                    ax.plot(s["wx"], s["wy"], "x", color="#e7298a", ms=6, zorder=4)
        ax.set_title(f"{lab} ({len(runs)} runs): o contact, ■ immobile, x skipped wp", fontsize=9)
        ax.set_aspect("equal")
        ax.set_xlim(-2.6, 2.6)
        ax.set_ylim(-2.6, 2.6)
    fig.tight_layout()
    fig.savefig(png, dpi=130)
    print("wrote", png)


def map_obstacles():
    """(x, y) centres of the occupied and unknown cells of the stock map copy in docs/m11/."""
    here = os.path.dirname(os.path.abspath(__file__))
    mp = os.path.join(here, "..", "..", "docs", "m11", "living_room.pgm")
    if not os.path.exists(mp):
        return []
    img, (ox, oy, res) = read_pgm(mp)
    h = img.shape[0]
    return [(ox + (c + 0.5) * res, oy + (h - 1 - r + 0.5) * res) for r, c in zip(*((img < 250).nonzero()))]


def map_dist(occ, x, y):
    return min(math.hypot(x - ox, y - oy) for ox, oy in occ) if occ else float("nan")


def read_pgm(path):
    import numpy as np
    meta = os.path.splitext(path)[0] + ".yaml"
    res, ox, oy = 0.05, -2.499, -2.456
    if os.path.exists(meta):
        for ln in open(meta):
            if ln.startswith("resolution"):
                res = float(ln.split(":")[1])
            if ln.startswith("origin"):
                ox, oy = [float(v) for v in ln.split("[")[1].split(",")[:2]]
    data = open(path, "rb").read()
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
    img = np.frombuffer(data[pos + 1:pos + 1 + w * h], dtype=np.uint8).reshape(h, w)
    return img, (ox, oy, res)


if __name__ == "__main__":
    main()
