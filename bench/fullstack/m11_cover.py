#!/usr/bin/env python3
"""M11: replay the coverage_meter from a wedge_trace and say where the uncovered floor is.

  python3 bench/fullstack/m11_cover.py [--res results/fullstack/m11] [--png out.png] LABEL [LABEL...]

Replays oomwoo_sim_support's coverage_meter (as launched by coverage_regression.launch.py: cleaning_radius 0.20,
robot_radius 0.1745, edge_margin 0.15, map = the stock living_room map copy in docs/m11/) on the traced ground-truth pose
(10 Hz), checks the result against the run's report.json, then splits the serviceable floor left uncovered at the end by
where it lies relative to the planner's no-go pockets, rebuilt from its log:
  - pockets from held-bumper peel-offs: centred on the blamed waypoint (stock) - "far" when that waypoint was more than the
    pocket radius (0.45 m) from the robot at the peel-off, i.e. the pocket does not even contain the contact (this is where
    the stock planner puts them; for a patched run it only marks where they would have been);
  - pockets from the nav2 wedge escape ("wedge" log lines), centred on their target.
"""

import argparse
import glob
import json
import math
import os
import re
import statistics as st

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
MAP = os.path.join(HERE, "..", "..", "docs", "m11", "living_room.pgm")
RES, OX, OY = 0.05, -2.499, -2.456
CLEAN_R, ROBOT_R, EDGE = 0.20, 0.1745, 0.15
ZONE_R = 0.45
PEEL = re.compile(r"bumper held near waypoint (\d+)")
WEDGE = re.compile(r"wedge.*waypoint (\d+)|waypoint (\d+).*wedge")


def load_map():
    data = open(MAP, "rb").read()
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
    img = np.frombuffer(data[pos + 1:pos + 1 + w * h], dtype=np.uint8).reshape(h, w)[::-1]   # row 0 = origin row
    occ = (255.0 - img) / 255.0
    grid = np.where(occ > 0.65, 100, np.where(occ < 0.196, 0, -1))   # map_server trinary
    return (grid >= 0) & (grid < 50)


def dilate(mask, radius):
    out = mask.copy()
    for _ in range(radius):
        n = out.copy()
        n[1:, :] |= out[:-1, :]
        n[:-1, :] |= out[1:, :]
        n[:, 1:] |= out[:, :-1]
        n[:, :-1] |= out[:, 1:]
        out = n
    return out


def flood(free, start):
    h, w = free.shape
    out = np.zeros_like(free)
    stack = [start]
    out[start] = True
    while stack:
        y, x = stack.pop()
        for dy, dx in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            ny, nx = y + dy, x + dx
            if 0 <= ny < h and 0 <= nx < w and free[ny, nx] and not out[ny, nx]:
                out[ny, nx] = True
                stack.append((ny, nx))
    return out


def nearest_free(free, cx, cy, max_r=20):
    h, w = free.shape
    if 0 <= cy < h and 0 <= cx < w and free[cy, cx]:
        return (cy, cx)
    for r in range(1, max_r):
        y0, y1, x0, x1 = max(0, cy - r), min(h, cy + r + 1), max(0, cx - r), min(w, cx + r + 1)
        sub = free[y0:y1, x0:x1]
        if sub.any():
            ys, xs = np.where(sub)
            return (y0 + int(ys[0]), x0 + int(xs[0]))
    return None


def cell(x, y):
    return int((x - OX) / RES), int((y - OY) / RES)


def replay(trace):
    free = load_map()
    rows = [json.loads(ln) for ln in open(trace)]
    gt = [r for r in rows if r[0] == "gt"]
    cx, cy = cell(gt[0][3], gt[0][4])
    reach = flood(free, nearest_free(free, cx, cy))
    rr, rc, em = round(ROBOT_R / RES), round(CLEAN_R / RES), round(EDGE / RES)
    drivable = reach & ~dilate(~free, max(1, rr))
    serviceable = dilate(drivable, max(1, rc)) & reach & ~dilate(~free, em)
    covered = np.zeros_like(free)
    h, w = free.shape
    ys, xs = np.mgrid[0:h, 0:w]
    last = None
    for r in gt:
        if last is not None and math.hypot(r[3] - last[0], r[4] - last[1]) > 0.5:
            last = (r[3], r[4])
            continue
        last = (r[3], r[4])
        cx, cy = cell(r[3], r[4])
        y0, y1, x0, x1 = max(0, cy - rc), min(h, cy + rc + 1), max(0, cx - rc), min(w, cx + rc + 1)
        disk = (ys[y0:y1, x0:x1] - cy) ** 2 + (xs[y0:y1, x0:x1] - cx) ** 2 <= rc * rc
        covered[y0:y1, x0:x1] |= disk & serviceable[y0:y1, x0:x1]
    plans = [r for r in rows if r[0] == "plan"]
    zones = []
    for r in rows:
        if r[0] != "log" or not r[3].endswith("coverage_planner"):
            continue
        m = PEEL.search(r[5])
        kind = "peel"
        if not m:
            m = WEDGE.search(r[5])
            kind = "wedge"
        if not m:
            continue
        idx = int(next(g for g in m.groups() if g is not None))
        active = [p[3] for p in plans if p[1] <= r[1]]
        if not active or idx >= len(active[-1]):
            continue
        tx, ty = active[-1][idx]
        g = min(gt, key=lambda q: abs(q[1] - r[1]))
        zones.append({"kind": kind, "tx": tx, "ty": ty, "rx": g[3], "ry": g[4], "dist": math.hypot(tx - g[3], ty - g[4])})
    return free, serviceable, covered, zones


def in_zone(mask_shape, zones):
    h, w = mask_shape
    ys, xs = np.mgrid[0:h, 0:w]
    px, py = OX + (xs + 0.5) * RES, OY + (ys + 0.5) * RES
    m = np.zeros(mask_shape, dtype=bool)
    for z in zones:
        m |= (px - z["tx"]) ** 2 + (py - z["ty"]) ** 2 <= ZONE_R ** 2
    return m


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("labels", nargs="+")
    ap.add_argument("--res", default="results/fullstack/m11")
    ap.add_argument("--png")
    a = ap.parse_args()
    out = {}
    for lab in a.labels:
        paths = sorted(glob.glob(f"{a.res}/*/{lab}/run*/trace.jsonl"), key=lambda s: int(re.search(r"run(\d+)", s).group(1)))
        rows = []
        print(f"=== {lab}")
        for p in paths:
            rep_p = os.path.join(os.path.dirname(p), "report.json")
            if not os.path.exists(rep_p):
                continue
            rep = json.load(open(rep_p))
            logp = os.path.join(os.path.dirname(p), "cov.log.1")
            if os.path.exists(logp) and not re.search(r"waypoint \d+/\d+, coverage", open(logp, errors="replace").read()):
                print(f"  {os.path.basename(os.path.dirname(p))}: left out, the planner never reached waypoint 10")
                continue
            free, serv, cov, zones = replay(p)
            unc = serv & ~cov
            far = [z for z in zones if z["dist"] > ZONE_R]
            near = [z for z in zones if z["dist"] <= ZONE_R]
            in_far, in_near = in_zone(unc.shape, far), in_zone(unc.shape, near)
            n_serv = int(serv.sum())
            row = {"run": os.path.basename(os.path.dirname(p)), "report": rep.get("coverage"), "replay": cov.sum() / n_serv,
                   "unc": int(unc.sum()), "unc_far": int((unc & in_far).sum()), "unc_near": int((unc & in_near & ~in_far).sum()),
                   "zones": len(zones), "far": len(far), "eff": rep.get("efficiency_final"), "end": rep.get("end_reason"),
                   "serv": n_serv}
            rows.append(row)
            print(f"  {row['run']:6s} report {row['report']:.4f} replay {row['replay']:.4f}  serviceable {n_serv} cells;"
                  f" uncovered {row['unc']} = in far pockets {row['unc_far']} + in near pockets {row['unc_near']}"
                  f" + elsewhere {row['unc'] - row['unc_far'] - row['unc_near']}  (pockets {row['zones']}, far {row['far']})")
            out.setdefault(lab, []).append((row, serv, cov, zones))
        if rows:
            n = len(rows)
            print(f"  mean coverage report {st.mean(r['report'] for r in rows):.4f}, replay {st.mean(r['replay'] for r in rows):.4f};"
                  f" |replay-report| max {max(abs(r['replay'] - r['report']) for r in rows):.4f}")
            print(f"  uncovered per run {st.mean(r['unc'] for r in rows):.0f} cells, of which in far pockets "
                  f"{st.mean(r['unc_far'] for r in rows):.0f} ({sum(r['unc_far'] for r in rows) / max(1, sum(r['unc'] for r in rows)):.0%}),"
                  f" in near pockets {st.mean(r['unc_near'] for r in rows):.0f}; coverage >= 0.90 in {sum(r['report'] >= 0.9 for r in rows)}/{n}")
    if a.png and out:
        plot(out, a.png)


def plot(out, png):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    cols = 2 if len(out) > 2 else len(out)
    nrows = (len(out) + cols - 1) // cols
    fig, axes = plt.subplots(nrows, cols, figsize=(6.5 * cols, 6.5 * nrows), squeeze=False)
    for ax, (lab, runs) in zip(axes.flat, out.items()):
        serv = runs[0][1]
        miss = np.zeros(serv.shape)
        for _, s, c, _z in runs:
            miss += (s & ~c)
        miss /= len(runs)
        free = load_map()
        ax.imshow(np.where(free, 1.0, 0.55), cmap="gray", origin="lower", vmin=0, vmax=1,
                  extent=[OX, OX + free.shape[1] * RES, OY, OY + free.shape[0] * RES])
        im = ax.imshow(np.ma.masked_where(miss == 0, miss), cmap="Reds", origin="lower", vmin=0, vmax=1, alpha=0.85,
                       extent=[OX, OX + free.shape[1] * RES, OY, OY + free.shape[0] * RES])
        at_robot = "patched" in lab           # the patched planner centres its pockets on the robot
        for _, _s, _c, zones in runs:
            for z in zones:
                far = z["dist"] > ZONE_R and not at_robot
                cx, cy = (z["rx"], z["ry"]) if at_robot else (z["tx"], z["ty"])
                ax.add_patch(plt.Circle((cx, cy), ZONE_R, fill=False, lw=0.6, ls="--" if far else "-",
                                        color="#1b9e77" if not far else "#7570b3", alpha=0.5))
                if far:
                    ax.plot([z["rx"], z["tx"]], [z["ry"], z["ty"]], "-", color="#7570b3", lw=0.5, alpha=0.5)
                ax.plot(z["rx"], z["ry"], "o", ms=2, color="#d95f02")
        ax.set_title(f"{lab}: share of {len(runs)} runs leaving each cell uncovered\n"
                     "circles: no-go pockets (dashed: > 0.45 m from the robot), dots: robot at the peel-off", fontsize=8)
        ax.set_xlim(-2.6, 2.6)
        ax.set_ylim(-2.6, 2.6)
        ax.set_aspect("equal")
        fig.colorbar(im, ax=ax, fraction=0.04)
    fig.tight_layout()
    fig.savefig(png, dpi=130)
    print("wrote", png)


if __name__ == "__main__":
    main()
