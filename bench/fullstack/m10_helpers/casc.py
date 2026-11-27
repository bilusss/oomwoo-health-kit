import sys
sys.path.insert(0, "bench/fullstack")
import m10d_stats as m
data = m.load("results/fullstack/m10")
for cond in data:
    out = []
    for si, (_, r, rows) in enumerate(data[cond]):
        if not r["valid"]: continue
        cm = [x for x in rows if x[0] == "cmd"]
        t0 = next(x[2] for x in cm if m.nz(x))
        cm = [x for x in cm if 44 <= x[2] - t0 <= 110]
        bursts = []; cur = None
        for a, b in zip(cm, cm[1:]):
            if b[2] - a[2] < 0.1:
                if cur and a[2] - cur[1] < 0.5: cur[1] = b[2]
                else:
                    cur = [a[2], b[2]]; bursts.append(cur)
        short = sum(1 for b in bursts if 0.5 < b[1] - b[0] < 8)
        ratio = [x for x in rows if x[0] == "ratio" and x[2] - t0 <= 100]
        out.append((round(ratio[-1][3], 2), short))
    bad = sum(1 for c, s in out if c < 0.24)
    print(f"{cond:8s} cascade(cov@100<0.24) {bad}/{len(out)}  short-burst counts {sorted(s for _, s in out)}")
