import sys
sys.path.insert(0, "bench/fullstack")
import m10d_stats as m
data = m.load("results/fullstack/m10")
for cond in ["G", "I"]:
    for si, (_, r, rows) in enumerate(data[cond]):
        if not r["valid"]: continue
        cm = [x for x in rows if x[0] == "cmd"]
        t0 = next(x[2] for x in cm if m.nz(x))
        cm = [x for x in cm if x[2] - t0 <= 110]
        bursts = []; cur = None
        for a, b in zip(cm, cm[1:]):
            if b[2] - a[2] < 0.1:
                if cur and a[2] - cur[1] < 0.5: cur[1] = b[2]
                else:
                    cur = [a[2], b[2]]; bursts.append(cur)
        bursts = [(round(b[0] - t0, 1), round(b[1] - b[0], 1)) for b in bursts if b[1] - b[0] > 0.5]
        ratio = [x for x in rows if x[0] == "ratio" and x[2] - t0 <= 100]
        print(cond, si, round(ratio[-1][3], 3), bursts)
