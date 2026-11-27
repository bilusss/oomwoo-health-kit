import sys, collections
sys.path.insert(0, "bench/fullstack")
import m10d_stats as m
data = m.load("results/fullstack/m10")
for cond in ["baseline", "D", "E", "F", "G", "H", "I"]:
    out = []
    for si, (_, r, rows) in enumerate(data[cond]):
        if not r["valid"]: continue
        cm = [x for x in rows if x[0] == "cmd"]
        t0 = next(x[2] for x in cm if m.nz(x))
        n = 0; first = None
        for a, b in zip(cm, cm[1:]):
            if a[3] < -0.05 and not m.nz(b) and b[2] - a[2] < 0.08:
                n += 1; first = first or round(a[2] - t0, 1)
        if n: out.append((si, n, first))
    print(cond, out)
