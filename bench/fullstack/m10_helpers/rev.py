import sys, statistics as st
sys.path.insert(0, "bench/fullstack")
import m10d_stats as m
data = m.load("results/fullstack/m10")
for cond in ["D", "F", "H", "E", "G", "I"]:
    per = []; first = []
    for _, r, rows in data[cond]:
        if not r["valid"]: continue
        cm = [x for x in rows if x[0] == "cmd"]
        t0 = next(x[2] for x in cm if m.nz(x))
        n = 0; prev = False; ts = []
        for x in cm:
            rv = x[3] < -0.05
            if rv and not prev:
                n += 1; ts.append(round(x[2] - t0))
            prev = rv
        per.append(n); first.append(ts[:4])
    print(cond, "reverse episodes/session", per, "mean", round(st.mean(per), 1))
    print("    first episode times", first[:5])
