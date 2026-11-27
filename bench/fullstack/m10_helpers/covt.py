import sys, statistics as st
sys.path.insert(0, "bench/fullstack")
import m10d_stats as m
data = m.load("results/fullstack/m10")
def at(rows, t):
    rs = [r for r in rows if r[0] == "ratio"]
    nz = [r for r in rows if r[0] == "cmd" and m.nz(r)]
    t0 = nz[0][2]
    v = None
    for r in rs:
        if r[2] - t0 <= t: v = r[3]
        else: break
    return v
def mw(a, b):
    # U for a<b, ties 0.5; returns P(a<b) estimate
    u = sum((x < y) + 0.5 * (x == y) for x in a for y in b)
    return u / (len(a) * len(b))
T = tuple(float(x) for x in sys.argv[1:]) or (100, 200, 300, 400, 500)
res = {}
for cond in [c for c in data if any(r["valid"] for _, r, _ in data[c])]:
    v = [rows for _, r, rows in data[cond] if r["valid"]]
    res[cond] = {t: [at(rows, t) for rows in v] for t in T}
    print(f"{cond:8s}", "  ".join(f"t{t}: {st.median(res[cond][t]):.3f}/{st.mean(res[cond][t]):.3f}" for t in T))
for a, b in [("I", "G"), ("I", "E"), ("I", "H"), ("H", "F"), ("H", "D"), ("G", "E")]:
    print(a, "<", b, " P(a<b) by t:", [round(mw(res[a][t], res[b][t]), 2) for t in T])
