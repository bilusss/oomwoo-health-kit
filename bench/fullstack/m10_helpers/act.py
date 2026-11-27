import sys, statistics as st, collections
sys.path.insert(0, "bench/fullstack")
import m10d_stats as m
data = m.load("results/fullstack/m10")
def cls(v, w):
    if v > 0.25: return "fwd_fast"
    if v > 0.05: return "fwd_slow"
    if v < -0.05: return "reverse"
    if abs(w) > 0.1: return "rotate"
    return "zero"
for cond in ["D", "E", "G", "H", "I"]:
    agg = collections.Counter(); n = 0; vs = []
    for _, r, rows in data[cond]:
        if not r["valid"]: continue
        od = [x for x in rows if x[0] == "odom"]
        t0 = od[0][2]
        for a, b in zip(od, od[1:]):
            if b[2] - t0 > 400: break
            dt = b[2] - a[2]
            if dt > 1.0: continue
            agg[cls(a[3], a[4])] += dt
        n += 1
    tot = sum(agg.values())
    print(f"{cond}: " + "  ".join(f"{k} {agg[k]/tot:.3f}" for k in ["fwd_fast", "fwd_slow", "rotate", "reverse", "zero"]))
