import sys
sys.path.insert(0, "bench/fullstack")
import m10d_stats as m
cond, idx, a, b = sys.argv[1], int(sys.argv[2]), float(sys.argv[3]), float(sys.argv[4])
data = m.load("results/fullstack/m10")
v = [rows for _, r, rows in data[cond] if r["valid"]]
rows = v[idx]
t0 = next(x[2] for x in rows if x[0] == "cmd" and m.nz(x))
last = None
for x in rows:
    t = x[2] - t0
    if t < a or t > b: continue
    if x[0] == "cmd":
        print(f"{t:7.2f} cmd  v {x[3]:+.3f} w {x[4]:+.3f}")
    elif x[0] == "odom" and (last is None or t - last >= 0.5):
        last = t
        print(f"{t:7.2f}      odom v {x[3]:+.3f} w {x[4]:+.3f}")
    elif x[0] == "ratio":
        pass
