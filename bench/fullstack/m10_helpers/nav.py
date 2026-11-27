import sys, statistics as st
sys.path.insert(0, "bench/fullstack")
import m10d_stats as m
data = m.load("results/fullstack/m10")
T = float(sys.argv[1]) if len(sys.argv) > 1 else 100
for cond in ["E", "G", "I"]:
    rowsout = []
    for si, (_, r, rows) in enumerate(data[cond]):
        if not r["valid"]: continue
        cm = [x for x in rows if x[0] == "cmd"]
        t0 = next(x[2] for x in cm if m.nz(x))
        cm = [x for x in cm if x[2] - t0 <= T]
        # Nav2 burst: consecutive cmds < 0.1 s apart; merge bursts separated by < 0.5 s
        bursts = []; cur = None
        for a, b in zip(cm, cm[1:]):
            if b[2] - a[2] < 0.1:
                if cur and a[2] - cur[1] < 0.5: cur[1] = b[2]
                else:
                    cur = [a[2], b[2]]; bursts.append(cur)
        bursts = [b for b in bursts if b[1] - b[0] > 0.5]
        navt = sum(b[1] - b[0] for b in bursts)
        ratio = [x for x in rows if x[0] == "ratio" and x[2] - t0 <= T]
        rowsout.append((round(ratio[-1][3], 3), len(bursts), round(navt)))
    rowsout.sort()
    print(cond, "(cov@T, nav2 bursts, nav2 s)", rowsout)
