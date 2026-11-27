# Classify drive_supervision stops by the first /cmd_vel after the stop: zero (hand-off), rotate in place (pass-end turn), reverse (escape), forward
import sys, collections, datetime
sys.path.insert(0, "bench/fullstack")
import m10d_stats as M
data = M.load("results/fullstack/m10")
for cond in sys.argv[1:]:
    c = collections.Counter(); silent = collections.Counter()
    for inst, rec, rows in data[cond]:
        cmds = [r for r in rows if r[0] == "cmd"]
        for s in rec.get("soft_stops") or []:
            a = s.get("aggregator_stack_at_event") or {}
            if "drive_supervision" not in (a.get("stale_critical") or []) + (a.get("unhealthy_critical") or []):
                continue
            st = s["standin_stamp_steady_s"]
            prev = [x for x in cmds if x[1] <= st]; nxt = [x for x in cmds if x[1] > st]
            if not prev or not nxt: c["edge"] += 1; continue
            p, n = prev[-1], nxt[0]
            gap = n[1] - p[1]
            kind = ("zero" if not M.nz(n) else "reverse" if n[3] < -0.01 else "rotate" if abs(n[3]) < 0.01 else "forward")
            c[kind] += 1; silent[round(gap / 0.2) - 1] += 1
    print(cond, dict(c), "silent ticks:", dict(sorted(silent.items())))
