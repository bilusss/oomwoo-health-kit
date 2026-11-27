# Timeline around soft stops of one condition: /cmd_vel rows + planner/nav log lines, times relative to the stop (host monotonic)
import sys, json, re, datetime
sys.path.insert(0, "bench/fullstack")
import m10d_stats as M
cond, nmax = sys.argv[1], int(sys.argv[2])
res = "results/fullstack/m10"
data = M.load(res)
pat = re.compile(r"\[(\d{10}\.\d+)\] \[([a-z_]+)\]: (.{0,110})")
shown = 0
for inst, rec, rows in data[cond]:
    log = []
    for line in open(f"{res}/{inst}/{rec['stack_log']}", errors="replace"):
        m = pat.search(line)
        if m and m.group(2) in ("coverage_planner", "bt_navigator", "controller_server", "planner_server", "behavior_server"):
            log.append((float(m.group(1)), m.group(2), m.group(3)))
    for s in rec.get("soft_stops") or []:
        a = s.get("aggregator_stack_at_event") or {}
        if "drive_supervision" not in (a.get("stale_critical") or []) + (a.get("unhealthy_critical") or []):
            continue
        st = s["standin_stamp_steady_s"]; off = datetime.datetime.fromisoformat(s["wall"]).timestamp() - st
        ev = [(r[1] - st, "cmd", f"vx={r[3]:.3f} wz={r[4]:.3f}") for r in rows if r[0] == "cmd" and -1.2 <= r[1] - st <= 1.2]
        ev += [(r[1] - st, "odom", f"v={r[3]:.3f}") for r in rows if r[0] == "odom" and -0.7 <= r[1] - st <= 0.5][::2]
        ev += [(t - off - st, n, txt) for t, n, txt in log if -1.5 <= t - off - st <= 1.2]
        print(f"=== {cond} inst{inst} {rec['stack_log'][-12:]} stop sim {s['sim_s']:.1f}")
        for t, k, txt in sorted(ev):
            print(f"  {t:+.3f} {k:17s} {txt}")
        shown += 1
        if shown >= nmax: sys.exit()
