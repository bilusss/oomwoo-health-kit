import sys, statistics
sys.path.insert(0, "bench/fullstack")
import m10d_stats as m
data = m.load("results/fullstack/m10")
for cond in ["baseline", "B", "D", "E", "F", "G", "H", "I"]:
    v = [(r, rows) for _, r, rows in data[cond] if r["valid"]]
    an = [m.ms.analyse_session(rows) for _, rows in v]
    re = sorted(round(a["ratio_end"], 3) for a in an if a["ratio_end"] is not None)
    t90 = sorted(round(a["t90_after_t0_s"]) for a in an if a["t90_after_t0_s"] is not None)
    cm = sorted(round(r.get("coverage_ratio_meter_end") or 0, 3) for r, _ in v)
    print(f"{cond:8s} ratio_end mean {statistics.mean(re):.3f} {re}\n         t90 {t90}\n         meter_end {cm}")
