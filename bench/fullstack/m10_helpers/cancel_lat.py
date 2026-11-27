"""Goal-watchdog cancel latency from the copied coverage_planner logs: time from
"waypoint N stuck (no progress); skipping" to "waypoint N unreachable after K tries; skipping" (the cancel coming back as a result).

Run from the kit root: python3 bench/fullstack/m10_helpers/cancel_lat.py
"""
import glob
import re
import statistics as st

LINE = re.compile(r"\[\w+\] \[(\d+\.\d+)\] \[coverage_planner\]: waypoint (\d+) (stuck \(no progress\)|unreachable after \d+ tries); skipping")
lat = []
for f in sorted(glob.glob("results/fullstack/m10/*/planner_logs/*.log")):
    stuck = {}
    for ln in open(f, errors="replace"):
        m = LINE.match(ln)
        if not m:
            continue
        t, wp, what = float(m.group(1)), int(m.group(2)), m.group(3)
        if what.startswith("stuck"):
            stuck[wp] = t
        elif wp in stuck:
            lat.append((t - stuck.pop(wp)) * 1000)
print(f"n {len(lat)}  min {min(lat):.0f} ms  median {st.median(lat):.0f} ms  max {max(lat):.0f} ms")
