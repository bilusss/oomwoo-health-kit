"""M10j: exact permutation test, nav2 executor at 5 Hz (J) vs 20 Hz (K), on the per-session values.

Run from the kit root: python3 bench/fullstack/m10_helpers/jk_perm.py
"""
import itertools
import json
import statistics as st

BASE = "results/fullstack/m10"
recs = [json.loads(l) for i in (1, 2) for l in open(f"{BASE}/{i}/sessions.jsonl")]


def per_session(label, key):
    out = []
    for r in recs:
        if r.get("label") != label or not r.get("valid"):
            continue
        planner = (r.get("goals") or [{}])[0].get("planner") or {}
        out.append(key(r, planner))
    return out


METRICS = {
    "coverage_end": lambda r, p: r.get("coverage_ratio_meter_end") or 0,
    "skipped waypoints (unreachable)": lambda r, p: p.get("unreachable") or 0,
    "by the goal watchdog (stuck)": lambda r, p: p.get("stuck") or 0,
    "nav2 recovery intervals": lambda r, p: r.get("recovery_intervals_n") or 0,
    "soft stops": lambda r, p: r.get("soft_stops_n") or 0,
}

for name, key in METRICS.items():
    a, b = per_session("m10_J_soak", key), per_session("m10_K_soak", key)
    pooled, n = a + b, len(a)
    obs = st.mean(b) - st.mean(a)
    hits = tot = 0
    for idx in itertools.combinations(range(len(pooled)), n):
        s = set(idx)
        d = st.mean(pooled[i] for i in range(len(pooled)) if i not in s) - st.mean(pooled[i] for i in s)
        tot += 1
        hits += abs(d) >= abs(obs) - 1e-12
    print(f"{name:34s} J mean {st.mean(a):.3f}  K mean {st.mean(b):.3f}  diff {obs:+.3f}  p {hits / tot:.2f}  (n {len(a)}+{len(b)})")
