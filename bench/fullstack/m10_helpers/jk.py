import json, statistics as st, sys
sys.path.insert(0, "bench/fullstack")
base = "results/fullstack/m10"
recs = [json.loads(l) for i in (1, 2) for l in open(f"{base}/{i}/sessions.jsonl")]
for c, lab in (("J (nav2, 5 Hz)", "m10_J_soak"), ("K (nav2, 20 Hz default)", "m10_K_soak")):
    rs = [r for r in recs if r.get("label") == lab]
    v = [r for r in rs if r.get("valid")]
    p = lambda r: (r.get("goals") or [{}])[0].get("planner") or {}
    print(c, f"valid {len(v)}/{len(rs)}")
    if not v: continue
    print("  coverage_end", sorted(round(r.get("coverage_ratio_meter_end") or 0, 3) for r in v), "median", round(st.median([r.get("coverage_ratio_meter_end") or 0 for r in v]), 3))
    print("  soft_stops", [r.get("soft_stops_n") for r in v], "distance m", [round(r.get("distance_m") or 0) for r in v])
    print("  planner last_wp", [p(r).get("last_waypoint") for r in v], "stuck", [p(r).get("stuck") for r in v], "unreach", [p(r).get("unreachable") for r in v], "complete", [p(r).get("complete") for r in v])
    print("  recov", [r.get("recovery_intervals_n") for r in v], "hb_gaps>0.2", [r.get("hb_gaps_over_200ms") for r in v])
    print("  blame", [[(s.get("aggregator_stack_at_event") or {}).get("stale_critical") for s in (r.get("soft_stops") or [])] for r in v])
