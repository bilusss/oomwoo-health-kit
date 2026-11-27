# M10: Nav2 events (stack log) in the 1.5 s before each soak soft stop. Run from results/fullstack/m10: python3 ../../../bench/fullstack/m10_stop_ctx.py
import json, re, glob, collections, datetime, sys
pat = re.compile(r"\[(\d{10}\.\d+)\] \[([a-z_]+)\]: (.{0,60})")
KEYS = ["Received a goal", "Reached the goal", "patience exceeded", "detected collision", "Goal canceled", "Goal succeeded",
        "Begin navigating", "failed to plan", "Failed to create a plan", "Passing new path", "Failed to get result"]
for inst in ("1", "2"):
    for l in open(f"{inst}/sessions.jsonl"):
        d = json.loads(l)
        if not d["label"].endswith("soak"): continue
        ev = []
        for line in open(f"{inst}/{d['stack_log']}", errors="replace"):
            m = pat.search(line)
            if not m: continue
            txt = m.group(3)
            k = next((k for k in KEYS if k.lower() in txt.lower()), None)
            if k: ev.append((float(m.group(1)), m.group(2), k))
        for s in d.get("soft_stops") or []:
            a = (s.get("aggregator_stack_at_event") or {})
            blame = ",".join((a.get("stale_critical") or []) + (a.get("unhealthy_critical") or [])) or a.get("state")
            t = datetime.datetime.fromisoformat(s["wall"]).timestamp()
            near = [f"{e[0]-t:+.2f} {e[2]}" for e in ev if t - 1.5 <= e[0] <= t + 0.2 and e[2] != "Passing new path"]
            print(d["label"].split("_")[1], d["task"][-6:], inst, f"sim {s['sim_s']:.0f}", blame, "|", "; ".join(near) or "-")
