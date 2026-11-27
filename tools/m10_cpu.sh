#!/usr/bin/env bash
# M10: planner CPU at 5 Hz vs 20 Hz (cpu_cores_planner), crossed over both instances (inst 1: A then B, inst 2: B then A), 600 sim s each.
set -uo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
export OHK_RES_SUB=m10 OHK_OVERLAY=1 OHK_RUN_STAGGER_S=60
D=results/fullstack/m10/_chains
tools/m9_chain.sh 1 $D/cpu_inst1.txt & p1=$!
sleep 60
tools/m9_chain.sh 2 $D/cpu_inst2.txt & p2=$!
wait $p1 $p2
for i in 1 2; do tail -1 results/fullstack/m10/$i/chain.log; done
python3 - <<'PY'
import json
for i in (1, 2):
    for l in open(f"results/fullstack/m10/{i}/sessions.jsonl"):
        d = json.loads(l)
        if d.get("label") == "m10_cpu":
            print(i, d["task"], "valid" if d.get("valid") else "INVALID", "planner_cores", d.get("cpu_cores_planner"),
                  "container", d.get("cpu_cores_container"), "soft_stops", d.get("soft_stops_n"), "load_end", d.get("loadavg_end"))
PY
