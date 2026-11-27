#!/usr/bin/env bash
# M10: collect raw records and write results/fullstack/m10/summary.txt. Do not run while a soak is running (reads only; safe), but results are partial until the campaign is done.
set -uo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
R=results/fullstack/m10; P=$R/published
python3 bench/fullstack/collect_m9.py --src $R --out $P
{
  echo "== soak, by task (summarize.py --by-task)"; for f in $P/soak_m10_*.jsonl; do echo "-- $(basename $f)"; python3 bench/fullstack/summarize.py --by-task $f; done   # per file: A2 and E share a task name, one call would merge them
  echo; echo "== fault trials (summarize_faults.py)"; python3 bench/fullstack/summarize_faults.py $P/faults_m10.jsonl --label=m10_A2_faults,m10_B_faults,m10_C_faults,m10_D_faults,m10_E_faults,m10_F_faults,m10_G_faults,m10_H_faults,m10_I_faults
  echo; echo "== command gaps / coverage (m10_stats.py)"; python3 bench/fullstack/m10_stats.py $(ls $R/*/m10_trace_*.jsonl)
  echo; echo "== planner CPU (cpu_cores_by_process, per soak session)"
  python3 - <<'PY'
import glob, json
for f in sorted(glob.glob("results/fullstack/m10/published/soak_m10_*.jsonl")):
    for l in open(f):
        d = json.loads(l)
        c = d.get("cpu_cores_by_process") or {}
        print(d.get("label"), d.get("task"), "valid" if d.get("valid") else "INVALID", "container", d.get("cpu_cores_container"),
              "planner", {k: v for k, v in c.items() if "coverage_pl" in k})
PY
} > $R/summary.txt 2>&1
echo "wrote $R/summary.txt"
