#!/usr/bin/env bash
# M10: planner CPU, second try with the host-side probe (bench/fullstack/m10_cpu_probe.py). Same crossed design as tools/m10_cpu.sh (label m10_cpu2).
set -uo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
P=results/fullstack/m10/cpu_probe.jsonl
python3 bench/fullstack/m10_cpu_probe.py $P & probe=$!
tools/m10_cpu.sh
kill $probe
echo "== probe (inst 1 ran 5 Hz then 20 Hz; inst 2 ran 20 Hz then 5 Hz)"
python3 bench/fullstack/m10_cpu_probe.py --report $P
