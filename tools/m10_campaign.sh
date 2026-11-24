#!/usr/bin/env bash
# M10 unattended campaign. Condition A (1 soak session, inst 1) is started separately (chain A_inst1.txt); this waits for it, then runs
# B (inst 1: tick 20 Hz) and C (inst 2: 5 Hz, window 0.60 s), each: 10 soak sessions of 600 sim s, then reactive-planner SIGKILL x10 and SIGSTOP x5.
# Usage: nohup tools/m10_campaign.sh > results/fullstack/m10/campaign.log 2>&1 &
set -uo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
export OHK_RES_SUB=m10 OHK_OVERLAY=1 OHK_RUN_STAGGER_S=60
D=results/fullstack/m10/_chains
echo "$(date -Is) waiting for A"
until grep -q "chain done\|chain stopped" results/fullstack/m10/1/chain.log 2>/dev/null; do sleep 20; done
echo "$(date -Is) A finished: $(tail -2 results/fullstack/m10/1/chain.log | tr '\n' ' ')"
tools/m10_trace.sh 1 30000 m10_trace_B
tools/m10_trace.sh 2 30000 m10_trace_C
nohup tools/m9_chain.sh 1 $D/B.txt >/dev/null 2>&1 &
sleep 60
nohup tools/m9_chain.sh 2 $D/C.txt >/dev/null 2>&1 &
wait
echo "$(date -Is) campaign done"
