#!/usr/bin/env bash
# M10b: same-campaign baseline A2 (reactive executor, 5 Hz tick, drive_supervision window 0.30 s), queued after M10.
# Waits for the M10 campaign (pid $1) to exit and for its collect to write summary.txt; snapshots that as summary_m10_only.txt;
# stops the M10 command traces (B/C, 30000 s) so they do not record A2 traffic; then runs per instance:
#   inst 1: 5 soak sessions x 600 sim s + reactive-planner SIGKILL x10;  inst 2: 5 soak sessions x 600 sim s + SIGSTOP x5.
# Finally re-runs tools/m10_collect.sh (all M10 + A2 data) -> results/fullstack/m10/summary.txt.
# Usage: tools/m10b_campaign.sh <m10-campaign-pid> > results/fullstack/m10/campaign_b.log 2>&1
set -uo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
export OHK_RES_SUB=m10 OHK_OVERLAY=1 OHK_RUN_STAGGER_S=60
R=results/fullstack/m10; D=$R/_chains; pid="${1:?m10 campaign pid}"
echo "$(date -Is) waiting for M10 campaign pid $pid"
while kill -0 "$pid" 2>/dev/null; do sleep 60; done
t_end=$(date +%s); echo "$(date -Is) M10 campaign ended"
tools/m10_collect.sh; echo "$(date -Is) M10 collect rc=$?"
cp $R/summary.txt $R/summary_m10_only.txt
for i in 1 2; do docker exec ohk-sim-$i pkill -f m10_trace.py; echo "ohk-sim-$i: stopped M10 trace rc=$?"; done
for i in 1 2; do docker ps --format '{{.Names}}' | grep -qx ohk-sim-$i || { echo "$(date -Is) ohk-sim-$i is not running; abort"; exit 2; }; done
tools/m10_trace.sh 1 12000 m10_trace_A2_1
tools/m10_trace.sh 2 12000 m10_trace_A2_2
echo "$(date -Is) starting A2 chains"
tools/m9_chain.sh 1 $D/A2_inst1.txt & p1=$!
sleep 60
tools/m9_chain.sh 2 $D/A2_inst2.txt & p2=$!
wait $p1 $p2
for i in 1 2; do docker exec ohk-sim-$i pkill -f m10_trace.py; done
echo "$(date -Is) A2 done: inst1 $(tail -1 $R/1/chain.log) | inst2 $(tail -1 $R/2/chain.log)"
tools/m10_collect.sh; echo "$(date -Is) final collect rc=$?"
echo "$(date -Is) m10b campaign done"
