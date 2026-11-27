#!/usr/bin/env bash
# M10d: the transit hand-off fix (zero Twist when a transit goes to Nav2; oomwoo-ros2-tools branch m10-handoff-test) tested at both rates.
# Requires the overlay to be built from m10-handoff-test (tools/sim.sh overlay-build) and ohk-sim-1/2 up with the overlay.
#   inst 1: condition D = 20 Hz + fix (task coverage_reactive_inode_tick20): 10 soak sessions x 600 sim s, then reactive-planner SIGKILL x10
#   inst 2: condition E = 5 Hz + fix  (task coverage_reactive_inode):        same
# Finally runs tools/m10_collect.sh. Usage: nohup tools/m10d_campaign.sh > results/fullstack/m10/campaign_d.log 2>&1 &
set -uo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
export OHK_RES_SUB=m10 OHK_OVERLAY=1 OHK_RUN_STAGGER_S=60
D=results/fullstack/m10/_chains
for i in 1 2; do docker ps --format '{{.Names}}' | grep -qx ohk-sim-$i || { echo "$(date -Is) ohk-sim-$i is not running; abort"; exit 2; }; done
for i in 1 2; do docker exec ohk-sim-$i pkill -f m10_trace.py; echo "ohk-sim-$i: stopped old trace rc=$?"; done
echo "$(date -Is) overlay: $(docker exec ohk-sim-1 cat /overlay/.overlay_built) / $(docker exec ohk-sim-2 cat /overlay/.overlay_built)"
tools/m10_trace.sh 1 12000 m10_trace_D
tools/m10_trace.sh 2 12000 m10_trace_E
echo "$(date -Is) starting D/E chains"
tools/m9_chain.sh 1 $D/D.txt & p1=$!
sleep 60
tools/m9_chain.sh 2 $D/E.txt & p2=$!
wait $p1 $p2
for i in 1 2; do docker exec ohk-sim-$i pkill -f m10_trace.py; done
echo "$(date -Is) D/E done: inst1 $(tail -1 results/fullstack/m10/1/chain.log) | inst2 $(tail -1 results/fullstack/m10/2/chain.log)"
tools/m10_collect.sh; echo "$(date -Is) final collect rc=$?"
echo "$(date -Is) m10d campaign done"
