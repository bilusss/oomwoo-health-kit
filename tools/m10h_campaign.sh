#!/usr/bin/env bash
# M10h: hand-off fix + same-tick waypoint advance (option B: the tick that reaches a waypoint acts on the next one; wedge escape zeroes;
# oomwoo-ros2-tools branch m10-sametick-test at 773b573) tested at both rates.
# Requires the overlay built from m10-sametick-test and ohk-sim-1/2 up with OHK_RES_SUB=m10 OHK_OVERLAY=1 (checked below: /results mount
# and overlay commit; M10f's data went to results/fullstack/<i> because the containers had been started without OHK_RES_SUB).
#   inst 1: condition H = 20 Hz + option B (task coverage_reactive_inode_tick20): 10 soak sessions x 600 sim s, then reactive-planner SIGKILL x10
#   inst 2: condition I = 5 Hz + option B (task coverage_reactive_inode):        same
# Finally runs tools/m10_collect.sh. Usage: nohup tools/m10h_campaign.sh > results/fullstack/m10/campaign_h.log 2>&1 &
set -uo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
export OHK_RES_SUB=m10 OHK_OVERLAY=1 OHK_RUN_STAGGER_S=60
D=results/fullstack/m10/_chains
WANT_OVL=773b573a1efb96980cae1425bf2973fa8e349337
for i in 1 2; do
  docker ps --format '{{.Names}}' | grep -qx ohk-sim-$i || { echo "$(date -Is) ohk-sim-$i is not running; abort"; exit 2; }
  m="$(docker inspect ohk-sim-$i --format '{{range .Mounts}}{{if eq .Destination "/results"}}{{.Source}}{{end}}{{end}}')"
  [ "$m" = "$PWD/results/fullstack/m10/$i" ] || { echo "$(date -Is) ohk-sim-$i /results is $m, not results/fullstack/m10/$i; abort"; exit 2; }
  o="$(docker exec ohk-sim-$i cat /overlay/.overlay_built)"
  [ "$o" = "$WANT_OVL" ] || { echo "$(date -Is) ohk-sim-$i overlay is $o, not $WANT_OVL; abort"; exit 2; }
done
for i in 1 2; do docker exec ohk-sim-$i pkill -INT -f m10_trace.py; echo "ohk-sim-$i: stopped old trace rc=$?"; done
echo "$(date -Is) overlay: $WANT_OVL on both; /results mounts checked"
tools/m10_trace.sh 1 12000 m10_trace_H
tools/m10_trace.sh 2 12000 m10_trace_I
echo "$(date -Is) starting H/I chains"
tools/m9_chain.sh 1 $D/H.txt & p1=$!
sleep 60
tools/m9_chain.sh 2 $D/I.txt & p2=$!
wait $p1 $p2
for i in 1 2; do docker exec ohk-sim-$i pkill -INT -f m10_trace.py; done   # SIGINT: the tracer ignores SIGTERM
echo "$(date -Is) H/I done: inst1 $(tail -1 results/fullstack/m10/1/chain.log) | inst2 $(tail -1 results/fullstack/m10/2/chain.log)"
tools/m10_collect.sh; echo "$(date -Is) final collect rc=$?"
echo "$(date -Is) m10h campaign done"
