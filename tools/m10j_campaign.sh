#!/usr/bin/env bash
# M10j: PR check of the 20 Hz default for the nav2 executor (overlay m10-pr-test 1010e6f = D overlay 94dfe44 + DEFAULT_TICK_HZ 20).
#   inst 1: condition K = nav2 executor at the new default (task coverage_inode): 8 soak sessions x 600 sim s
#   inst 2: condition J = nav2 executor at tick_hz 5 (task coverage_inode_tick5): same
# Requires ohk-sim-1/2 up with OHK_RES_SUB=m10 OHK_OVERLAY=1 and that overlay (checked below).
# Finally runs tools/m10_collect.sh. Usage: nohup tools/m10j_campaign.sh > results/fullstack/m10/campaign_j.log 2>&1 &
set -uo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
export OHK_RES_SUB=m10 OHK_OVERLAY=1 OHK_RUN_STAGGER_S=60
D=results/fullstack/m10/_chains
WANT_OVL=1010e6f4113b4b167b174654dbeffcf9003af274
for i in 1 2; do
  docker ps --format '{{.Names}}' | grep -qx ohk-sim-$i || { echo "$(date -Is) ohk-sim-$i is not running; abort"; exit 2; }
  m="$(docker inspect ohk-sim-$i --format '{{range .Mounts}}{{if eq .Destination "/results"}}{{.Source}}{{end}}{{end}}')"
  [ "$m" = "$PWD/results/fullstack/m10/$i" ] || { echo "$(date -Is) ohk-sim-$i /results is $m, not results/fullstack/m10/$i; abort"; exit 2; }
  o="$(docker exec ohk-sim-$i cat /overlay/.overlay_built)"
  [ "$o" = "$WANT_OVL" ] || { echo "$(date -Is) ohk-sim-$i overlay is $o, not $WANT_OVL; abort"; exit 2; }
done
for i in 1 2; do docker exec ohk-sim-$i pkill -INT -f m10_trace.py; echo "ohk-sim-$i: stopped old trace rc=$?"; done
echo "$(date -Is) overlay: $WANT_OVL on both; /results mounts checked"
tools/m10_trace.sh 1 8000 m10_trace_K
tools/m10_trace.sh 2 8000 m10_trace_J
echo "$(date -Is) starting K/J chains"
tools/m9_chain.sh 1 $D/K.txt & p1=$!
sleep 60
tools/m9_chain.sh 2 $D/J.txt & p2=$!
wait $p1 $p2
for i in 1 2; do docker exec ohk-sim-$i pkill -INT -f m10_trace.py; done   # SIGINT: the tracer ignores SIGTERM
echo "$(date -Is) K/J done: inst1 $(tail -1 results/fullstack/m10/1/chain.log) | inst2 $(tail -1 results/fullstack/m10/2/chain.log)"
tools/m10_collect.sh; echo "$(date -Is) final collect rc=$?"
echo "$(date -Is) m10j campaign done"
