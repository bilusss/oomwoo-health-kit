#!/usr/bin/env bash
# M19: Nav2 bring-up stress test, arms A (Fast DDS defaults) and B (tools/fastdds_service_wait.xml) interleaved:
# inst1 runs A B A B ..., inst2 B A B A ..., N bring-ups each (stock image packages), while inst3 and inst4 run coverage
# runs back to back as background load (the bring-up hangs of M11-M18 happened while another instance was mid-run).
# A first attempt with 3 bring-up loops and no other load (label bu_lowload) kept the host at loadavg ~1.2.
set -u
cd "$(dirname "$0")/.."
N=${N:-150}
OHK_RES_SUB=m19 tools/sim.sh up 4 2>&1 | grep -v Visit
L=/ws/src/oomwoo_health_kit/tools/m12_loop.sh
docker exec -d ohk-sim-3 bash -c "OHK_SKIP_OVERLAY=1 bash $L load_lr living_room reactive 40"
docker exec -d ohk-sim-4 bash -c "OHK_SKIP_OVERLAY=1 bash $L load_tr test_room reactive 40"
sleep 90
K=/ws/src/oomwoo_health_kit/tools/m19_bringup.sh
docker exec -d ohk-sim-1 bash -c "bash $K bu $N AB"
sleep 10
docker exec -d ohk-sim-2 bash -c "bash $K bu $N BA"
echo "$(date -Is) M19 bring-up loops started (N=$N), load on inst3 (living_room) and inst4 (test_room)"
R=results/fullstack/m19
until [ "$(cat $R/1/bu/loop.log $R/2/bu/loop.log 2>/dev/null | grep -c 'loop done')" = 2 ]; do sleep 60; done
echo "$(date -Is) bring-up loops done; stopping the load"
for i in 3 4; do
  docker exec ohk-sim-$i bash -c 'for p in $(pgrep -f "[m]12_loop.sh|[r]un_coverage_|[w]edge_trace.py"); do kill -KILL $p; done; bash /ws/src/oomwoo_health_kit/tools/m11_kill_stack.sh --no-loop' 2>&1 | grep -v Visit
done
echo "$(date -Is) m19 chain done"
