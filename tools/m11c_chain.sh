#!/usr/bin/env bash
# M11 C: after the B chain, rerun reactive with the straight-segment fix (overlay ohk-overlay-m11b), 6 runs per instance.
# sim.sh up keeps a container whose overlay label already matches, so the containers are removed first.
set -u
cd "$(dirname "$0")/.."
WANT=${WANT_OVL:?WANT_OVL=<overlay sha>}
until grep -q "m11b chain done" results/fullstack/m11/chain_b.log 2>/dev/null; do sleep 30; done
echo "$(date -Is) B done; recreating both containers with ohk-overlay-m11b"
tools/sim.sh down 2>&1 | grep -v Visit
OHK_RES_SUB=m11 OHK_OVERLAY=1 OHK_OVERLAY_VOL=ohk-overlay-m11b tools/sim.sh up 2 2>&1 | grep -v Visit
for i in 1 2; do
  o=$(docker exec ohk-sim-$i cat /overlay/.overlay_built 2>/dev/null || echo none)
  [ "$o" = "$WANT" ] || { echo "$(date -Is) inst $i overlay is $o, not $WANT; abort"; exit 1; }
done
docker exec -d ohk-sim-1 bash /ws/src/oomwoo_health_kit/tools/m11_loop.sh fixB_reactive reactive 6
sleep 60
docker exec -d ohk-sim-2 bash /ws/src/oomwoo_health_kit/tools/m11_loop.sh fixB_reactive reactive 6
echo "$(date -Is) started fixB_reactive x6 on both instances"
until grep -q "loop done" results/fullstack/m11/1/fixB_reactive/loop.log 2>/dev/null \
   && grep -q "loop done" results/fullstack/m11/2/fixB_reactive/loop.log 2>/dev/null; do sleep 60; done
echo "$(date -Is) m11c chain done"
