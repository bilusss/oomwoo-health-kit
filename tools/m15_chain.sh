#!/usr/bin/env bash
# M15: after the extra M14 test_room baseline runs, A/B the reactive bumper reflex
# (branch reactive-bumper-reflex, overlay ohk-overlay-j2) against the M14 jazzy baseline.
set -u
cd "$(dirname "$0")/.."
R=results/fullstack/m14
until [ "$(cat $R/1/tr_reactive/loop.log $R/2/tr_reactive/loop.log 2>/dev/null | grep -c 'loop done')" = 3 ]; do sleep 60; done
echo "$(date -Is) M14 extra runs done; recreating containers for M15"
tools/sim.sh down 2>&1 | grep -v Visit
for i in 1 2; do OHK_RES_SUB=m15 OHK_OVERLAY=1 OHK_OVERLAY_VOL=ohk-overlay-j2 tools/sim.sh up $i 2>&1 | grep -v Visit; done
for i in 1 2; do
  o=$(docker exec ohk-sim-$i cat /overlay/.overlay_built)
  echo "$(date -Is) inst$i overlay $o"
  [ "$o" = "${WANT:?}" ] || { echo "overlay mismatch; abort"; exit 1; }
done
K=/ws/src/oomwoo_health_kit/tools/m12_loop.sh
docker exec -d ohk-sim-1 bash -c "bash $K tr_reflex test_room reactive 6; K0=1 bash $K lr_reflex living_room reactive 3"
sleep 45
docker exec -d ohk-sim-2 bash -c "K0=7 bash $K tr_reflex test_room reactive 11; K0=4 bash $K lr_reflex living_room reactive 6"
echo "$(date -Is) M15 loops started"
R=results/fullstack/m15
until [ "$(cat $R/1/lr_reflex/loop.log $R/2/lr_reflex/loop.log 2>/dev/null | grep -c 'loop done')" = 2 ]; do sleep 60; done
echo "$(date -Is) m15 chain done"
