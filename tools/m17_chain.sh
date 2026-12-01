#!/usr/bin/env bash
# M17: escape back-then-turn + reactive bumper reflex (branch escape-and-reflex,
# overlay ohk-overlay-j4). Reactive only: the reflex is reactive-only, and M16 covered nav2.
set -u
cd "$(dirname "$0")/.."
tools/sim.sh down 2>&1 | grep -v Visit
for i in 1 2; do OHK_RES_SUB=m17 OHK_OVERLAY=1 OHK_OVERLAY_VOL=ohk-overlay-j4 tools/sim.sh up $i 2>&1 | grep -v Visit; done
for i in 1 2; do
  o=$(docker exec ohk-sim-$i cat /overlay/.overlay_built)
  echo "$(date -Is) inst$i overlay $o"
  [ "$o" = "${WANT:?}" ] || { echo "overlay mismatch; abort"; exit 1; }
done
K=/ws/src/oomwoo_health_kit/tools/m12_loop.sh
docker exec -d ohk-sim-1 bash -c "bash $K tr_both test_room reactive 6; bash $K lr_both living_room reactive 3"
sleep 45
docker exec -d ohk-sim-2 bash -c "K0=7 bash $K tr_both test_room reactive 11; K0=4 bash $K lr_both living_room reactive 6"
echo "$(date -Is) M17 loops started"
R=results/fullstack/m17
until [ "$(cat $R/1/lr_both/loop.log $R/2/lr_both/loop.log 2>/dev/null | grep -c 'loop done')" = 2 ]; do sleep 60; done
echo "$(date -Is) m17 chain done"
