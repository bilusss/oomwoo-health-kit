#!/usr/bin/env bash
# M16: escapes back straight out, then turn in place (branch escape-back-then-turn,
# overlay ohk-overlay-j3). Compared against the M14 jazzy baseline; both executors,
# because the escape is shared.
set -u
cd "$(dirname "$0")/.."
tools/sim.sh down 2>&1 | grep -v Visit
for i in 1 2; do OHK_RES_SUB=m16 OHK_OVERLAY=1 OHK_OVERLAY_VOL=ohk-overlay-j3 tools/sim.sh up $i 2>&1 | grep -v Visit; done
for i in 1 2; do
  o=$(docker exec ohk-sim-$i cat /overlay/.overlay_built)
  echo "$(date -Is) inst$i overlay $o"
  [ "$o" = "${WANT:?}" ] || { echo "overlay mismatch; abort"; exit 1; }
done
K=/ws/src/oomwoo_health_kit/tools/m12_loop.sh
docker exec -d ohk-sim-1 bash -c "bash $K tr_back test_room reactive 6; bash $K lr_back living_room reactive 3; bash $K tr_back_nav2 test_room nav2 3; bash $K lr_back_nav2 living_room nav2 2"
sleep 45
docker exec -d ohk-sim-2 bash -c "K0=7 bash $K tr_back test_room reactive 11; K0=4 bash $K lr_back living_room reactive 6; K0=4 bash $K tr_back_nav2 test_room nav2 6; K0=3 bash $K lr_back_nav2 living_room nav2 4"
echo "$(date -Is) M16 loops started"
R=results/fullstack/m16
until [ "$(cat $R/1/lr_back_nav2/loop.log $R/2/lr_back_nav2/loop.log 2>/dev/null | grep -c 'loop done')" = 2 ]; do sleep 60; done
echo "$(date -Is) m16 chain done"
