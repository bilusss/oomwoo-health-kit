#!/usr/bin/env bash
# M18: more runs for the escape-and-reflex PR.
#   inst1: overlay ohk-overlay-j4 (escape-and-reflex 31171fd): tr_both runs 12-22, lr_both runs 7-10
#   inst2: overlay ohk-overlay-j1 (jazzy 7ca8ef5):             lr_reactive runs 7-12, tr_reactive runs 12-15
set -u
cd "$(dirname "$0")/.."
tools/sim.sh down 2>&1 | grep -v Visit
OHK_RES_SUB=m18 OHK_OVERLAY=1 OHK_OVERLAY_VOL=ohk-overlay-j4 tools/sim.sh up 1 2>&1 | grep -v Visit
OHK_RES_SUB=m18 OHK_OVERLAY=1 OHK_OVERLAY_VOL=ohk-overlay-j1 tools/sim.sh up 2 2>&1 | grep -v Visit
o1=$(docker exec ohk-sim-1 cat /overlay/.overlay_built); o2=$(docker exec ohk-sim-2 cat /overlay/.overlay_built)
echo "$(date -Is) inst1 overlay $o1 / inst2 overlay $o2"
[ "$o1" = "${WANT1:?}" ] && [ "$o2" = "${WANT2:?}" ] || { echo "overlay mismatch; abort"; exit 1; }
K=/ws/src/oomwoo_health_kit/tools/m12_loop.sh
docker exec -d ohk-sim-1 bash -c "K0=12 bash $K tr_both test_room reactive 22; K0=7 bash $K lr_both living_room reactive 10"
sleep 45
docker exec -d ohk-sim-2 bash -c "K0=7 bash $K lr_reactive living_room reactive 12; K0=12 bash $K tr_reactive test_room reactive 15"
echo "$(date -Is) M18 loops started"
R=results/fullstack/m18
until [ "$(cat $R/1/lr_both/loop.log $R/2/tr_reactive/loop.log 2>/dev/null | grep -c 'loop done')" = 2 ]; do sleep 60; done
echo "$(date -Is) m18 chain done"
