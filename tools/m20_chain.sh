#!/usr/bin/env bash
# M20: map-wide pass lattice (oomwoo-ros2-tools coverage-row-lattice 23fe64d) vs jazzy 7ca8ef5, paired:
#   inst1: overlay ohk-overlay-lat, inst2: overlay ohk-overlay-j1, both running the same sequence at the same time
#   (living_room reactive x8, test_room reactive x6, living_room nav2 x5, test_room nav2 x4).
# Both arms run with FASTRTPS_DEFAULT_PROFILES_FILE=tools/fastdds_service_wait.xml (M19) so Nav2 bring-up hangs don't
# eat runs. Starts once the M19 chain is done.
set -u
cd "$(dirname "$0")/.."
until grep -q "m19 chain done" results/fullstack/m19_chain.log 2>/dev/null; do sleep 60; done
tools/sim.sh down 2>&1 | grep -v Visit
OHK_RES_SUB=m20 OHK_OVERLAY=1 OHK_OVERLAY_VOL=ohk-overlay-lat tools/sim.sh up 1 2>&1 | grep -v Visit
OHK_RES_SUB=m20 OHK_OVERLAY=1 OHK_OVERLAY_VOL=ohk-overlay-j1 tools/sim.sh up 2 2>&1 | grep -v Visit
o1=$(docker exec ohk-sim-1 cat /overlay/.overlay_built); o2=$(docker exec ohk-sim-2 cat /overlay/.overlay_built)
echo "$(date -Is) inst1 overlay $o1 / inst2 overlay $o2"
case "$o1" in 23fe64d*) ;; *) echo "inst1 overlay mismatch; abort"; exit 1 ;; esac
case "$o2" in 7ca8ef5*) ;; *) echo "inst2 overlay mismatch; abort"; exit 1 ;; esac
K=/ws/src/oomwoo_health_kit/tools/m12_loop.sh
X=/ws/src/oomwoo_health_kit/tools/fastdds_service_wait.xml
SEQ="bash $K lr_reactive living_room reactive 8; bash $K tr_reactive test_room reactive 6; bash $K lr_nav2 living_room nav2 5; bash $K tr_nav2 test_room nav2 4"
for i in 1 2; do
  docker exec -d ohk-sim-$i bash -c "export FASTRTPS_DEFAULT_PROFILES_FILE=$X; $SEQ"
  sleep 20
done
echo "$(date -Is) M20 loops started"
R=results/fullstack/m20
until [ "$(cat $R/1/tr_nav2/loop.log $R/2/tr_nav2/loop.log 2>/dev/null | grep -c 'loop done')" = 2 ]; do sleep 60; done
echo "$(date -Is) m20 chain done"
