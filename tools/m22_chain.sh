#!/usr/bin/env bash
# M22: pass lattice v3 (oomwoo-ros2-tools coverage-row-lattice 88f4b3c: the lattice keeps the per-cell plan's cells and
# their order) vs jazzy 7ca8ef5, paired: inst1 overlay ohk-overlay-lat3, inst2 ohk-overlay-j1, same sequence at the same
# time: living_room reactive x10, living_room nav2 x6, test_room reactive x4, test_room nav2 x4 (v3 plans test_room on
# another lattice offset than v2, so test_room is re-run too). Both arms with the M19 Fast DDS profile.
# Summary afterwards: python3 bench/fullstack/m20_lattice_ab.py m22 ; python3 bench/fullstack/contact_map.py m22 lr_reactive
set -u
cd "$(dirname "$0")/.."
LOG=results/fullstack/m22_chain.log
mkdir -p results/fullstack
tools/sim.sh down 2>&1 | grep -v Visit
OHK_RES_SUB=m22 OHK_OVERLAY=1 OHK_OVERLAY_VOL=ohk-overlay-lat3 tools/sim.sh up 1 2>&1 | grep -v Visit
OHK_RES_SUB=m22 OHK_OVERLAY=1 OHK_OVERLAY_VOL=ohk-overlay-j1 tools/sim.sh up 2 2>&1 | grep -v Visit
o1=$(docker exec ohk-sim-1 cat /overlay/.overlay_built); o2=$(docker exec ohk-sim-2 cat /overlay/.overlay_built)
echo "$(date -Is) inst1 overlay $o1 / inst2 overlay $o2" >> $LOG
case "$o1" in 88f4b3c*) ;; *) echo "$(date -Is) inst1 overlay mismatch; abort" >> $LOG; exit 1 ;; esac
case "$o2" in 7ca8ef5*) ;; *) echo "$(date -Is) inst2 overlay mismatch; abort" >> $LOG; exit 1 ;; esac
K=/ws/src/oomwoo_health_kit/tools/m12_loop.sh
X=/ws/src/oomwoo_health_kit/tools/fastdds_service_wait.xml
SEQ="bash $K lr_reactive living_room reactive 10; bash $K lr_nav2 living_room nav2 6; bash $K tr_reactive test_room reactive 4; bash $K tr_nav2 test_room nav2 4"
for i in 1 2; do
  docker exec -d ohk-sim-$i bash -c "export FASTRTPS_DEFAULT_PROFILES_FILE=$X; $SEQ"
  sleep 20
done
echo "$(date -Is) M22 loops started" >> $LOG
R=results/fullstack/m22
until [ "$(cat $R/1/tr_nav2/loop.log $R/2/tr_nav2/loop.log 2>/dev/null | grep -c 'loop done')" = 2 ]; do sleep 60; done
echo "$(date -Is) m22 chain done" >> $LOG
tools/sim.sh down 2>&1 | grep -v Visit
