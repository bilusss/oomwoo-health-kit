#!/usr/bin/env bash
# M22b: pass lattice v3 WITH 10 % pass overlap (oomwoo-ros2-tools coverage-row-lattice 0fae257, overlay
# ohk-overlay-lat4, launch arg row_overlap:=0.1 = the planner's own default) vs jazzy 7ca8ef5 as the regression runs it
# (overlay ohk-overlay-j1, row_overlap 0.0), paired, same sequence at the same time: living_room reactive x10, living_room
# nav2 x6, test_room reactive x4, test_room nav2 x4. Replaces M22 (stopped after 3 runs per arm: v3 at overlap 0.0
# ended its sweep at 83-86 % with seams, jazzy ~88 %; those runs are in results/fullstack/m22_ov0).
# At the end it appends 'm22 chain done' to m22_chain.log, which M23 waits for.
# Summary afterwards: python3 bench/fullstack/m20_lattice_ab.py m22 ; python3 bench/fullstack/contact_map.py m22 lr_reactive
set -u
cd "$(dirname "$0")/.."
LOG=results/fullstack/m22_chain.log
tools/sim.sh down 2>&1 | grep -v Visit
OHK_RES_SUB=m22 OHK_OVERLAY=1 OHK_OVERLAY_VOL=ohk-overlay-lat4 tools/sim.sh up 1 2>&1 | grep -v Visit
OHK_RES_SUB=m22 OHK_OVERLAY=1 OHK_OVERLAY_VOL=ohk-overlay-j1 tools/sim.sh up 2 2>&1 | grep -v Visit
o1=$(docker exec ohk-sim-1 cat /overlay/.overlay_built); o2=$(docker exec ohk-sim-2 cat /overlay/.overlay_built)
echo "$(date -Is) M22b: inst1 overlay $o1 / inst2 overlay $o2" >> $LOG
case "$o1" in 0fae257*) ;; *) echo "$(date -Is) inst1 overlay mismatch; abort" >> $LOG; exit 1 ;; esac
case "$o2" in 7ca8ef5*) ;; *) echo "$(date -Is) inst2 overlay mismatch; abort" >> $LOG; exit 1 ;; esac
K=/ws/src/oomwoo_health_kit/tools/m12_loop.sh
X=/ws/src/oomwoo_health_kit/tools/fastdds_service_wait.xml
for i in 1 2; do
  A=$([ $i = 1 ] && echo "row_overlap:=0.1" || echo "")
  SEQ="bash $K lr_reactive living_room reactive 10 $A; bash $K lr_nav2 living_room nav2 6 $A"
  SEQ="$SEQ; bash $K tr_reactive test_room reactive 4 $A; bash $K tr_nav2 test_room nav2 4 $A"
  docker exec -d ohk-sim-$i bash -c "export FASTRTPS_DEFAULT_PROFILES_FILE=$X; $SEQ"
  sleep 20
done
echo "$(date -Is) M22b loops started" >> $LOG
R=results/fullstack/m22
until [ "$(cat $R/1/tr_nav2/loop.log $R/2/tr_nav2/loop.log 2>/dev/null | grep -c 'loop done')" = 2 ]; do sleep 60; done
echo "$(date -Is) m22 chain done (M22b)" >> $LOG
tools/sim.sh down 2>&1 | grep -v Visit
