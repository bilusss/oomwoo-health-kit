#!/usr/bin/env bash
# M21: pass lattice v2 (oomwoo-ros2-tools coverage-row-lattice afb0aa6: orientation chosen as before, thin strips on their
# wall edge) vs jazzy 7ca8ef5, paired: inst1 overlay ohk-overlay-lat2, inst2 ohk-overlay-j1, same sequence at the same time:
# living_room reactive x8, living_room nav2 x5, test_room nav2 x4. test_room reactive comes from M20 (v1 and v2 plan
# test_room identically). Waits for M20's tr_reactive pairs, then stops the rest of M20 (v1 on living_room nav2 / test_room
# nav2 is no longer the candidate). Both arms with the M19 Fast DDS profile.
set -u
cd "$(dirname "$0")/.."
R20=results/fullstack/m20
until [ "$(cat $R20/1/tr_reactive/loop.log $R20/2/tr_reactive/loop.log 2>/dev/null | grep -c 'loop done')" = 2 ]; do sleep 20; done
for p in $(pgrep -f "[m]20_chain.sh"); do kill $p; done
for i in 1 2; do
  docker exec ohk-sim-$i bash -c 'for p in $(pgrep -f "[t]r_nav2 test_room nav2 4") $(pgrep -f "[m]12_loop.sh") $(pgrep -f "[r]un_coverage_") $(pgrep -f "[w]edge_trace.py"); do kill -KILL $p; done; bash /ws/src/oomwoo_health_kit/tools/m11_kill_stack.sh --no-loop' 2>&1 | grep -v Visit
done
for i in 1 2; do [ -d $R20/$i/lr_nav2 ] && mv $R20/$i/lr_nav2 $R20/$i/lr_nav2_aborted; done
echo "$(date -Is) M20 stopped after tr_reactive" >> results/fullstack/m20_chain.log
tools/sim.sh down 2>&1 | grep -v Visit
OHK_RES_SUB=m21 OHK_OVERLAY=1 OHK_OVERLAY_VOL=ohk-overlay-lat2 tools/sim.sh up 1 2>&1 | grep -v Visit
OHK_RES_SUB=m21 OHK_OVERLAY=1 OHK_OVERLAY_VOL=ohk-overlay-j1 tools/sim.sh up 2 2>&1 | grep -v Visit
o1=$(docker exec ohk-sim-1 cat /overlay/.overlay_built); o2=$(docker exec ohk-sim-2 cat /overlay/.overlay_built)
echo "$(date -Is) inst1 overlay $o1 / inst2 overlay $o2"
case "$o1" in afb0aa6*) ;; *) echo "inst1 overlay mismatch; abort"; exit 1 ;; esac
case "$o2" in 7ca8ef5*) ;; *) echo "inst2 overlay mismatch; abort"; exit 1 ;; esac
K=/ws/src/oomwoo_health_kit/tools/m12_loop.sh
X=/ws/src/oomwoo_health_kit/tools/fastdds_service_wait.xml
SEQ="bash $K lr_reactive living_room reactive 8; bash $K lr_nav2 living_room nav2 5; bash $K tr_nav2 test_room nav2 4"
for i in 1 2; do
  docker exec -d ohk-sim-$i bash -c "export FASTRTPS_DEFAULT_PROFILES_FILE=$X; $SEQ"
  sleep 20
done
echo "$(date -Is) M21 loops started"
R=results/fullstack/m21
until [ "$(cat $R/1/tr_nav2/loop.log $R/2/tr_nav2/loop.log 2>/dev/null | grep -c 'loop done')" = 2 ]; do sleep 60; done
echo "$(date -Is) m21 chain done"
