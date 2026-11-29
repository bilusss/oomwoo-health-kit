#!/usr/bin/env bash
# M13: after the M12 test_room loops, run living_room with a keepout mask on two overlays:
#   inst 1 = ohk-overlay-ko1 (gap baseline: the launch forwards keepout_mask, the planner is not wired)
#   inst 2 = ohk-overlay-ko3 (fix: forwarded + planner remapped to the mask + keepout inflated by the robot radius)
set -u
cd "$(dirname "$0")/.."
R=results/fullstack/m12
done4() { [ "$(cat $R/1/tr_stock_nav2/loop.log $R/1/tr_patched_reactive/loop.log $R/2/tr_patched_nav2/loop.log $R/2/tr_stock_reactive/loop.log 2>/dev/null | grep -c 'loop done')" = 4 ]; }
until done4; do sleep 60; done
echo "$(date -Is) M12 done; recreating containers for M13"
tools/sim.sh down 2>&1 | grep -v Visit
OHK_RES_SUB=m13 OHK_OVERLAY=1 OHK_OVERLAY_VOL=ohk-overlay-ko1 tools/sim.sh up 1 2>&1 | grep -v Visit
OHK_RES_SUB=m13 OHK_OVERLAY=1 OHK_OVERLAY_VOL=ohk-overlay-ko3 tools/sim.sh up 2 2>&1 | grep -v Visit
o1=$(docker exec ohk-sim-1 cat /overlay/.overlay_built); o2=$(docker exec ohk-sim-2 cat /overlay/.overlay_built)
echo "$(date -Is) inst1 overlay $o1, inst2 overlay $o2"
[ "$o1" = "${WANT1:?}" ] && [ "$o2" = "${WANT2:?}" ] || { echo "overlay mismatch; abort"; exit 1; }
K=/ws/src/oomwoo_health_kit/tools/m12_loop.sh
KO=keepout_mask:=/ws/src/oomwoo_health_kit/docs/m13/living_room_keepout.yaml
docker exec -d ohk-sim-1 bash -c "bash $K ko_gap_reactive living_room reactive 4 $KO; bash $K ko_gap_nav2 living_room nav2 3 $KO"
sleep 45
docker exec -d ohk-sim-2 bash -c "bash $K ko_fix_reactive living_room reactive 4 $KO; bash $K ko_fix_nav2 living_room nav2 3 $KO"
echo "$(date -Is) M13 loops started"
R=results/fullstack/m13
until [ "$(cat $R/1/ko_gap_nav2/loop.log $R/2/ko_fix_nav2/loop.log 2>/dev/null | grep -c 'loop done')" = 2 ]; do sleep 60; done
echo "$(date -Is) m13 chain done"
