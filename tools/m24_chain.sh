#!/usr/bin/env bash
# M24: does a tactile map KEPT ACROSS RUNS help? Same overlay as M23 (ohk-overlay-tac1, tactile-obstacle-layer with
# bump_map map_file), both instances tactile:=true; inst1 keeps one tactile map file per executor across its runs
# (tactile_map:=/results/<label>/tactile.json, so run k starts with the contacts of runs 1..k-1), inst2 starts every run
# empty. living_room reactive x8, then living_room nav2 x5. Starts only after M23 finished cleanly ('m23 chain done').
# Summary afterwards: python3 bench/fullstack/m20_lattice_ab.py m24 kept,fresh ; contact per run index:
#                     python3 bench/fullstack/repeat_contacts.py m24 lr_mem (inst1) / lr_fresh (inst2)
set -u
cd "$(dirname "$0")/.."
LOG=results/fullstack/m24_chain.log
until grep -q 'm23 chain done\|ABORT\|abort' results/fullstack/m23_chain.log 2>/dev/null; do sleep 60; done
if ! grep -q 'm23 chain done' results/fullstack/m23_chain.log; then
  echo "$(date -Is) M23 did not finish cleanly; M24 not started" >> $LOG; exit 1
fi
# M23 logs its done line and then takes its containers down: wait for its process to exit, then start clean
while pgrep -f "^bash tools/m23_chain.sh" > /dev/null; do sleep 10; done
echo "$(date -Is) M23 done; starting M24" >> $LOG
tools/sim.sh down 2>&1 | grep -v Visit
OHK_RES_SUB=m24 OHK_OVERLAY=1 OHK_OVERLAY_VOL=ohk-overlay-tac1 tools/sim.sh up 2 2>&1 | grep -v Visit
o1=$(docker exec ohk-sim-1 cat /overlay/.overlay_built); o2=$(docker exec ohk-sim-2 cat /overlay/.overlay_built)
echo "$(date -Is) overlays $o1 / $o2" >> $LOG
K=/ws/src/oomwoo_health_kit/tools/m12_loop.sh
X=/ws/src/oomwoo_health_kit/tools/fastdds_service_wait.xml
S1="bash $K lr_mem living_room reactive 8 tactile:=true tactile_map:=/results/lr_mem/tactile.json"
S1="$S1; bash $K ln_mem living_room nav2 5 tactile:=true tactile_map:=/results/ln_mem/tactile.json"
S2="bash $K lr_fresh living_room reactive 8 tactile:=true; bash $K ln_fresh living_room nav2 5 tactile:=true"
docker exec -d ohk-sim-1 bash -c "export FASTRTPS_DEFAULT_PROFILES_FILE=$X; $S1"
sleep 20
docker exec -d ohk-sim-2 bash -c "export FASTRTPS_DEFAULT_PROFILES_FILE=$X; $S2"
echo "$(date -Is) M24 loops started" >> $LOG
R=results/fullstack/m24
until [ "$(cat $R/1/ln_mem/loop.log $R/2/ln_fresh/loop.log 2>/dev/null | grep -c 'loop done')" = 2 ]; do sleep 60; done
echo "$(date -Is) m24 chain done" >> $LOG
tools/sim.sh down 2>&1 | grep -v Visit
