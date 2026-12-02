#!/usr/bin/env bash
# M23: tactile obstacle layer (oomwoo-ros2-tools-tactile worktree, branch tactile-obstacle-layer) on vs off, SAME build on
# both instances (overlay ohk-overlay-tac1: oomwoo_coverage, oomwoo_sim_support, oomwoo_clean), only the launch flag
# differs: inst1 tactile:=true, inst2 tactile:=false. Waits for M22 to finish first (2 instances max). Sequence per
# instance: living_room reactive x10, living_room nav2 x6, test_room nav2 x3. After inst1's first run it checks that
# bump_map came up and the planner saw the bump map; if not, it stops both loops (no hours of useless runs).
# Summary afterwards: python3 bench/fullstack/m20_lattice_ab.py m23 tactile,off ;
#                     python3 bench/fullstack/repeat_contacts.py m23 lr_reactive
set -u
cd "$(dirname "$0")/.."
LOG=results/fullstack/m23_chain.log
TREPO=$HOME/projects/oomwoo-ros2-tools-tactile
until grep -q 'm22 chain done' results/fullstack/m22_chain.log 2>/dev/null; do sleep 60; done
echo "$(date -Is) M22 done; building the tactile overlay" >> $LOG
tools/sim.sh down 2>&1 | grep -v Visit
EXP=$(git -C "$TREPO" rev-parse HEAD)
OHK_TOOLS_REPO=$TREPO OHK_OVERLAY_VOL=ohk-overlay-tac1 OHK_OVERLAY_PKGS="oomwoo_coverage oomwoo_sim_support oomwoo_clean" \
  tools/sim.sh overlay-build >> $LOG 2>&1
OHK_RES_SUB=m23 OHK_OVERLAY=1 OHK_OVERLAY_VOL=ohk-overlay-tac1 tools/sim.sh up 2 2>&1 | grep -v Visit
o1=$(docker exec ohk-sim-1 cat /overlay/.overlay_built); o2=$(docker exec ohk-sim-2 cat /overlay/.overlay_built)
echo "$(date -Is) overlays $o1 / $o2 (expected $EXP)" >> $LOG
case "$o1$o2" in "$EXP$EXP") ;; *) echo "$(date -Is) overlay mismatch; abort" >> $LOG; exit 1 ;; esac
K=/ws/src/oomwoo_health_kit/tools/m12_loop.sh
X=/ws/src/oomwoo_health_kit/tools/fastdds_service_wait.xml
for i in 1 2; do
  f=$([ $i = 1 ] && echo true || echo false)
  SEQ="bash $K lr_reactive living_room reactive 10 tactile:=$f; bash $K lr_nav2 living_room nav2 6 tactile:=$f"
  SEQ="$SEQ; bash $K tr_nav2 test_room nav2 3 tactile:=$f"
  docker exec -d ohk-sim-$i bash -c "export FASTRTPS_DEFAULT_PROFILES_FILE=$X; $SEQ"
  sleep 20
done
echo "$(date -Is) M23 loops started" >> $LOG
R=results/fullstack/m23
until grep -q 'run 1 done' $R/1/lr_reactive/loop.log 2>/dev/null; do sleep 30; done
T=$R/1/lr_reactive/run1/trace.jsonl
nb=$(grep -c '"bump_map"' $T); np=$(grep -c 'bump map: ' $T)
echo "$(date -Is) health after inst1 run1: bump_map log rows $nb, planner bump-map rows $np; $(tail -1 $R/1/lr_reactive/loop.log | cut -c1-160)" >> $LOG
if [ "$nb" = 0 ] || [ "$np" = 0 ]; then
  echo "$(date -Is) ABORT: tactile stack not working, stopping both loops" >> $LOG
  for i in 1 2; do
    docker exec ohk-sim-$i bash -c 'for p in $(pgrep -f "[m]12_loop.sh") $(pgrep -f "[r]un_coverage_") $(pgrep -f "[w]edge_trace.py"); do kill -KILL $p; done; bash /ws/src/oomwoo_health_kit/tools/m11_kill_stack.sh --no-loop' 2>&1 | grep -v Visit
  done
  tools/sim.sh down 2>&1 | grep -v Visit
  exit 1
fi
until [ "$(cat $R/1/tr_nav2/loop.log $R/2/tr_nav2/loop.log 2>/dev/null | grep -c 'loop done')" = 2 ]; do sleep 60; done
echo "$(date -Is) m23 chain done" >> $LOG
tools/sim.sh down 2>&1 | grep -v Visit
