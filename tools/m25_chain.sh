#!/usr/bin/env bash
# M25: tactile v2 (oomwoo-ros2-tools-tactile worktree, branch tactile-v2) on vs off, SAME build on both instances
# (overlay ohk-overlay-tac2: oomwoo_coverage, oomwoo_sim_support, oomwoo_clean), only the launch flag differs:
# inst1 tactile:=true, inst2 tactile:=false. The same sequence as M23 (v1) on this machine, for a direct comparison:
# living_room reactive x10, living_room nav2 x6, test_room nav2 x3. After inst1's first run it checks that bump_map
# came up and did not die; if not, it stops both loops.
# Summary afterwards: python3 bench/fullstack/m20_lattice_ab.py m25 tactile,off ;
#                     python3 bench/fullstack/tactile_log.py results/fullstack/m25/1/*/run*
set -u
cd "$(dirname "$0")/.."
LOG=results/fullstack/m25_chain.log
TREPO=$HOME/projects/oomwoo-ros2-tools-tactile
echo "$(date -Is) building the tactile v2 overlay" >> $LOG
tools/sim.sh down 2>&1 | grep -v Visit
EXP=$(git -C "$TREPO" rev-parse HEAD)
OHK_TOOLS_REPO=$TREPO OHK_OVERLAY_VOL=ohk-overlay-tac2 OHK_OVERLAY_PKGS="oomwoo_coverage oomwoo_sim_support oomwoo_clean" \
  tools/sim.sh overlay-build >> $LOG 2>&1
OHK_RES_SUB=m25 OHK_OVERLAY=1 OHK_OVERLAY_VOL=ohk-overlay-tac2 tools/sim.sh up 2 2>&1 | grep -v Visit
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
echo "$(date -Is) M25 loops started" >> $LOG
R=results/fullstack/m25
until grep -q 'run 1 done' $R/1/lr_reactive/loop.log 2>/dev/null; do sleep 30; done
T=$R/1/lr_reactive/run1/trace.jsonl
nb=$(grep -c 'bump_map: ' $T)
nd=$(grep -c -E '\[bump_map-[0-9]+\]: process has died|AttributeError' $R/1/lr_reactive/run1/cov.log.1)
echo "$(date -Is) health after inst1 run1: bump_map log rows $nb, died $nd; $(tail -1 $R/1/lr_reactive/loop.log | cut -c1-160)" >> $LOG
if [ "$nb" -lt 2 ] || [ "$nd" != 0 ]; then
  echo "$(date -Is) ABORT: tactile stack not working, stopping both loops" >> $LOG
  for i in 1 2; do
    docker exec ohk-sim-$i bash -c 'for p in $(pgrep -f "[m]12_loop.sh") $(pgrep -f "[r]un_coverage_") $(pgrep -f "[w]edge_trace.py"); do kill -KILL $p; done; bash /ws/src/oomwoo_health_kit/tools/m11_kill_stack.sh --no-loop' 2>&1 | grep -v Visit
  done
  tools/sim.sh down 2>&1 | grep -v Visit
  exit 1
fi
until [ "$(cat $R/1/tr_nav2/loop.log $R/2/tr_nav2/loop.log 2>/dev/null | grep -c 'loop done')" = 2 ]; do sleep 60; done
echo "$(date -Is) m25 chain done" >> $LOG
tools/sim.sh down 2>&1 | grep -v Visit
