#!/usr/bin/env bash
# M11 (living_room wedge study): runs INSIDE an ohk-sim-<i> container (no overlay = the image's stock oomwoo-ros2-tools).
# Each run = upstream deploy/run_coverage_livingroom.sh (RUNS=1, the stock headless runner + coverage_meter, same world,
# map, spawn and robot_radius) through the SIGINT-fixed wrapper copy, with bench/fullstack/wedge_trace.py alongside.
# K0=<k> starts at run k.
#   m11_loop.sh LABEL EXECUTOR N [extra launch args...]
# Output per run: /results/LABEL/runK/{trace.jsonl,cov.log.1,run.out,report.json}; progress in /results/LABEL/loop.log.
LABEL=$1 EXEC=$2 N=$3
shift 3
source /opt/ros/jazzy/setup.bash     # before set -u: the setup scripts read unset variables
source /ros_ws/install/setup.bash
OVL=none
if [ -f /overlay/install/local_setup.bash ]; then      # OHK_OVERLAY=1 container: the patched packages shadow the image's
  source /overlay/install/local_setup.bash
  OVL=$(cat /overlay/.overlay_built 2>/dev/null || echo unknown)
fi
set -uo pipefail
export ROS_LOCALHOST_ONLY=1
KIT=/ws/src/oomwoo_health_kit
OUT=/results/$LABEL
WORLD=$(ros2 pkg prefix oomwoo_gazebo)/share/oomwoo_gazebo/worlds/living_room.world
MAP=$(ros2 pkg prefix oomwoo_sim_support)/share/oomwoo_sim_support/maps/living_room.yaml
K0=${K0:-1}
mkdir -p "$OUT"
echo "$(date -Is) start label=$LABEL executor=$EXEC n=$N extra=$* domain=$ROS_DOMAIN_ID overlay=$OVL coverage_pkg=$(ros2 pkg prefix oomwoo_coverage)" >> "$OUT/loop.log"
for k in $(seq "$K0" "$N"); do
  d=$OUT/run$k
  mkdir -p "$d"
  python3 "$KIT/bench/fullstack/wedge_trace.py" --seconds 7200 --out "$d/trace.jsonl" > "$d/trace.out" 2>&1 &
  tp=$!
  sleep 2
  echo "$(date -Is) run $k start" >> "$OUT/loop.log"
  # = deploy/run_coverage_livingroom.sh, but through tools/m11_run_coverage_regression.sh: the upstream wrapper with the
  # SIGINT fix (env --default-signal=INT), without which the wrapper never gets past `wait` after the score.
  LOG=$d/cov.log LAUNCH_ARGS="world:=$WORLD map:=$MAP x_pose:=0.32 y_pose:=1.59 yaw:=0.0 robot_radius:=0.18 executor:=$EXEC $*" \
    timeout 5400 bash "$KIT/tools/m11_run_coverage_regression.sh" > "$d/run.out" 2>&1
  rc=$?
  kill -TERM "$tp" 2>/dev/null
  for _ in $(seq 20); do kill -0 "$tp" 2>/dev/null || break; sleep 0.5; done
  kill -KILL "$tp" 2>/dev/null
  wait "$tp" 2>/dev/null
  rep=$(ls -td /tmp/coverage_runs.* 2>/dev/null | head -1)
  [ -n "$rep" ] && cp -f "$rep/run1.json" "$d/report.json" 2>/dev/null
  left=$(pgrep -f "[r]os2 launch oomwoo_sim_support|[g]z sim" | wc -l)
  if [ "$left" -gt 0 ]; then
    echo "$(date -Is) run $k: $left stack processes left after the wrapper; cleaning up" >> "$OUT/loop.log"
    bash "$KIT/tools/m11_kill_stack.sh" --no-loop >> "$OUT/loop.log" 2>&1
  fi
  echo "$(date -Is) run $k done rc=$rc $(grep -o 'COVERAGE_SUMMARY.*' "$d/run.out" | tail -1 | cut -c1-200)" >> "$OUT/loop.log"
  sleep 5
done
echo "$(date -Is) loop done" >> "$OUT/loop.log"
