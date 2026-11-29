#!/usr/bin/env bash
# M12: like tools/m11_loop.sh, for any world. Runs INSIDE an ohk-sim-<i> container.
#   m12_loop.sh LABEL WORLD EXECUTOR N [extra launch args...]
# WORLD: test_room = the launch defaults (deploy/run_coverage_regression.sh: test_room world + map, spawn 0,0),
#        living_room = deploy/run_coverage_livingroom.sh settings.
# OHK_SKIP_OVERLAY=1 runs the image's stock packages even when /overlay is mounted. K0=<k> starts at run k.
# Output per run: /results/LABEL/runK/{trace.jsonl,cov.log.1,run.out,report.json}; progress in /results/LABEL/loop.log.
LABEL=$1 WORLD_KIND=$2 EXEC=$3 N=$4
shift 4
source /opt/ros/jazzy/setup.bash     # before set -u: the setup scripts read unset variables
source /ros_ws/install/setup.bash
OVL=none
if [ "${OHK_SKIP_OVERLAY:-0}" != 1 ] && [ -f /overlay/install/local_setup.bash ]; then
  source /overlay/install/local_setup.bash
  OVL=$(cat /overlay/.overlay_built 2>/dev/null || echo unknown)
fi
export OHK_SKIP_OVERLAY=${OHK_SKIP_OVERLAY:-0}
set -uo pipefail
export ROS_LOCALHOST_ONLY=1
KIT=/ws/src/oomwoo_health_kit
OUT=/results/$LABEL
case "$WORLD_KIND" in
  test_room) WARGS="" ;;
  living_room)
    WARGS="world:=$(ros2 pkg prefix oomwoo_gazebo)/share/oomwoo_gazebo/worlds/living_room.world"
    WARGS="$WARGS map:=$(ros2 pkg prefix oomwoo_sim_support)/share/oomwoo_sim_support/maps/living_room.yaml"
    WARGS="$WARGS x_pose:=0.32 y_pose:=1.59 yaw:=0.0 robot_radius:=0.18" ;;
  *) echo "unknown world $WORLD_KIND" >&2; exit 2 ;;
esac
K0=${K0:-1}
mkdir -p "$OUT"
echo "$(date -Is) start label=$LABEL world=$WORLD_KIND executor=$EXEC n=$N extra=$* domain=$ROS_DOMAIN_ID overlay=$OVL skip_overlay=$OHK_SKIP_OVERLAY coverage_pkg=$(ros2 pkg prefix oomwoo_coverage)" >> "$OUT/loop.log"
for k in $(seq "$K0" "$N"); do
  d=$OUT/run$k
  mkdir -p "$d"
  python3 "$KIT/bench/fullstack/wedge_trace.py" --seconds 7200 --out "$d/trace.jsonl" > "$d/trace.out" 2>&1 &
  tp=$!
  sleep 2
  echo "$(date -Is) run $k start" >> "$OUT/loop.log"
  LOG=$d/cov.log LAUNCH_ARGS="$WARGS executor:=$EXEC $*" \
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
