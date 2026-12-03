#!/usr/bin/env bash
# Like tools/gh_exp_run.sh, but SEQ runs one after the other in the same container (one GitHub Actions job), each in
# /out/run<k>/: for a state kept across runs, e.g. ARGS="tactile:=true tactile_map:=/out/tactile.json" (bump_map then
# starts run k with the contacts of runs 1..k-1). Env: WORLD (one, or a comma-separated list run in turn), EXECUTOR,
# ARGS, SEQ.
set -o pipefail
source /opt/ros/jazzy/setup.bash
source /ros_ws/install/setup.bash
mkdir -p /overlay_ws /out
cd /overlay_ws || exit 3
if ! colcon build --base-paths /arm/src > /out/colcon.log 2>&1; then
  tail -40 /out/colcon.log; echo "rc=3" > /out/rc; exit 0
fi
source /overlay_ws/install/setup.bash
export FASTRTPS_DEFAULT_PROFILES_FILE=/kit/tools/fastdds_service_wait.xml
export ROS_DOMAIN_ID=77 ROS_LOCALHOST_ONLY=1
SIM=$(ros2 pkg prefix oomwoo_sim_support)/share/oomwoo_sim_support
# WORLD may be a comma-separated list: run k uses item ((k-1) mod n), e.g. "sd:X,sd:X:day2" = day 1, then day 2
IFS=, read -r -a WORLDS <<< "$WORLD"
world_args() {   # sets WARGS (and RUNNER_ARGS, WALL for the apartments) for world $1; returns 1 if unknown
  RUNNER_ARGS=""; WALL=5400
  case "$1" in
    test_room) WARGS="" ;;
    test_room_low) WARGS="world:=$SIM/worlds/test_room_low.world" ;;
    living_room)
      WARGS="world:=$(ros2 pkg prefix oomwoo_gazebo)/share/oomwoo_gazebo/worlds/living_room.world"
      WARGS="$WARGS map:=$SIM/maps/living_room.yaml x_pose:=0.32 y_pose:=1.59 yaw:=0.0 robot_radius:=0.18" ;;
    sd:*)  # a furnished Swiss Dwellings apartment from worlds/sd (bench/worldgen/sd2gz.py): bigger, so more time.
      # sd:<name>:day2 = the same flat a day later (chairs, small things, doors moved) against the day-1 map
      local N=${1#sd:} V="" D M
      case "$N" in *:*) V="_${N#*:}"; N=${N%%:*} ;; esac; D=/kit/worlds/sd/$N
      [ -f "$D/$N$V.world" ] || { echo "no world $D/$N$V.world"; return 1; }
      M=$D/$N$V.yaml; [ -f "$M" ] || M=$D/$N.yaml     # day2 runs on the day-1 map; tidy has its own
      WARGS="world:=$D/$N$V.world map:=$M $(cat "$D/spawn.args")"
      RUNNER_ARGS="-p max_sim_time_s:=5400.0"; WALL=10800 ;;
    *) echo "unknown WORLD $1"; return 1 ;;
  esac
}
for w in "${WORLDS[@]}"; do world_args "$w" || { echo "rc=3" > /out/rc; exit 0; }; done
for k in $(seq 1 "${SEQ:-1}"); do
  W=${WORLDS[$(( (k - 1) % ${#WORLDS[@]} ))]}
  world_args "$W"
  # the shared wrapper is not edited (local chains run it); runner parameters go into a copy
  WRAP=/kit/tools/m11_run_coverage_regression.sh
  if [ -n "$RUNNER_ARGS" ]; then
    sed "s|report_path:=\"\$REPORT_DIR/run\$i.json\"|& $RUNNER_ARGS|" "$WRAP" > /tmp/m11_run.sh
    WRAP=/tmp/m11_run.sh
  fi
  d=/out/run$k
  mkdir -p "$d"
  python3 /kit/bench/fullstack/wedge_trace.py --seconds 7200 --out "$d/trace.jsonl" > "$d/trace.out" 2>&1 &
  tp=$!
  sleep 2
  echo "$(date -Is) run $k start world=$W executor=$EXECUTOR args=$ARGS" >> /out/loop.log
  rm -rf /tmp/coverage_runs.*
  LOG=$d/cov.log LAUNCH_ARGS="$WARGS executor:=$EXECUTOR $ARGS" \
    timeout "${WALL:-5400}" bash "$WRAP" > "$d/run.out" 2>&1
  rc=$?
  kill -TERM "$tp" 2>/dev/null
  for _ in $(seq 20); do kill -0 "$tp" 2>/dev/null || break; sleep 0.5; done
  kill -KILL "$tp" 2>/dev/null
  cp -f /tmp/coverage_runs.*/run1.json "$d/report.json" 2>/dev/null
  [ -f /out/tactile.json ] && cp -f /out/tactile.json "$d/tactile_after.json"
  if pgrep -f "[r]os2 launch oomwoo_sim_support|[g]z sim" > /dev/null; then
    bash /kit/tools/m11_kill_stack.sh --no-loop >> /out/loop.log 2>&1
  fi
  echo "$(date -Is) run $k done rc=$rc $(grep -o 'COVERAGE_SUMMARY.*' "$d/run.out" | tail -1 | cut -c1-200)" >> /out/loop.log
  sleep 5
done
tail -n "${SEQ:-1}" /out/loop.log
exit 0
