#!/usr/bin/env bash
# Like tools/gh_exp_run.sh, but SEQ runs one after the other in the same container (one GitHub Actions job), each in
# /out/run<k>/: for a state kept across runs, e.g. ARGS="tactile:=true tactile_map:=/out/tactile.json" (bump_map then
# starts run k with the contacts of runs 1..k-1). Env: WORLD, EXECUTOR, ARGS, SEQ.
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
case "$WORLD" in
  test_room) WARGS="" ;;
  test_room_low) WARGS="world:=$SIM/worlds/test_room_low.world" ;;
  living_room)
    WARGS="world:=$(ros2 pkg prefix oomwoo_gazebo)/share/oomwoo_gazebo/worlds/living_room.world"
    WARGS="$WARGS map:=$SIM/maps/living_room.yaml x_pose:=0.32 y_pose:=1.59 yaw:=0.0 robot_radius:=0.18" ;;
  *) echo "unknown WORLD $WORLD"; echo "rc=3" > /out/rc; exit 0 ;;
esac
for k in $(seq 1 "${SEQ:-1}"); do
  d=/out/run$k
  mkdir -p "$d"
  python3 /kit/bench/fullstack/wedge_trace.py --seconds 7200 --out "$d/trace.jsonl" > "$d/trace.out" 2>&1 &
  tp=$!
  sleep 2
  echo "$(date -Is) run $k start world=$WORLD executor=$EXECUTOR args=$ARGS" >> /out/loop.log
  rm -rf /tmp/coverage_runs.*
  LOG=$d/cov.log LAUNCH_ARGS="$WARGS executor:=$EXECUTOR $ARGS" \
    timeout 5400 bash /kit/tools/m11_run_coverage_regression.sh > "$d/run.out" 2>&1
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
