#!/usr/bin/env bash
# One coverage run for the fork-only GitHub Actions A/B workflow (oomwoo-ros2-tools branch exp-ab, sim-ab.yml), INSIDE
# makerspet/oomwoo:jazzy-dev: the arm's oomwoo-ros2-tools checkout at /arm (read-only), this kit at /kit (read-only),
# output in /out. Env: WORLD (test_room | test_room_low | living_room | sd:<name>), EXECUTOR (nav2 | reactive), ARGS (launch args).
# Builds the arm into /overlay_ws (the wrappers source it), then runs the same recorder (wedge_trace.py) and wrapper
# (m11_run_coverage_regression.sh) as tools/m12_loop.sh, so bench/fullstack/* reads /out like a local run directory.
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
  sd:*)  # a furnished Swiss Dwellings apartment from worlds/sd (bench/worldgen/sd2gz.py): bigger, so more time.
    # sd:<name>:day2 = the same flat a day later (chairs, small things, doors moved) against the day-1 map
    N=${WORLD#sd:}; V=""; case "$N" in *:*) V="_${N#*:}"; N=${N%%:*} ;; esac; D=/kit/worlds/sd/$N
    [ -f "$D/$N$V.world" ] || { echo "no world $D/$N$V.world"; echo "rc=3" > /out/rc; exit 0; }
    M=$D/$N$V.yaml; [ -f "$M" ] || M=$D/$N.yaml     # day2 runs on the day-1 map; tidy has its own
    WARGS="world:=$D/$N$V.world map:=$M $(cat "$D/spawn.args")"
    export RUNNER_ARGS="-p max_sim_time_s:=5400.0"; WALL=10800 ;;
  *) echo "unknown WORLD $WORLD"; echo "rc=3" > /out/rc; exit 0 ;;
esac
# the shared wrapper is not edited (local chains run it); runner parameters go into a copy
WRAP=/kit/tools/m11_run_coverage_regression.sh
if [ -n "${RUNNER_ARGS:-}" ]; then
  sed 's|report_path:="$REPORT_DIR/run$i.json"|& ${RUNNER_ARGS}|' "$WRAP" > /tmp/m11_run.sh
  WRAP=/tmp/m11_run.sh
fi
python3 /kit/bench/fullstack/wedge_trace.py --seconds 7200 --out /out/trace.jsonl > /out/trace.out 2>&1 &
tp=$!
# PROBE="--at 0.25 0.5 0.75 --dock 0.5" (also PROBE=default): interrupt the run, see tools/pause_probe.py
if [ -n "${PROBE:-}" ]; then
  # shellcheck disable=SC2086
  python3 /kit/tools/pause_probe.py --out /out/pauses.jsonl ${PROBE/default/} > /out/pauses.out 2>&1 &
fi
sleep 2
echo "$(date -Is) start world=$WORLD executor=$EXECUTOR args=$ARGS" > /out/loop.log
LOG=/out/cov.log LAUNCH_ARGS="$WARGS executor:=$EXECUTOR $ARGS" \
  timeout "${WALL:-5400}" bash "$WRAP" > /out/run.out 2>&1
rc=$?
kill -TERM "$tp" 2>/dev/null
for _ in $(seq 20); do kill -0 "$tp" 2>/dev/null || break; sleep 0.5; done
kill -KILL "$tp" 2>/dev/null
cp -f /tmp/coverage_runs.*/run1.json /out/report.json 2>/dev/null
echo "rc=$rc" > /out/rc
echo "$(date -Is) done rc=$rc $(grep -o 'COVERAGE_SUMMARY.*' /out/run.out | tail -1 | cut -c1-200)" >> /out/loop.log
tail -1 /out/loop.log
exit 0
