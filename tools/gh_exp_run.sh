#!/usr/bin/env bash
# One coverage run for the fork-only GitHub Actions A/B workflow (oomwoo-ros2-tools branch exp-ab, sim-ab.yml), INSIDE
# makerspet/oomwoo:jazzy-dev: the arm's oomwoo-ros2-tools checkout at /arm (read-only), this kit at /kit (read-only),
# output in /out. Env: WORLD (test_room | test_room_low | living_room), EXECUTOR (nav2 | reactive), ARGS (launch args).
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
  *) echo "unknown WORLD $WORLD"; echo "rc=3" > /out/rc; exit 0 ;;
esac
python3 /kit/bench/fullstack/wedge_trace.py --seconds 7200 --out /out/trace.jsonl > /out/trace.out 2>&1 &
tp=$!
sleep 2
echo "$(date -Is) start world=$WORLD executor=$EXECUTOR args=$ARGS" > /out/loop.log
LOG=/out/cov.log LAUNCH_ARGS="$WARGS executor:=$EXECUTOR $ARGS" \
  timeout 5400 bash /kit/tools/m11_run_coverage_regression.sh > /out/run.out 2>&1
rc=$?
kill -TERM "$tp" 2>/dev/null
for _ in $(seq 20); do kill -0 "$tp" 2>/dev/null || break; sleep 0.5; done
kill -KILL "$tp" 2>/dev/null
cp -f /tmp/coverage_runs.*/run1.json /out/report.json 2>/dev/null
echo "rc=$rc" > /out/rc
echo "$(date -Is) done rc=$rc $(grep -o 'COVERAGE_SUMMARY.*' /out/run.out | tail -1 | cut -c1-200)" >> /out/loop.log
tail -1 /out/loop.log
exit 0
