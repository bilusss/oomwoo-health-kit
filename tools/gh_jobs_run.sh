#!/usr/bin/env bash
# Several coverage jobs in a row for the fork-only GitHub Actions workflow (sim-ab.yml, "script": "gh_jobs_run.sh"), INSIDE
# makerspet/oomwoo:jazzy-dev. Env: WORLD (test_room | living_room), EXECUTOR, ARGS (launch args), PROBE (the jobs, as for
# jobs_probe.py: "full 0.3 full full").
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
export ROS_DOMAIN_ID=77 ROS_LOCALHOST_ONLY=1 LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe
WARGS=""
[ "$WORLD" = living_room ] && WARGS="world:=$(ros2 pkg prefix oomwoo_gazebo)/share/oomwoo_gazebo/worlds/living_room.world \
map:=$(ros2 pkg prefix oomwoo_sim_support)/share/oomwoo_sim_support/maps/living_room.yaml x_pose:=0.32 y_pose:=1.59 yaw:=0.0 robot_radius:=0.18"
echo "$(date -Is) start world=$WORLD executor=$EXECUTOR args=$ARGS jobs=$PROBE" > /out/loop.log
# shellcheck disable=SC2086
env --default-signal=INT ros2 launch oomwoo_sim_support coverage_regression.launch.py $WARGS "executor:=$EXECUTOR" $ARGS > /out/cov.log 2>&1 &
lp=$!
# shellcheck disable=SC2086
timeout 14400 python3 /kit/tools/jobs_probe.py --out /out/jobs.jsonl --jobs $PROBE > /out/probe.out 2>&1
rc=$?
kill -INT $lp 2>/dev/null
for _ in $(seq 40); do kill -0 $lp 2>/dev/null || break; sleep 0.5; done
kill -KILL $lp 2>/dev/null
echo "rc=$rc" > /out/rc
echo "$(date -Is) done rc=$rc $(wc -l < /out/jobs.jsonl) jobs" >> /out/loop.log
tail -1 /out/loop.log
exit 0
