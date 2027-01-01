#!/usr/bin/env bash
# Several coverage jobs in a row in one simulation, INSIDE an ohk-sim-<i> container: launches the stack, runs jobs_probe.py.
# Env: EXTRA = more launch arguments, PROBE = more probe arguments.
#   jobs_run2.sh LABEL test_room|living_room reactive|nav2 RUN JOBS... (JOBS as for jobs_probe.py: full or a coverage to cancel at)
# Output: /results/LABEL/runK/{jobs.jsonl,probe.out,cov.log}
LABEL=$1 WORLD_KIND=$2 EXEC=$3 K=$4; shift 4
source /opt/ros/jazzy/setup.bash; source /ros_ws/install/setup.bash
source /overlay/install/local_setup.bash
set -uo pipefail
export ROS_LOCALHOST_ONLY=1 LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe
KIT=/ws/src/oomwoo_health_kit; d=/results/$LABEL/run$K; mkdir -p "$d"
case "$WORLD_KIND" in
  test_room) WARGS="" ;;
  living_room)
    WARGS="world:=$(ros2 pkg prefix oomwoo_gazebo)/share/oomwoo_gazebo/worlds/living_room.world"
    WARGS="$WARGS map:=$(ros2 pkg prefix oomwoo_sim_support)/share/oomwoo_sim_support/maps/living_room.yaml"
    WARGS="$WARGS x_pose:=0.32 y_pose:=1.59 yaw:=0.0 robot_radius:=0.18" ;;
  *) echo "unknown world $WORLD_KIND" >&2; exit 2 ;;
esac
echo "$(date -Is) $LABEL run$K $WORLD_KIND $EXEC jobs: $* overlay $(cat /overlay/.overlay_built)" >> "/results/$LABEL/loop.log"
# shellcheck disable=SC2086
env --default-signal=INT ros2 launch oomwoo_sim_support coverage_regression.launch.py $WARGS "executor:=$EXEC" ${EXTRA:-} > "$d/cov.log" 2>&1 &
lp=$!
timeout 14400 python3 "$KIT/tools/jobs_probe.py" --out "$d/jobs.jsonl" ${PROBE:-} --jobs "$@" > "$d/probe.out" 2>&1
rc=$?
kill -INT $lp 2>/dev/null
for _ in $(seq 60); do kill -0 $lp 2>/dev/null || break; sleep 0.5; done
kill -KILL $lp 2>/dev/null
bash "$KIT/tools/m11_kill_stack.sh" --no-loop > /dev/null 2>&1
echo "$(date -Is) $LABEL run$K done rc=$rc" >> "/results/$LABEL/loop.log"
sleep 5
