#!/usr/bin/env bash
# The trip home from given poses, INSIDE makerspet/oomwoo:jazzy-dev: the oomwoo-ros2-tools checkout at /arm, this kit at /kit,
# results in /out/home.jsonl. Places on stdin: FLAT X Y YAW, one per line.   home_from.sh [launch args...] < places
set -o pipefail
source /opt/ros/jazzy/setup.bash
source /ros_ws/install/setup.bash
mkdir -p /overlay_ws && cd /overlay_ws && colcon build --base-paths /arm/src > /out/colcon.log 2>&1 || exit 3
source /overlay_ws/install/setup.bash
export FASTRTPS_DEFAULT_PROFILES_FILE=/kit/tools/fastdds_service_wait.xml ROS_LOCALHOST_ONLY=1 LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe
k=0
while read -r N X Y YAW <&3; do
  k=$((k + 1)); D=/kit/worlds/sd/sd_$N; L="$k.$N"
  DOCK=$(sed -E 's/.*(dock_x:=\S+ dock_y:=\S+ dock_yaw_deg:=\S+).*/\1/' "$D/dock.args")
  # shellcheck disable=SC2086
  env --default-signal=INT ros2 launch oomwoo_sim_support dock_cycle.launch.py "world:=$D/sd_${N}_dock.world" "map:=$D/sd_${N}_dock.yaml" \
    "x_pose:=$X" "y_pose:=$Y" "yaw:=$YAW" $DOCK "$@" > "/out/$L.log" 2>&1 & lp=$!
  python3 /kit/tools/home_probe.py "$L" 900 2>/dev/null | tail -n 1 | tee -a /out/home.jsonl
  kill -INT $lp; for _ in $(seq 40); do kill -0 $lp 2>/dev/null || break; sleep 0.5; done
  kill -KILL $lp 2>/dev/null; bash /kit/tools/m11_kill_stack.sh --no-loop > /dev/null 2>&1; pkill -f "[g]z sim"
  pkill -f "[d]ock_|[b]attery_sim|[i]r_beacon|[l]ocalization_|[g]lobal_relocalizer|[k]idnap|[s]can_odometry|[b]ump_map" 2>/dev/null; sleep 4
done 3<&0
echo done >> /out/home.jsonl
