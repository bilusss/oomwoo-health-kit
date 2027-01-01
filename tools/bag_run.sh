#!/usr/bin/env bash
# Record a coverage run for bench/amcl (scans, odometry, true pose), INSIDE makerspet/oomwoo:jazzy-dev, like gh_exp_run.sh:
# the oomwoo-ros2-tools checkout at /arm, this kit at /kit, output in /out/<name>/ (bag/, trace.jsonl, cov.log).
#   bag_run.sh SECONDS WORLD...     WORLD as in gh_exp_run.sh: test_room | living_room | sd:<name>[:day2]
set -o pipefail
source /opt/ros/jazzy/setup.bash
source /ros_ws/install/setup.bash
SECS=$1; shift
mkdir -p /overlay_ws && cd /overlay_ws && colcon build --base-paths /arm/src > /out/colcon.$HOSTNAME.log 2>&1 || exit 3
source /overlay_ws/install/setup.bash
export FASTRTPS_DEFAULT_PROFILES_FILE=/kit/tools/fastdds_service_wait.xml ROS_LOCALHOST_ONLY=1 LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe
SIM=$(ros2 pkg prefix oomwoo_sim_support)/share/oomwoo_sim_support
for W in "$@"; do
  case "$W" in
    test_room) WARGS="" ;;
    living_room) WARGS="world:=$(ros2 pkg prefix oomwoo_gazebo)/share/oomwoo_gazebo/worlds/living_room.world map:=$SIM/maps/living_room.yaml x_pose:=0.32 y_pose:=1.59 yaw:=0.0 robot_radius:=0.18" ;;
    sd:*) N=${W#sd:}; V=""; case "$N" in *:*) V="_${N#*:}"; N=${N%%:*} ;; esac; D=/kit/worlds/sd/$N
      M=$D/$N$V.yaml; [ -f "$M" ] || M=$D/$N.yaml
      WARGS="world:=$D/$N$V.world map:=$M $(cat "$D/spawn.args")" ;;
  esac
  O=/out/$(echo "${W#sd:}" | tr ':' '_'); mkdir -p "$O"; echo "$WARGS" > "$O/launch.args"
  echo "$(date -Is) $W" >> /out/queue.log
  python3 /kit/bench/fullstack/wedge_trace.py --seconds 20000 --out "$O/trace.jsonl" > "$O/trace.out" 2>&1 & tp=$!
  # shellcheck disable=SC2086
  env --default-signal=INT ros2 launch oomwoo_sim_support coverage_regression.launch.py $WARGS executor:=reactive ${ARGS:-} > "$O/cov.log" 2>&1 & lp=$!
  env --default-signal=INT ros2 bag record -s mcap --compression-mode file --compression-format zstd -o "$O/bag" \
    /scan /tf /tf_static /map /ground_truth/pose /odom /odom_wheel /clock /amcl_pose /initialpose /cmd_vel > "$O/bag.out" 2>&1 & bp=$!
  ros2 run oomwoo_sim_support coverage_regression_runner --ros-args -p use_sim_time:=true -p max_sim_time_s:="$SECS.0" \
    -p report_path:="$O/report.json" > "$O/runner.out" 2>&1
  kill -INT $bp; for _ in $(seq 60); do kill -0 $bp 2>/dev/null || break; sleep 0.5; done
  kill -INT $lp; for _ in $(seq 40); do kill -0 $lp 2>/dev/null || break; sleep 0.5; done
  kill -KILL $lp $bp 2>/dev/null; kill -TERM $tp 2>/dev/null; pkill -f "gz sim"; sleep 5
  chmod -R a+rwX "$O"
done
echo "$(date -Is) done" >> /out/queue.log
