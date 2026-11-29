#!/usr/bin/env bash
# M11: A/B check of the wrapper bug (run inside ohk-sim-<i>, nothing else running there). Starts the stock coverage stack
# (test_room defaults) the way deploy/run_coverage_regression.sh does (`ros2 launch ... &` in a non-interactive bash),
# sends SIGINT after 40 s and reports whether ros2 launch exits within 60 s; then the same with env --default-signal=INT.
source /opt/ros/jazzy/setup.bash
source /ros_ws/install/setup.bash
export ROS_LOCALHOST_ONLY=1
OUT=${1:-/results/sigint_ab}
mkdir -p "$OUT"
for variant in stock fixed; do
  if [ $variant = stock ]; then
    ros2 launch oomwoo_sim_support coverage_regression.launch.py > "$OUT/$variant.log" 2>&1 &
  else
    env --default-signal=INT ros2 launch oomwoo_sim_support coverage_regression.launch.py > "$OUT/$variant.log" 2>&1 &
  fi
  P=$!
  sleep 40
  ign=$(awk '/SigIgn/{print $2}' /proc/$P/status)
  n0=$(pgrep -P $P | wc -l)
  kill -INT $P
  t=0; while kill -0 $P 2>/dev/null && [ $t -lt 60 ]; do sleep 1; t=$((t+1)); done
  if kill -0 $P 2>/dev/null; then res="still running after 60 s"; else res="exited after ${t} s"; fi
  left=$(pgrep -f "[g]z sim|[c]overage_planner|[c]ontroller_server|[a]mcl" | wc -l)
  echo "$variant: ros2 launch SigIgn=$ign children=$n0; kill -INT -> $res; stack processes left: $left" | tee -a "$OUT/result.txt"
  bash /ws/src/oomwoo_health_kit/tools/m11_kill_stack.sh --no-loop > /dev/null 2>&1
  sleep 5
done
