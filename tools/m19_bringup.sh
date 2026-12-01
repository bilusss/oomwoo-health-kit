#!/usr/bin/env bash
# M19: Nav2 bring-up stress test, Fast DDS defaults (arm A) vs tools/fastdds_service_wait.xml (arm B).
# Runs INSIDE an ohk-sim-<i> container, on the image's stock packages (OHK_SKIP_OVERLAY=1 also ignores a mounted overlay).
#   m19_bringup.sh LABEL N PATTERN [extra launch args...]
# PATTERN is cycled over the runs, e.g. "AB" -> A B A B ...; "BA" starts with B.
# Each run launches coverage_regression.launch.py (test_room defaults, reactive executor), waits until both
# lifecycle_manager_localization and lifecycle_manager_navigation report "Managed nodes are active" or WAIT_S (default 120 s)
# pass, holds HOLD_S (default 5 s), then SIGINTs the launch and cleans up.
# Output: /results/LABEL/runK/{launch.log,meta}, progress in /results/LABEL/loop.log. Analysis: bench/fullstack/m19_bringup.py.
LABEL=$1 N=$2 PATTERN=$3
shift 3
source /opt/ros/jazzy/setup.bash     # before set -u: the setup scripts read unset variables
source /ros_ws/install/setup.bash
if [ "${OHK_SKIP_OVERLAY:-0}" != 1 ] && [ -f /overlay/install/local_setup.bash ]; then
  source /overlay/install/local_setup.bash
fi
set -uo pipefail
export ROS_LOCALHOST_ONLY=1 LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe
unset FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE RMW_FASTRTPS_USE_QOS_FROM_XML
KIT=/ws/src/oomwoo_health_kit
XML=$KIT/tools/fastdds_service_wait.xml
OUT=/results/$LABEL
WAIT_S=${WAIT_S:-120} HOLD_S=${HOLD_S:-5}
K0=${K0:-1}
mkdir -p "$OUT"
echo "$(date -Is) start label=$LABEL n=$N pattern=$PATTERN extra=$* domain=$ROS_DOMAIN_ID rmw=${RMW_IMPLEMENTATION:-default}" >> "$OUT/loop.log"
active() { grep -q "\[$1\]: .*Managed nodes are active" "$2" 2>/dev/null; }
for k in $(seq "$K0" "$N"); do
  arm=${PATTERN:$(( (k - 1) % ${#PATTERN} )):1}
  d=$OUT/run$k
  mkdir -p "$d"
  {
    echo "arm=$arm"
    echo "start=$(date +%s.%N)"
    echo "loadavg_start=$(cut -d' ' -f1-3 /proc/loadavg)"
  } > "$d/meta"
  if [ "$arm" = B ]; then
    env --default-signal=INT FASTRTPS_DEFAULT_PROFILES_FILE="$XML" \
      ros2 launch oomwoo_sim_support coverage_regression.launch.py executor:=reactive "$@" > "$d/launch.log" 2>&1 &
  else
    env --default-signal=INT \
      ros2 launch oomwoo_sim_support coverage_regression.launch.py executor:=reactive "$@" > "$d/launch.log" 2>&1 &
  fi
  lp=$!
  t0=$(date +%s)
  ok=0
  while [ $(( $(date +%s) - t0 )) -lt "$WAIT_S" ]; do
    if active lifecycle_manager_localization "$d/launch.log" && active lifecycle_manager_navigation "$d/launch.log"; then
      ok=1; break
    fi
    kill -0 "$lp" 2>/dev/null || break
    sleep 0.5
  done
  {
    echo "active=$ok"
    echo "waited_s=$(( $(date +%s) - t0 ))"
    echo "loadavg_end=$(cut -d' ' -f1-3 /proc/loadavg)"
  } >> "$d/meta"
  sleep "$HOLD_S"
  kill -INT "$lp" 2>/dev/null
  for _ in $(seq 40); do kill -0 "$lp" 2>/dev/null || break; sleep 0.5; done
  left=$(pgrep -f "[r]os2 launch oomwoo_sim_support|[g]z sim" | wc -l)
  if [ "$left" -gt 0 ]; then
    echo "$(date -Is) run $k: $left stack processes left after SIGINT; cleaning up" >> "$OUT/loop.log"
    bash "$KIT/tools/m11_kill_stack.sh" --no-loop >> "$OUT/loop.log" 2>&1
  fi
  wait "$lp" 2>/dev/null
  echo "$(date -Is) run $k arm=$arm active=$ok fail_send=$(grep -c 'failed to send response' "$d/launch.log")" >> "$OUT/loop.log"
  sleep 3
done
echo "$(date -Is) loop done" >> "$OUT/loop.log"
