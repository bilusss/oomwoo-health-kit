#!/usr/bin/env bash
# One dock cycle run INSIDE an ohk-sim-<i> container: launches dock_cycle.launch.py, runs dock_probe.py.
#   dock_run.sh LABEL RUN [launch args...]      Env: PROBE = more arguments for dock_probe.py
# Output: /results/LABEL/runK/{dock.jsonl,probe.out,cov.log}
LABEL=$1 K=$2; shift 2
source /opt/ros/jazzy/setup.bash; source /ros_ws/install/setup.bash
source /overlay/install/local_setup.bash
set -uo pipefail
export ROS_LOCALHOST_ONLY=1 LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe
KIT=/ws/src/oomwoo_health_kit; d=/results/$LABEL/run$K; mkdir -p "$d"
echo "$(date -Is) $LABEL run$K args: $* overlay $(cat /overlay/.overlay_built)" >> "/results/$LABEL/loop.log"
env --default-signal=INT ros2 launch oomwoo_sim_support dock_cycle.launch.py "$@" > "$d/cov.log" 2>&1 &
lp=$!
# shellcheck disable=SC2086
timeout 7200 python3 "$KIT/tools/dock_probe.py" --out "$d/dock.jsonl" ${PROBE:-} > "$d/probe.out" 2>&1
rc=$?
kill -INT $lp 2>/dev/null
for _ in $(seq 60); do kill -0 $lp 2>/dev/null || break; sleep 0.5; done
kill -KILL $lp 2>/dev/null
bash "$KIT/tools/m11_kill_stack.sh" --no-loop > /dev/null 2>&1
pkill -f "[d]ock_detector|[d]ock_drive|[b]attery_sim|[d]ock_cycle|[i]r_beacon" 2>/dev/null
echo "$(date -Is) $LABEL run$K done rc=$rc $(tail -1 "$d/dock.jsonl" | cut -c1-300)" >> "/results/$LABEL/loop.log"
sleep 5
