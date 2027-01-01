#!/usr/bin/env bash
# Carry the robot off eight times and have it find its dock (seek_probe.py), for the fork-only GitHub Actions workflow
# (sim-ab.yml, "script": "gh_seek_run.sh"), INSIDE makerspet/oomwoo:jazzy-dev: the arm's oomwoo-ros2-tools checkout at
# /arm (read-only), this kit at /kit, output in /out.
# Env: WORLD (sd:<name>, places in worlds/sd/<name>/seek.places), ARGS (launch args), PROBE (more arguments for seek_probe.py).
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
N=${WORLD#sd:}; D=/kit/worlds/sd/$N
MOUTH=$(sed -E 's/.*dock_x:=(\S+) dock_y:=(\S+) dock_yaw_deg:=(\S+).*/\1 \2 \3/' "$D/dock.args")
echo "$(date -Is) start world=$WORLD args=$ARGS" > /out/loop.log
# shellcheck disable=SC2086
env --default-signal=INT ros2 launch oomwoo_sim_support dock_cycle.launch.py "world:=$D/${N}_dock.world" "map:=$D/${N}_dock.yaml" \
  $(cat "$D/dock.args") accept_confidence:=2.0 $ARGS > /out/cov.log 2>&1 &
lp=$!
# shellcheck disable=SC2086
timeout "${WALL:-14400}" python3 /kit/tools/seek_probe.py --out /out/seek.jsonl --dock $MOUTH "--places=$(cat "$D/seek.places")" \
  ${PROBE:-} > /out/probe.out 2>&1
rc=$?
kill -INT $lp 2>/dev/null
for _ in $(seq 40); do kill -0 $lp 2>/dev/null || break; sleep 0.5; done
kill -KILL $lp 2>/dev/null
echo "rc=$rc" > /out/rc
echo "$(date -Is) done rc=$rc $(wc -l < /out/seek.jsonl) places" >> /out/loop.log
tail -1 /out/loop.log
exit 0
