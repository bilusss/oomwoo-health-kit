#!/usr/bin/env bash
# One dock cycle run for the fork-only GitHub Actions workflow (sim-ab.yml, "script": "gh_dock_run.sh"), INSIDE
# makerspet/oomwoo:jazzy-dev: the arm's oomwoo-ros2-tools checkout at /arm (read-only), this kit at /kit, output in /out.
# Env: WORLD (test_room | sd:<name>, the flats have a big dock: bench/worldgen/add_dock.py), EXECUTOR, ARGS (launch args),
# PROBE (more arguments for dock_probe.py).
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
WARGS="" MOUTH=""
case "$WORLD" in
  test_room) ;;
  sd:*)
    N=${WORLD#sd:}; D=/kit/worlds/sd/$N
    [ -f "$D/${N}_dock.world" ] || { echo "no $D/${N}_dock.world"; echo "rc=3" > /out/rc; exit 0; }
    WARGS="world:=$D/${N}_dock.world map:=$D/${N}_dock.yaml $(cat "$D/dock.args")"
    MOUTH="--dock $(sed -E 's/.*dock_x:=(\S+) dock_y:=(\S+) dock_yaw_deg:=(\S+).*/\1 \2 \3/' "$D/dock.args")" ;;
  *) echo "unknown WORLD $WORLD"; echo "rc=3" > /out/rc; exit 0 ;;
esac
echo "$(date -Is) start world=$WORLD executor=$EXECUTOR args=$ARGS" > /out/loop.log
# shellcheck disable=SC2086
env --default-signal=INT ros2 launch oomwoo_sim_support dock_cycle.launch.py $WARGS "executor:=$EXECUTOR" $ARGS > /out/cov.log 2>&1 &
lp=$!
python3 /kit/bench/fullstack/wedge_trace.py --seconds 14400 --out /out/trace.jsonl > /out/trace.out 2>&1 &
tp=$!
# shellcheck disable=SC2086
timeout "${WALL:-14400}" python3 /kit/tools/dock_probe.py --limit 7200 --out /out/dock.jsonl $MOUTH ${PROBE:-} > /out/probe.out 2>&1
rc=$?
kill -TERM $tp 2>/dev/null; kill -INT $lp 2>/dev/null
for _ in $(seq 40); do kill -0 $lp 2>/dev/null || break; sleep 0.5; done
kill -KILL $lp $tp 2>/dev/null
echo "rc=$rc" > /out/rc
echo "$(date -Is) done rc=$rc $(tail -1 /out/dock.jsonl | cut -c1-400)" >> /out/loop.log
tail -1 /out/loop.log
exit 0
