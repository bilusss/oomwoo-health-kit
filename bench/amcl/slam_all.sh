#!/usr/bin/env bash
# bench/amcl/slam_all.sh [WORLD...]: slam_toolbox in five worlds, three kinds of odometry, with and without loop closing. Two at a time.
# The map of a world comes from one recording, the run to localize from another. REPO: a checkout of oomwoo-ros2-tools with scan_odometry.
set -u
cd "$(dirname "$0")/../.."
export REPO
maps="living_room:data/scan/living_room sd_43f2fe58:data/scan/sd_43f2fe58 sd_4a785828:data/scan/sd_4a785828 sd_d41feb2e_day2:data/scan_omni/sd_d41feb2e sd_f9cb46b7_day2:data/real/sd_f9cb46b7"
if [ $# -gt 0 ]; then all=$maps maps=""; for m in $all; do case " $* " in *" ${m%%:*} "*) maps="$maps $m" ;; esac; done; fi
for m in $maps; do
  w=${m%%:*}
  [ -f "data/slam/$w.posegraph" ] || bash bench/amcl/slam.sh map "${m#*:}/bag" "$w" --rate 4 2>&1 | grep -E "serialized|name|Error|failed"
done
jobs_() {
  for m in $maps; do
    w=${m%%:*}
    for l in "" _noloop; do for o in sim wheel node; do [ -f "results/amcl/slam/${w}_$o$l.json.npz" ] || echo "$w $o ${l:-loop}"; done; done
  done
}
one() {
  w=$1 o=$2 l=$3; a=()
  [ "$l" = loop ] && l="" || a=(--set do_loop_closing=false)
  pose=$(sed -nE 's/.*x_pose:=(\S+) y_pose:=(\S+) yaw:=(\S+).*/\1,\2,\3/p' "data/bags/$w/launch.args")
  TAG=$l bash bench/amcl/slam.sh locate "data/bags/$w/bag" "$w" "$o" "--pose=$pose" --rate 3 "${a[@]}" 2>&1 | grep -E "\"name\"|over 30|Error|failed|only" | sed "s/^/$w$l: /"
}
export -f one
jobs_ | xargs -P 2 -L 1 bash -c 'one "$@"' _
