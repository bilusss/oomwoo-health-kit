#!/usr/bin/env bash
# bench/amcl/sweep.sh ROUND BAG... [-- replay.py arguments]: the settings of settingsROUND.sh on several recordings -> results/amcl/ROUND/<bag><TAG>.json
set -euo pipefail
cd "$(dirname "$0")/../.."
R=$1; shift; BAGS=(); while [ $# -gt 0 ] && [ "$1" != -- ]; do BAGS+=("$1"); shift; done; [ $# -gt 0 ] && shift
# shellcheck disable=SC1090
source "bench/amcl/settings$R.sh"
mkdir -p "results/amcl/$R"
for b in "${BAGS[@]}"; do
  pose=$(sed -nE 's/.*x_pose:=(\S+) y_pose:=(\S+) yaw:=(\S+).*/\1,\2,\3/p' "data/bags/$b/launch.args"); [ -n "$pose" ] || pose=0,0,0
  echo "== $b from $pose $*"
  bash bench/amcl/run.sh "data/bags/$b/bag" "results/amcl/$R/$b${TAG:-}.json" "${SETTINGS[@]}" --copies "${COPIES:-2}" "--pose=$pose" --bumps "/kit/data/bags/$b/trace.jsonl" "$@" 2>&1 | grep -v "Visit https"
done
