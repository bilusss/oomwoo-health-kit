#!/usr/bin/env bash
# bench/amcl/slam.sh map BAG_DIR NAME | slam.sh locate BAG_DIR NAME ODOM [slam.py arguments]: slam.py in the dev image.
# The pose graphs go to data/slam/NAME.{posegraph,data}, the results to results/amcl/slam/NAME_ODOM.json. REPO: a checkout of oomwoo-ros2-tools.
set -eu
K=$(cd "$(dirname "$0")/../.." && pwd)
WHAT=$1 BAG=$(realpath "$2") NAME=$3; shift 3
mkdir -p "$K/data/slam" "$K/results/amcl/slam"
if [ "$WHAT" = map ]; then ARGS=(map /bag "/maps/$NAME"); else ODOM=$1; shift; ARGS=(locate /bag "/maps/$NAME" "/out/${NAME}_$ODOM${TAG:-}.json" --odom "$ODOM"); fi
exec docker run --rm --init --name "ohk-slam-$$" -u "$(id -u):$(id -g)" -e HOME=/tmp -e ROS_DOMAIN_ID=$((80 + $$ % 20)) -e ROS_LOCALHOST_ONLY=1 \
  -e PYTHONDONTWRITEBYTECODE=1 ${REPO:+-v "$REPO/src/oomwoo_localization/oomwoo_localization:/loc:ro"} -v "$K:/kit:ro" -v "$BAG:/bag:ro" \
  -v "$K/data/slam:/maps" -v "$K/results/amcl/slam:/out" "${IMAGE:-makerspet/oomwoo:jazzy-dev}" bash -c 'source /opt/ros/jazzy/setup.bash
  export FASTRTPS_DEFAULT_PROFILES_FILE=/kit/tools/fastdds_service_wait.xml; python3 /kit/bench/amcl/slam.py "$@"' slam "${ARGS[@]}" "$@"
