#!/usr/bin/env bash
# bench/amcl/run.sh BAG_DIR OUT.json [replay.py arguments]: replay.py in the dev image
set -eu
BAG=$(realpath "$1") OUT=$(realpath -m "$2"); shift 2
K=$(cd "$(dirname "$0")/../.." && pwd)
exec docker run --rm --init --name "ohk-amcl-$$" -u "$(id -u):$(id -g)" -e HOME=/tmp -e ROS_DOMAIN_ID=$((80 + $$ % 20)) -e ROS_LOCALHOST_ONLY=1 \
  -e PYTHONDONTWRITEBYTECODE=1 -v "$K:/kit:ro" -v "$BAG:/bag:ro" -v "$(dirname "$OUT"):/out" -v "${OVL:-ohk-overlay-cab1}:/overlay:ro" \
  "${IMAGE:-makerspet/oomwoo:jazzy-dev}" bash -c 'source /opt/ros/jazzy/setup.bash; export FASTRTPS_DEFAULT_PROFILES_FILE=/kit/tools/fastdds_service_wait.xml
  python3 /kit/bench/amcl/replay.py /bag "/out/$0" "$@"' "$(basename "$OUT")" "$@"
