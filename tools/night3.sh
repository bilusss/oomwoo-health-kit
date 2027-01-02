#!/usr/bin/env bash
# After night2.sh's arm "soft": the old dock_cycle (without backing out) with the soft clearance costs.   night3.sh OLD_CHECKOUT
K=$(cd "$(dirname "$0")/.." && pwd)
until grep -q '^done' "$K/results/fullstack/home1/soft/home.jsonl" 2>/dev/null && ! docker ps --format '{{.Names}}' | grep -qx ohk-home-soft; do sleep 10; done
mkdir -p "$K/results/fullstack/home1/oldsoft"
docker run --name ohk-home-oldsoft -u "$(id -u):$(id -g)" -e HOME=/tmp -e ROS_DOMAIN_ID=63 --tmpfs "/overlay_ws:uid=$(id -u),gid=$(id -g),exec" -v "$1:/arm:ro" -v "$K:/kit:ro" \
  -v "$K/results/fullstack/home1/oldsoft:/out" makerspet/oomwoo:jazzy-dev bash -c 'bash /kit/tools/home_from.sh nav2_params_file:=/kit/bench/dock/nav2_soft.yaml < /kit/bench/dock/home.places' > /dev/null 2>&1
echo "$(date -Is) night3 done"
