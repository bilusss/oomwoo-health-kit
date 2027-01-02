#!/usr/bin/env bash
# 2027-01-02, two things after another on this PC, never more than two simulations at once:
#  1. the trips home with soft clearance costs, once the arm "new" of home1 is done
#  2. the coverage regression on slam_toolbox's pose and the bare wheels (branch exp-slam-localizer), once "old" is done
K=$(cd "$(dirname "$0")/.." && pwd)
IMG=makerspet/oomwoo:jazzy-dev
U="$(id -u):$(id -g)"
gone() { while docker ps --format '{{.Names}}' | grep -qx "$1"; do sleep 10; done; }
OVL="--tmpfs /overlay_ws:uid=$(id -u),gid=$(id -g),exec"
home_() {          # NAME CHECKOUT ARGS...
  n=$1 r=$2; shift 2; mkdir -p "$K/results/fullstack/home1/$n"
  # shellcheck disable=SC2086
  docker run --name "ohk-home-$n" -u "$U" -e HOME=/tmp -e ROS_DOMAIN_ID=$((60 + RANDOM % 30)) $OVL -v "$r:/arm:ro" -v "$K:/kit:ro" \
    -v "$K/results/fullstack/home1/$n:/out" $IMG bash -c 'bash /kit/tools/home_from.sh "$@" < /kit/bench/dock/home.places' _ "$@" > /dev/null 2>&1
}
slam_() {          # WORLD MAP LABEL
  o=$K/results/fullstack/slam1/1/$3/run1; [ -e "$o" ] && return; mkdir -p "$o"
  # shellcheck disable=SC2086
  docker run --name "ohk-slamrun-$3" -u "$U" -e HOME=/tmp -e WORLD="$1" -e EXECUTOR=reactive \
    -e ARGS="tactile:=true tactile_disc:=0.0 odom_source:=robot_wheels localizer:=slam_toolbox slam_map:=/maps/$2" $OVL \
    -v "$HOME/projects/oomwoo-ros2-tools-slamloc:/arm:ro" -v "$K:/kit:ro" -v "$K/data/slam:/maps:ro" -v "$o:/out" $IMG bash /kit/tools/gh_exp_run.sh > /dev/null 2>&1
}
( gone ohk-home-new; home_ soft "$HOME/projects/oomwoo-ros2-tools-dock" nav2_params_file:=/kit/bench/dock/nav2_soft.yaml ) &
( gone ohk-home-old; slam_ living_room living_room lr_reactive; slam_ sd:sd_43f2fe58 sd_43f2fe58 a43f2fe58_r; slam_ sd:sd_4a785828 sd_4a785828 a4a785828_r
  slam_ sd:sd_d41feb2e sd_d41feb2e_day2 ad41feb2e_r; slam_ sd:sd_f9cb46b7 sd_f9cb46b7_day2 af9cb46b7_r ) &
wait
echo "$(date -Is) night2 done"
