#!/usr/bin/env bash
# Local work that has to wait until the LLM tests on this PC (~/projects/qwen4-bench) are over. Unattended:
#   systemd-run --user --unit=ohk-after-llm --working-directory="$HOME/projects/oomwoo-health-kit" bash tools/after_llm.sh
# Progress: results/after_llm/log      Stop: systemctl --user stop ohk-after-llm
#
# It waits until the PC has been free for QUIET_MIN minutes: no qwen4-*/glimmer-* unit, no test server on port 8095, no model
# loaded in the agent panel (llama-swap), GPU idle, and no file results/after_llm/hold (somebody else has priority). Then, with the image as it was published (no overlay):
#   1. docker pull makerspet/oomwoo:jazzy-dev (the maintainer rebuilt it on 2026-12-27); the old one stays as oomwoo-dev-old
#   2. deploy/smoke_test.sh
#   3. one coverage run in each world -> results/fullstack/img1
# If the tests come back while something of ours runs, that container is stopped and the step starts again after the next quiet
# spell. Only containers named ohk-after-* are ever touched.
set -uo pipefail
cd "$(dirname "$0")/.."
K=$PWD
IMAGE=makerspet/oomwoo:jazzy-dev
OUT=$K/results/after_llm
QUIET_MIN=${QUIET_MIN:-10}
mkdir -p "$OUT"
log() { echo "$(date '+%F %T') $*" | tee -a "$OUT/log"; }

busy() {  # prints the reason and returns 0 while the PC belongs to somebody else
  local u g
  [ -e "$OUT/hold" ] && { echo "on hold: $(head -1 "$OUT/hold")"; return 0; }
  u=$(systemctl --user list-units --plain --no-legend --state=active,activating,deactivating 'qwen4-*.service' 'glimmer-*.service' \
      | awk '{print $1}' | tr '\n' ' ')
  [ -n "$u" ] && { echo "LLM tests: $u"; return 0; }
  ss -ltn 2>/dev/null | grep -q '127.0.0.1:8095 ' && { echo "a test server on port 8095"; return 0; }
  curl -s -m 5 http://127.0.0.1:8090/running | grep -q '"model"' && { echo "the agent panel has a model loaded"; return 0; }
  [ -n "${IGNORE_GPU:-}" ] && return 1       # these steps need only the CPU
  g=$(nvidia-smi --query-gpu=utilization.gpu --format=csv,noheader,nounits 2>/dev/null | head -1)
  [ "${g:-0}" -gt 25 ] && { echo "GPU at $g %"; return 0; }
  return 1
}

wait_quiet() {
  local since=0 why last=""
  while :; do
    if why=$(busy); then
      since=0
      [ "${why%% *}" != "${last%% *}" ] && log "waiting: $why"
      last=$why
    else
      [ "$since" = 0 ] && since=$(date +%s)
      [ $(( $(date +%s) - since )) -ge $(( QUIET_MIN * 60 )) ] && return 0
    fi
    sleep 30
  done
}

guarded() {  # guarded NAME... : wait for our containers; if the PC is needed, stop them and return 1
  local n
  while docker ps --format '{{.Names}}' | grep -q '^ohk-after-'; do
    if [ -e "$OUT/hold" ] || systemctl --user is-active -q 'qwen4-*.service' 'glimmer-*.service' || ss -ltn | grep -q '127.0.0.1:8095 '; then
      log "the PC is needed: stopping $*"
      for n in "$@"; do docker rm -f "ohk-after-$n" >/dev/null 2>&1; done
      return 1
    fi
    sleep 20
  done
  return 0
}

log "started, pid $$"
wait_quiet
log "LLM tests are over, the PC has been free for $QUIET_MIN min"

# 1. the image
docker image inspect oomwoo-dev-old:2026-10-20 >/dev/null 2>&1 || docker tag "$IMAGE" oomwoo-dev-old:2026-10-20
if docker pull -q "$IMAGE" > "$OUT/pull.out" 2>&1; then
  log "pulled $(docker inspect -f '{{.Created}} {{index .RepoDigests 0}}' "$IMAGE")"
else
  log "PULL FAILED: $(tail -1 "$OUT/pull.out")"; exit 1
fi

# 2. the smoke test, as published
until docker run -d --name ohk-after-smoke --shm-size=2g "$IMAGE" \
        bash /ros_ws/src/oomwoo-ros2-tools/deploy/smoke_test.sh >/dev/null && guarded smoke; do
  docker rm -f ohk-after-smoke >/dev/null 2>&1; wait_quiet
done
docker logs ohk-after-smoke > "$OUT/smoke.out" 2>&1
log "smoke test exit $(docker inspect -f '{{.State.ExitCode}}' ohk-after-smoke): $(grep -c '^  PASS' "$OUT/smoke.out") passed, $(grep -c '^  FAIL' "$OUT/smoke.out") failed"
docker rm ohk-after-smoke >/dev/null

# 3. coverage with the packages the image came with (an empty arm = no overlay)
mkdir -p "$OUT/empty_arm/src"
sim() {  # sim NAME WORLD EXECUTOR LABEL
  local d=$K/results/fullstack/img1/1/$4/run1
  mkdir -p "$d"
  docker run -d --name "ohk-after-$1" --shm-size=2g -u "$(id -u):$(id -g)" -e HOME=/tmp --tmpfs /overlay_ws:exec,mode=1777 \
    -v "$OUT/empty_arm:/arm:ro" -v "$K:/kit:ro" -v "$d:/out" -e WORLD="$2" -e EXECUTOR="$3" -e ARGS= \
    "$IMAGE" bash /kit/tools/gh_exp_run.sh >/dev/null
}
for pair in "living_room reactive lr_reactive test_room nav2 tr_nav2"; do
  # shellcheck disable=SC2086
  set -- $pair
  until sim a "$1" "$2" "$3" && sim b "$4" "$5" "$6" && guarded a b; do
    docker rm -f ohk-after-a ohk-after-b >/dev/null 2>&1; wait_quiet
  done
  docker rm ohk-after-a ohk-after-b >/dev/null 2>&1
  for l in "$3" "$6"; do log "$l: $(tail -1 "$K/results/fullstack/img1/1/$l/run1/loop.log" 2>/dev/null)"; done
done
log "DONE"
