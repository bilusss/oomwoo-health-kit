#!/usr/bin/env bash
# Queue of jobs_run.sh runs, one line per instance (host side). Usage: jobs_chain.sh  (ohk-sim-1 and -2 must be up)
K=$(cd "$(dirname "$0")/.." && pwd)
one() { # INSTANCE LABEL WORLD EXEC RUN JOBS...
  local i=$1; shift
  docker exec -u "$(id -u):$(id -g)" -e HOME=/tmp -e PYTHONDONTWRITEBYTECODE=1 \
    -e FASTRTPS_DEFAULT_PROFILES_FILE=/ws/src/oomwoo_health_kit/tools/fastdds_service_wait.xml "ohk-sim-$i" \
    bash /ws/src/oomwoo_health_kit/tools/jobs_run.sh "$@"
}
( one 1 tr_reactive test_room reactive 1 full 0.3 full full
  one 1 tr_nav2 test_room nav2 1 full 0.3 full
  one 1 tr_reactive test_room reactive 2 full 0.6 full full ) &
( one 2 lr_reactive living_room reactive 1 full 0.3 full full
  one 2 lr_nav2 living_room nav2 1 full 0.3 full
  one 2 lr_reactive living_room reactive 2 full 0.6 full full ) &
wait
echo "chain done $(date -Is)"
