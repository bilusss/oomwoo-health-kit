#!/usr/bin/env bash
# How far are these runs of the fork's sim-ab workflow?   tools/gh_state.sh RUN_ID...
for r in "$@"; do
  gh api "repos/bilusss/oomwoo-ros2-tools/actions/runs/$r/jobs?per_page=100" --jq \
    '[(.jobs|length), ([.jobs[]|select(.status=="completed")]|length), ([.jobs[]|select(.status=="in_progress")]|length), ([.jobs[]|select(.status=="queued")]|length), ([.jobs[]|select(.conclusion=="failure")]|length)] | "jobs \(.[0]), done \(.[1]), running \(.[2]), waiting \(.[3]), failed \(.[4])"' | sed "s/^/$r  /"
done
