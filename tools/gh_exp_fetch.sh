#!/usr/bin/env bash
# Download a sim-ab workflow run's artifacts (fork bilusss/oomwoo-ros2-tools) into results/fullstack/<name>/<inst>/<label>/
# runN/, the layout the local chains write, so bench/fullstack/* works unchanged.  Usage: tools/gh_exp_fetch.sh RUN_ID
set -eu
cd "$(dirname "$0")/.."
RUN=$1
TMP=$(mktemp -d)
gh run download "$RUN" -R bilusss/oomwoo-ros2-tools -D "$TMP"
for d in "$TMP"/*/; do
  a=$(basename "$d")                       # <name>-<inst>-<label>-run<k>
  name=${a%%-*}; rest=${a#*-}; inst=${rest%%-*}; rest=${rest#*-}; label=${rest%-run*}; run=${rest##*-}
  dest=results/fullstack/$name/$inst/$label/$run
  # a sequence artifact (<...>-seq<j>, made by gh_exp_seq.sh) holds run1..runN: keep it whole as <label>_seq<j>
  case "$run" in seq*) dest=results/fullstack/$name/$inst/${label}_$run ;; esac
  mkdir -p "$(dirname "$dest")"
  [ -e "$dest" ] && { echo "exists, skipped: $dest"; continue; }
  mv "$d" "$dest"
done
echo "fetched run $RUN into results/fullstack/"
