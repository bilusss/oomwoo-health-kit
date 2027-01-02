#!/usr/bin/env bash
# Like gh_exp_fetch.sh, but downloads only the runs that are not here yet, so it can be used again and again while a series
# is still running.   tools/gh_exp_new.sh RUN_ID...
set -u
cd "$(dirname "$0")/.." || exit 1
R=bilusss/oomwoo-ros2-tools
for RUN in "$@"; do
  n=0
  while read -r a; do
    name=${a%%-*}; rest=${a#*-}; inst=${rest%%-*}; rest=${rest#*-}; label=${rest%-*}; run=${rest##*-}
    dest=results/fullstack/$name/$inst/$label/$run
    case "$run" in seq*) dest=results/fullstack/$name/$inst/${label}_$run ;; esac
    [ -e "$dest" ] && continue
    tmp=$(mktemp -d)
    if gh run download "$RUN" -R $R -n "$a" -D "$tmp" > /dev/null 2>&1; then
      mkdir -p "$(dirname "$dest")" && mv "$tmp" "$dest" && chmod 755 "$dest" && n=$((n + 1)) && echo "  $dest"
    else
      echo "  could not download $a"
    fi
  done < <(gh api "repos/$R/actions/runs/$RUN/artifacts" --paginate --jq '.artifacts[].name' | sort)
  echo "$RUN: $n new"
done
