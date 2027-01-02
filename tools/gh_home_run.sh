#!/usr/bin/env bash
# tools/home_from.sh as a job of the fork's sim-ab workflow. Env: WORLD = a list of places in bench/dock, ARGS = launch args.
# Sourced, so that the arguments are not on this process's command line: home_from.sh ends leftover nodes by name.
# shellcheck disable=SC2086
set -- ${ARGS:-}
source /kit/tools/home_from.sh < "/kit/bench/dock/$WORLD"
echo "rc=$?" > /out/rc
exit 0
