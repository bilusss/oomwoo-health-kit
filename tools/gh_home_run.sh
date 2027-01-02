#!/usr/bin/env bash
# tools/home_from.sh as a job of the fork's sim-ab workflow. Env: WORLD = a list of places in bench/dock, ARGS = launch args.
bash /kit/tools/home_from.sh ${ARGS:-} < "/kit/bench/dock/$WORLD"
echo "rc=$?" > /out/rc
exit 0
