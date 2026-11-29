#!/usr/bin/env bash
# M11: stop everything a hung run left in this container (run inside ohk-sim-<i>): the loop, the wrappers, the tracer,
# every process under `ros2 launch` (TERM, then KILL after 10 s), then the launch itself.
if [ "${1:-}" != "--no-loop" ]; then         # --no-loop: called by m11_loop.sh between runs (leave the loop and tracer)
  for p in $(pgrep -f "[m]11_loop.sh"); do kill -KILL "$p"; done
  for p in $(pgrep -f "[r]un_coverage_"); do kill -KILL "$p"; done
  pgrep -f "[w]edge_trace.py" | xargs -r kill -KILL
fi
L=$(pgrep -f "[r]os2 launch oomwoo_sim_support")
desc() { for c in $(pgrep -P "$1"); do echo "$c"; desc "$c"; done; }
if [ -n "$L" ]; then
  kids=$(for l in $L; do desc "$l"; done)
  [ -n "$kids" ] && kill -TERM $kids 2>/dev/null
  for _ in $(seq 10); do sleep 1; alive=$(for k in $kids; do kill -0 "$k" 2>/dev/null && echo "$k"; done); [ -z "$alive" ] && break; done
  [ -n "$alive" ] && kill -KILL $alive 2>/dev/null
  kill -KILL $L 2>/dev/null
fi
pgrep -f "[g]z sim" | xargs -r kill -KILL
pgrep -f "[r]egression_runner" | xargs -r kill -KILL
sleep 1
echo "left: $(pgrep -fa '[r]os2|[g]z sim|[o]omwoo|[n]av2' | wc -l) processes"
