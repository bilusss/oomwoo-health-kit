#!/usr/bin/env bash
# M11: living_room wedge study on stock oomwoo-ros2-tools (image /ros_ws, no overlay).
# Containers must be up with OHK_RES_SUB=m11 and no overlay:  tools/sim.sh down && OHK_RES_SUB=m11 tools/sim.sh up 2
# B runs (patched planner): WANT_OVL=<sha> and containers up with OHK_OVERLAY=1 OHK_OVERLAY_VOL=ohk-overlay-m11.
#   tools/m11_campaign.sh LABEL1 EXEC1 N1 LABEL2 EXEC2 N2
# Starts tools/m11_loop.sh detached in ohk-sim-1 and ohk-sim-2, 60 s apart (session starts load the host).
set -euo pipefail
cd "$(dirname "$0")/.."
L1=$1 E1=$2 N1=$3 L2=$4 E2=$5 N2=$6
for i in 1 2; do
  m=$(docker inspect -f '{{range .Mounts}}{{if eq .Destination "/results"}}{{.Source}}{{end}}{{end}}' ohk-sim-$i)
  case "$m" in */results/fullstack/m11/$i) ;; *) echo "ohk-sim-$i /results is $m, not m11/$i; abort"; exit 2 ;; esac
  if [ -n "${WANT_OVL:-}" ]; then        # B runs: the patched overlay (OHK_OVERLAY=1 OHK_OVERLAY_VOL=...) at this commit
    o=$(docker exec ohk-sim-$i cat /overlay/.overlay_built 2>/dev/null || echo none)
    [ "$o" = "$WANT_OVL" ] || { echo "ohk-sim-$i overlay is $o, not $WANT_OVL; abort"; exit 2; }
  elif docker exec ohk-sim-$i test -e /overlay/install; then echo "ohk-sim-$i has the overlay mounted; abort"; exit 2; fi
done
docker exec -d ohk-sim-1 bash /ws/src/oomwoo_health_kit/tools/m11_loop.sh "$L1" "$E1" "$N1"
echo "$(date -Is) started ohk-sim-1 $L1 $E1 x$N1"
sleep 60
docker exec -d ohk-sim-2 bash /ws/src/oomwoo_health_kit/tools/m11_loop.sh "$L2" "$E2" "$N2"
echo "$(date -Is) started ohk-sim-2 $L2 $E2 x$N2"
