#!/usr/bin/env bash
# M11 B: when the stock loop of an instance is done, recreate that container with the patched overlay (ohk-overlay-m11,
# held-bumper pocket at the robot) and start the same loop there. Instance 1 = reactive x12, instance 2 = nav2 x8.
set -u
cd "$(dirname "$0")/.."
WANT=${WANT_OVL:?WANT_OVL=<overlay sha>}
export OHK_RES_SUB=m11 OHK_OVERLAY=1 OHK_OVERLAY_VOL=ohk-overlay-m11
start() {   # instance label executor n
  local i=$1
  until grep -q "loop done" "results/fullstack/m11/$i/$5/loop.log" 2>/dev/null; do sleep 30; done
  echo "$(date -Is) inst $i: $5 done; recreating with the overlay"
  tools/sim.sh up "$i" 2>&1 | grep -v Visit
  o=$(docker exec ohk-sim-$i cat /overlay/.overlay_built 2>/dev/null || echo none)
  [ "$o" = "$WANT" ] || { echo "$(date -Is) inst $i overlay is $o, not $WANT; abort"; return 1; }
  docker exec -d ohk-sim-$i bash /ws/src/oomwoo_health_kit/tools/m11_loop.sh "$2" "$3" "$4"
  echo "$(date -Is) inst $i: started $2 $3 x$4"
}
start 1 patched_reactive reactive 12 stock_reactive
start 2 patched_nav2 nav2 8 stock_nav2
until grep -q "loop done" results/fullstack/m11/1/patched_reactive/loop.log 2>/dev/null \
   && grep -q "loop done" results/fullstack/m11/2/patched_nav2/loop.log 2>/dev/null; do sleep 60; done
echo "$(date -Is) m11b chain done"
