# M20-M21: map-wide pass lattice in the coverage planner

Branch `coverage-row-lattice` in oomwoo-ros2-tools. Arm 1 = lattice, arm 2 = jazzy 7ca8ef5, run in pairs at the same
time, both with the M19 Fast DDS service profile. Summary: `python3 bench/fullstack/m20_lattice_ab.py m20|m21`;
contacts by place and object: `python3 bench/fullstack/contact_map.py m21 lr_reactive`; offline bench:
`bench/planner/` (`plan_bench.py`, `variants.py`, `draw_plans.py`, `miss_map.py`).

## Offline bench

The per-cell planner starts each cell's passes on the cell's first row and adds one on its last row, so neighbouring
cells run passes a few cm apart (living_room: 238 waypoints, 91 m of plan for an ideal path of 34 m). With the passes
on one map-wide lattice the bench model gives living_room eff@90 0.455 -> 0.715 (v1) / 0.604 (v2), test_room
0.892 -> 0.939. Cell order (path length, 2-opt) and merging stacked cells changed eff@90 by less than the noise.

## M20: lattice v1 (23fe64d)

v1 tried every lattice offset for both orientations and kept the cheapest; in living_room that was all-horizontal.

| label | build | reached 90 % | eff@90 median | contact s/run |
|---|---|---|---|---|
| lr_reactive | v1 | 3/8 | 0.614 | 45 |
| lr_reactive | jazzy | 6/8 | 0.494 | 25 |
| tr_reactive | v1 | 6/6 (pass 6/6) | 0.900 | 16 |
| tr_reactive | jazzy | 6/6 (pass 6/6) | 0.896 | 4 |

Two causes found in living_room: the narrow cell between the chair legs got short cross passes (about 25 s of
contact per run there), and the pass of the thin strip along the bottom wall sat in the strip's middle, 0.2 m from
the neighbour's lattice pass, so the executor skipped it as already clean.

## M21: lattice v2 (afb0aa6)

v2 keeps the orientation the old planner picks and tries the offsets within it; a thin strip with one obstacle side
gets its pass on that side.

| label | build | reached 90 % | eff@90 median | contact s/run |
|---|---|---|---|---|
| lr_reactive | v2 | 4/8 | 0.567 | 52 |
| lr_reactive | jazzy | 7/8 | 0.479 | 27 |
| lr_nav2 | v2 | 3/5 | 0.598 | 50 |
| lr_nav2 | jazzy | 3/5 | 0.468 | 27 |
| tr_nav2 | v2 | 4/4 (pass 4/4) | 0.924 | 13 |
| tr_nav2 | jazzy | 4/4 (pass 4/4) | 0.911 | 1 |

v2 still doubles the contact time and reaches 90 % less often in living_room (one run ended at 0.791). The contacts
moved: in living_room v2 spends about 29 s per run around (+0.5, -0.5), against MaleVisitorSit and LampAndStand
(jazzy: no hot spot above 5 s). Not ready for a PR; next step is to find which lattice passes run into that spot.
