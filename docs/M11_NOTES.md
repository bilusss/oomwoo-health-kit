# M11 working notes: where the robot loses coverage in living_room (stock oomwoo-ros2-tools)

Started 2026-11-29 00:50. Asked for in makerspet/oomwoo#81: the maintainer wants a repeatable living_room wedge reported as an
issue on oomwoo-ros2-tools with a spatially verified repro; Valdi320's pilot (one run per executor, both below the 90 % gate)
found held-bumper events at the same waypoint indices but had no coordinates yet.

## Setup
- Containers `ohk-sim-1/2` recreated with `OHK_RES_SUB=m11` and no overlay: the image's `/ros_ws` is stock jazzy 338e437
  (md5 of planner, meter, runner, regression launch and wrapper checked against `origin/jazzy`).
- One run = upstream `deploy/run_coverage_livingroom.sh` settings (stock living_room world and map, spawn (0.32, 1.59),
  `robot_radius:=0.18`) through `tools/m11_run_coverage_regression.sh`, a copy of the upstream wrapper with the SIGINT fix of
  makerspet/oomwoo-ros2-tools#5 (without it the wrapper never returns after the score, see below). `tools/m11_loop.sh`.
- `bench/fullstack/wedge_trace.py` alongside: plan, ground-truth pose (10 Hz), AMCL pose, bumper contacts with the touched
  collision's name and the contact point (x, y, z from run 3 of the reactive batch on), `/cmd_vel`, odometry, `/rosout` of the
  planner, Nav2 servers and meter.
- Analysis: `bench/fullstack/m11_wedge.py` (contact and immobile clusters, skips, peel-offs), `bench/fullstack/m11_cover.py`
  (replays the coverage_meter on the traced pose, checks it against the run's report, splits the uncovered floor by the
  planner's no-go pockets), `bench/fullstack/m11_geometry.py` (plan segments vs the planner mask, coverage ceiling,
  contacts vs map), `bench/fullstack/m11_ab.py` (A/B table). Map copy in `docs/m11/`.

## The wrapper hang (published as makerspet/oomwoo-ros2-tools#5)
`ros2 launch ... &` in a non-interactive bash starts with SIGINT ignored (SigIgn 0x1001006); launch only reacts to signals
through `signal.set_wakeup_fd`, which needs a Python handler, so `kill -INT $LAUNCH_PID` is ignored and `wait` never returns.
A/B in the container (`tools/m11_sigint_ab.sh`): stock still running 60 s after SIGINT; with `env --default-signal=INT` it
exits after 6 s. The fixed wrapper returns 11 s after the score.

## Stock results (2026-11-29 00:50-02:21; 12 reactive runs on inst 1, 8 nav2 runs on inst 2)
`bench/fullstack/m11_cover.py`, `bench/fullstack/m11_wedge.py`; figures `docs/m11/stock_uncovered.png`, `docs/m11/stock_contacts.png`.
- Coverage: reactive mean 0.872 (0.841-0.887), nav2 mean 0.872 (0.857-0.892); 0/12 and 0/8 reach the 90 % gate; all end `sweep_complete`.
  The replay of the meter on the traced pose matches every report to within 0.003.
- One plan in every run (238 waypoints): the stock living_room run is deterministic up to the first contacts.
- Repeatable spots, runs with a bumper contact on that object within 0.6 m (reactive / nav2):
  - (-1.14, +1.91), alcove between Bookshelf and TVStand: 12/12, 8/8; first contact 18-23 s / 12-31 s after the plan starts;
    ~18 s / ~13 s per run "pressed and not moving" (linear speed commanded, net displacement < 5 cm over 4 s, each episode
    >= 4 s; all of it overlaps contacts here). Contact heights (0.012 / 0.055 / 0.079 m) are the bumper's bottom, middle
    and top (floor_clearance 0.0125, body 0.0665), not a property of the obstacle.
  - (+0.10, +1.80), first sweep row along the TV stand: TVStand 12/12 (4.7 s after the plan starts), 4/8.
  - (+1.81, +1.93) cabinet 9/12, 8/8; (-0.64, -1.75) Sofa 10/12, 8/8; (-1.40, -0.79) LampAndStand 8/12, 6/8;
    (+1.03, +0.07) Chair 9/12, 6/8. Red ball touched in 9/12 reactive runs (not on the map, moves).
  - Robot median position at the stock peel-offs blamed on Valdi320's waypoints: wp7 (-1.39, 1.92), wp9 (-1.48, 1.84),
    wp20 (-0.84, 1.80) although wp20 is at (0.63, 1.77), wp32 (1.83, 1.83).
- Contacts vs map (`m11_geometry.py`): median distance from a contact point to the nearest non-free cell centre 1-7 cm per
  object, except TVStand: 96 of 642 reactive rows (x -0.14..0.11, y 1.973) are 8-25 cm from any non-free cell. The map has
  open floor under the middle of the TV stand (x -0.2..0.2, y 2.0..2.35); the collision body is solid with its front at
  y 1.973; the first row is planned at y 1.819, driven at 1.79-1.80, so the bumper (0.1745 m) touches it. 20 Bookshelf rows
  in the alcove (y 2.005) are also > 8 cm away.
- Why (reactive): 19 of the 237 plan segments leave the planner's own inflated-free mask (5 mm sampling), 14 of them shorter
  than `min_transit_len` (0.7 m) and 2 more at 0.70, so driven straight on /cmd_vel. Robot centre closer than 0.1745 m to
  an occupied cell edge on 78 % of the alcove entry wp4 -> wp5, 59 % of the exit wp6 -> wp7 (-1.024, 2.169) -> (-1.624,
  1.869), 73 % of the cabinet exit wp31 -> wp32. (In the meter's 3-cell diamond inflation: 6 / 33 / 55 %.) wp1 -> wp2 is
  92 % in planner-blocked cells but never within 0.1745 m of an occupied cell: not a cause. Waypoints are all on the mask.
- Held-bumper peel-offs: 113 in 12 reactive runs (9.4/run). Each one puts a 0.45 m no-go pocket on the waypoint being driven
  to, not on the contact: median robot-to-pocket distance 0.66 m, more than the pocket radius in 63 of 113 (the pocket does not
  even contain the contact). Of the serviceable floor left uncovered at the end, 38 % (reactive) / 32 % (nav2) lies inside
  those far pockets: 4.9 / 4.1 coverage points, more than the 2.8 missing to the gate (an upper bound: with fix A, 145
  cells per run in the same places stay uncovered anyway).
- Coverage ceiling from the planner's inflation (4 cells for robot_radius 0.18 vs the meter's 3 for 0.1745): 0.965, the
  rest of the 5450 serviceable cells is between the table legs; not the main loss.

## Fixes under test (local branches in ~/projects/oomwoo-ros2-tools, not pushed)
- A `held-bumper-zone-at-robot` 3f5482a: the peel-off pocket goes on the robot's pose (`_peel_off_zone`). Overlay volume
  `ohk-overlay-m11`; labels `patched_reactive` (inst 1, x12), `patched_nav2` (inst 2, x8); `tools/m11b_chain.sh`.
- B `reactive-transit-off-mask` 6f05c06: a reactive hop whose straight line leaves the free mask goes to Nav2
  (`_segment_on_mask`). Overlay `ohk-overlay-m11b`; label `fixB_reactive` (x6 per instance); `tools/m11c_chain.sh`.

## A/B results (2026-11-29 02:21-04:38; `bench/fullstack/m11_ab.py`, `m11_cover.py`; figure `docs/m11/ab_uncovered.png`)
Runs where the planner never reached waypoint 10 are left out: Nav2 did not come up (controller_server logged "failed to send
response to /controller_server/change_state (timeout)", lifecycle_manager_navigation stayed at "Configuring controller_server"
until shutdown, navigate_to_pose never appeared; the runner then ends on `plateau` at coverage 0.009 with
`measurement_valid: true`). That happened in 3 of the 32 overlay runs and none of the 20 stock runs (patched_reactive run 5,
fixB_reactive inst 1 run 1 and inst 2 run 4).

| | coverage mean (range) | 90 % reached | final efficiency | peel-offs / run | skips / run | sweep + gap-fill, sim s (median) |
|---|---|---|---|---|---|---|
| stock reactive (12) | 0.872 (0.841-0.887) | 0/12 | 0.533 | 9.4 | 8.8 | 397 |
| A: pocket at the robot, reactive (11) | 0.917 (0.902-0.930) | 11/11 | 0.461 | 15.8 | 17.7 | 479 |
| B: off-mask hops to Nav2, reactive (10) | 0.875 (0.855-0.890) | 0/10 | 0.545 | 9.5 | 10.5 | 396 |
| stock nav2 (8) | 0.872 (0.857-0.892) | 0/8 | 0.538 | 6.8 | 7.0 | 488 |
| A, nav2 (8) | 0.907 (0.891-0.921) | 7/8 | 0.484 | 13.5 | 14.4 | 553 |

- A vs stock: coverage p < 0.0001 (reactive), 0.0005 (nav2), exact/Monte-Carlo permutation test on run means. Uncovered
  serviceable floor per run 707 -> 459 cells (reactive). The extra coverage is floor near furniture the old pockets cut off
  (bookshelf strip wp 10-15, wp 43-44), so the robot also touches more (peel-offs in the sweep 7.8 -> 12.1, in gap-fill
  1.6 -> 3.7 per run) and drives longer. Skips double: far targets are no longer pruned, so they are tried again; the same
  target is peeled off twice only 5 of 174 (reactive) / 4 of 108 (nav2) times. Escape budget: up to 21 / 18 of the 25
  `max_escapes` used (stock 12 / 9). Efficiency at the 90 % crossing 0.44-0.53: the 0.80 gate is out of reach either way.
- B vs stock: no effect (coverage p 0.55, the same peel-offs at the same waypoints 2, 7, 9, 20, 32). Nav2 goals per run
  23 -> 32: the hops do go to Nav2, but Nav2 grazes the same furniture. Not proposed upstream.

Decision: propose A upstream as a PR, with the stock repro (spots, the three mechanisms, what B showed) as an issue on
oomwoo-ros2-tools as the maintainer asked in #81. An Opus review of the drafts (2026-11-29 05:00) corrected: the TV stand
map/collision mismatch (was "the map is aligned"), run counts with a contact rather than contact-or-stall, contact height,
alcove timing, the Nav2 bring-up wording, `_maybe_wedge_escape` (runs for both executors, its pocket is on the next untried
waypoint), the missing skip and escape-budget costs, and the segment numbers (now from `m11_geometry.py`).
