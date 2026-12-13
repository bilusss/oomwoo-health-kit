# M25/M26: tactile layer v2 (ros2-tools branch tactile-v2, acc2a5a)

What changed against v1 (76b3f51) and why: docs/sd/NOTES.md, "Contact rules on the recorded contacts". In short:
the map explains a contact when it has an obstacle within 0.05 m of the bumper half that fired (v1: the estimate
within 0.10 m of the map), contacts are placed along the heading (v1: along the last 0.5 s of motion), a contact the
robot centre comes within 0.06 m of is forgotten, and bump_map draws /bump_map/costmap (grid with /map's geometry) for a
Nav2 StaticLayer (global costmap use_maximum: true) that the planner reads too.

## m25gh (sim-ab run 47063586445): v2 on vs off, same build

| label | build | runs | reached 90 % | eff@90 med | contact s med | escapes | skips | t90 med |
|---|---|---|---|---|---|---|---|---|
| lr_reactive | tactile | 6 | 5 | 0.502 | 16.6 | 10 | 8 | 414 |
| lr_reactive | off | 6 | 4 | 0.504 | 23.4 | 14 | 12 | 418 |
| tl_reactive | tactile | 8 | 6 | 0.715 | 32.5 | 24 | 26 | 643 |
| tl_reactive | off | 8 | 4 | 0.689 | 168.3 | 25 | 41 | 808 |
| tl_nav2 | tactile | 6 | 5 | 0.760 | 24.0 | 16 | 16 | 782 |
| tl_nav2 | off | 6 | 3 | 0.694 | 197.9 | 25 | 46 | 1017 |

- v1 in the same protocol (m23gh): tl_reactive on 7/8, 19.9 s, 12 escapes, 10 skips; tl_nav2 on 6/6, 20.1 s.
  v2 touches the boxes more: 40.3 s per run (mean), 60 % of it within 0.25 m of an earlier contact
  (`repeat_contacts.py`), against v1's 30.3 s, 44 %.
- Why (`contact_rules.py ... --map test_room.yaml`): every box contact is kept by every rule; along the heading the
  estimate is a median 0.019 m from the true point (along the approach 0.120 m). The accurate estimate's disc covers
  less of a box face than v1's scattered ones, so the robot touches the face again a little further along.
  Candidate fix on branch tactile-v2-join (49c0b71): join two contacts closer than the robot's diameter (0.35 m) in
  the costmap; no usable gap is closed, and two touches of one face are that face.
- living_room: v2 does not get in the way (5/6 vs 4/6 reach 90 %, contact 16.6 vs 23.4 s). On this machine v1 did:
  M23 local, lr_reactive reached 90 % in 2/10 with the layer against 8/10 without (M25 local repeats it with v2).

## m26gh (sim-ab run 47063591254): v2, the tactile map kept vs fresh, test_room_low reactive, 4 x 5 cleanings

| cleaning | kept: reached 90 % | contact s (boxes) | t90 | fresh: reached 90 % | contact s (boxes) | t90 |
|---|---|---|---|---|---|---|
| 1 | 4/4 | 26.5 (24.9) | 606 | 4/4 | 24.4 (21.3) | 584 |
| 2 | 3/4 | 10.9 (7.5) | 530 | 4/4 | 31.4 (25.9) | 657 |
| 3 | 4/4 | 6.2 (5.5) | 545 | 3/4 | 38.6 (26.7) | 622 |
| 4 | 4/4 | 2.9 (1.6) | 525 | 4/4 | 28.0 (23.0) | 616 |
| 5 | 4/4 | 1.7 (1.0) | 507 | 3/4 | 31.3 (21.6) | 593 |

- Kept: 19/20 reach 90 %, contact with the boxes falls to about 1 s by the 5th cleaning (v1, M24: 0.6 s), t90 about
  85 s shorter than fresh from the 2nd cleaning on. Forgetting does not undo the kept map here: the boxes do not move.

## tac2 (sim-ab run 47063298309): jazzy vs v1 vs v2 in the 10 lived-in apartments, 2 reactive runs each

| arm | reached 90 % | coverage median | contact s per run: walls / dining / all |
|---|---|---|---|
| jazzy 7ca8ef5 | 6/20 | 0.654 | 51.7 / 49.6 / ~190 |
| v1 76b3f51 | 9/20 | 0.894 | 14.7 / 27.0 / ~60 |
| v2 acc2a5a | 4/20 | 0.742 | 33.0 / 22.7 / ~80 |

- v2 is worse than v1 here, and the difference is at the walls. A contact with a wall is explained by the map, so
  v2 leaves it out of everything, and the planner sends the robot back to the same wall spot on later passes. v1's
  0.10 m rule kept about half of the wall contacts (estimates that landed more than 0.10 m off the wall cells), and its
  planner skipped waypoints near them. Example, sd_c75a7f14 v2 run 1: 641 contact rows at one wall spot in 100 s,
  escape budget spent ("no more reverses this run"), the robot pressed to the wall until the plateau rule.
- So "explained by the map" is right for Nav2 (a brushed wall is not a new obstacle; passages between brushed
  jambs stay open) but wrong for the planner's waypoint skip (do not send the robot back where it bumped).
  v3 (tactile-v3 6fde6fc = v2 + joined contacts 49c0b71 + planner skip on every contact, /bump_map, 0.20 m):
  tac3 (v1 vs v3, same batch) and m28gh (v3 vs v1, test_room_low + living_room) queued.

## m27gh (sim-ab run 47075196162): v2 vs v2 + joined contacts (49c0b71), same batch

| label | build | runs | reached 90 % | eff@90 med | contact s med (mean, repeat share) | escapes | skips |
|---|---|---|---|---|---|---|---|
| tl_reactive | v2 | 8 | 8 | 0.722 | 32.8 (33.6, 38 %) | 21 | 20 |
| tl_reactive | join | 8 | 6 | 0.726 | 31.1 (39.4, 61 %) | 22 | 25 |
| tl_nav2 | v2 | 6 | 6 | 0.758 | 20.9 (21.6, 28 %) | 14 | 14 |
| tl_nav2 | join | 6 | 6 | 0.740 | 29.2 (30.5, 44 %) | 20 | 18 |
| lr_reactive | v2 | 6 | 5 | 0.543 | 16.5 | 9 | 7 |
| lr_reactive | join | 6 | 5 | 0.538 | 20.1 | 11 | 8 |

- Joining does not help; if anything it is worse. And the same v2 build did better here than in m25gh (tl_reactive
  8/8 and 38 % repeats, against 6/8 and 60 %): the "v2 re-touches the boxes more" reading of m25gh was mostly
  batch-to-batch noise. Lesson: compare builds only inside one batch; 6-8 runs per cell separate big effects only.
- v3 (6fde6fc) carries the join (costmap_join_distance 0.35 in the sim launch); if v3 wins, re-check it without.

## tac3 (sim-ab run 47078964795): v1 vs v3 in the apartments, same batch; m28gh (47078969073): v3 vs v1 elsewhere

| tac3 arm | reached 90 % | coverage median |
|---|---|---|
| v1 76b3f51 | 7/20 | 0.872 |
| v3 6fde6fc | 5/20 | 0.663 |

| m28gh label | v3 reached 90 % | v1 reached 90 % | contact s med v3 / v1 | repeat share v3 / v1 |
|---|---|---|---|---|
| lr_reactive | 6/6 | 3/6 | 20.0 / 17.6 | |
| tl_reactive | 7/8 | 8/8 | 29.1 / 22.3 | 44 % / 23 % |
| tl_nav2 | 6/6 | 6/6 | 24.4 / 21.9 | |

- v3 does not recover v1's apartment results. v1 is still the best tactile variant there (tac2 and tac3), and
  in test_room_low it re-touches less. The contact-rule bench (classification accuracy) did not predict the
  end-to-end result: more "phantom" marking near furniture and walls does no harm on average and keeps the robot
  out of trouble spots; its rare failure (a closed passage) costs less than the gain.

## The escape budget is what ends most apartment runs (`bench/fullstack/budget_end.py`)

The stock planner allows 25 escapes per run (held-bumper peel-offs + wedge reverses together, `max_escapes`); after
that "escape budget spent; pruning pockets and continuing (no more reverses this run)": a robot pressed to a wall or
in a chair ring stays there, skipping one waypoint every 6 s as "stuck", until the plateau rule ends the run.

| batch, arm | runs | budget spent | then 10+ "stuck" skips |
|---|---|---|---|
| sd2 jazzy | 20 | 19 | 17 |
| sd2 v1 | 20 | 17 | 12 |
| tac2 jazzy / v1 / v2 | 20 each | 18 / 17 / 20 | 16 / 14 / 17 |
| tac3 v1 / v3 | 20 each | 19 / 18 | 15 / 15 |

- 25 was set in living_room (13.6 m2 cleanable by the coverage meter, 10-15 escapes per run); the apartments have
  25-66 m2 cleanable by the meter (worlds/sd/README) and far more furniture. Example: tac3 v3 sd_4622525a run 1, budget spent at 676 s with 0.67
  covered, then 30 waypoints skipped as stuck in 180 s, plateau at 0.667.
- esc1 (sim-ab run 47093030743): jazzy + a max_escapes launch arg (branch escape-budget-arg), 25 vs 100, the 10
  apartments x 2. If a larger budget lifts the apartment runs, the cap should scale with the run (per time or per
  floor area) rather than be a fixed count.

### esc1 (sim-ab run 47093030743): jazzy, max_escapes 25 vs 100, 10 apartments x 2, same build

| arm | reached 90 % | coverage mean / median | budget spent, then 10+ stuck skips |
|---|---|---|---|
| 25 (stock) | 9/20 | 0.692 / 0.856 | 19 / 14 |
| 100 | 11/20 | 0.802 / 0.905 | 7 / 4 |

- Per apartment (mean of the 2 runs): sd_f9cb46b7 0.23 -> 0.90, sd_43f2fe58 0.60 -> 0.90, sd_c75a7f14 0.70 -> 0.93,
  sd_4a785828 0.32 -> 0.50; about equal in five; worse in sd_01e6ff14 (0.46 -> 0.35, the floor lamp's base instead
  of the dining table) and sd_ac7ce973 (one early plateau at 0.647 with 22 escapes, budget not involved).
- Cost: more time escaping (eff@90 about 0.46-0.53 instead of 0.55-0.64 where both reach 90 %).
- Jazzy at 25 here: median 0.856; in tac2 the same build scored 0.654. Bimodal runs (about 0.9 or about 0.3-0.6) make
  batch medians jump; only same-batch comparisons count.
- How sure (Fisher exact for "reached 90 %", permutation test on the mean coverage, 20 runs per arm):

| comparison | reached 90 % | p | mean coverage | p |
|---|---|---|---|---|
| tac2 v1 vs v2 | 9 vs 4 | 0.18 | 0.733 vs 0.681 | 0.51 |
| tac2 v1 vs jazzy | 9 vs 6 | 0.51 | 0.733 vs 0.712 | 0.77 |
| tac3 v1 vs v3 | 7 vs 5 | 0.73 | 0.791 vs 0.626 | 0.03 |
| esc1 100 vs 25 | 11 vs 9 | 0.75 | 0.802 vs 0.692 | 0.16 |

  Runs ending wedged after the budget, esc1: 4 vs 14 of 20, p = 0.004. So the solid findings are the contact time
  (tactile about a third), v3's lower coverage and the wedges after the budget; "v1 beats v2" is a preference for the
  simpler version that did not do worse, not a measured win.

### esc2 / esc2lr: the window arm crashed (my bug); esc3 instead

- esc2lr (sim-ab run 47106724847, fd4ae9b): living_room reactive x6, stock 5/6 reached 90 %; with
  `escape_window:=600` all 6 ended on plateau at 0.035. The planner died at its first escape: early in a sim run
  (sim time about 5 s) `now - Duration(600 s)` is a negative Time and rclpy raises ("Nanoseconds value must not be
  negative"). The unit test started its clock at 1000 s, so it never got there. Fix: the window in plain seconds,
  test from 5 s (escape-budget-arg b07ee0d; combined branch tactile-v1-escwin 1e97484).
- esc2 (47106719337) cancelled: its window arm had the same crash, and the other arms alone are not worth a batch.
- esc3 (sim-ab run 47109878043, build 1e97484): {off, tactile v1} x {25 per run, 25 per 600 s, 100 per run};
  living_room reactive x4 + the 10 apartments x2 = 144 runs. inst 1 stock, 2 window, 3 100, 4 tactile,
  5 tactile + window, 6 tactile + 100. Summaries: `sd_summary.py esc3 stock,win,e100,tac,tacwin,tac100`,
  `m20_lattice_ab.py esc3 stock,win,e100,tac,tacwin,tac100`, `budget_end.py`.

### esc3 results (fetched 2026-12-13; build 1e97484 = tactile v1 + escape-budget-arg b07ee0d)

Apartments, 20 runs per arm (`sd_summary.py esc3 ... > s.txt; uv run --no-project --with scipy python
bench/fullstack/arm_stats.py s.txt`; p against stock: Fisher for "reached 90 %", permutation for the mean):

| arm | reached 90 % | p | coverage mean / median | p | budget spent, then 10+ stuck skips | contact s/run |
|---|---|---|---|---|---|---|
| stock (25 per run) | 6/20 | | 0.726 / 0.759 | | 20 / 16 | 183 |
| 25 per 600 s | 12/20 | 0.11 | 0.765 / 0.910 | 0.57 | 17 / 13 | 184 |
| 100 per run | 11/20 | 0.20 | 0.786 / 0.915 | 0.40 | 8 / 6 | 145 |
| tactile | 9/20 | 0.51 | 0.749 / 0.888 | 0.75 | 18 / 13 | 62 |
| tactile + window | 9/20 | 0.51 | 0.781 / 0.888 | 0.41 | 14 / 11 | 66 |
| tactile + 100 | 11/20 | 0.20 | 0.761 / 0.906 | 0.64 | 0 / 0 | 58 |

- living_room x4 per arm: all arms alike (0.89-0.91 mean, 3/4 reach 90 % except tactile and tactile + 100 at 1/4,
  p 0.49); contact 27 s stock vs 17-20 s with tactile.
- Replicated: a larger cap cuts the runs that end wedged after the budget (stock 16/20 vs 100: 6/20, as esc1 14 vs 4);
  the window alone does not (13/20): the robot burns 25 escapes inside 600 s in the same trap. Tactile cuts contact
  time to about a third again. None of the arms lifts "reached 90 %" significantly at 20 runs; per-apartment means
  swing 0.4 <-> 0.9 between runs of the same arm, so the batches are too small for that.
- Takeaway for the PRs: escape budget = launch args with defaults unchanged, the data as "the cap is spent in most
  apartment runs, then the robot stays wedged"; no claim of a coverage gain. Wedges at furniture (dining chairs,
  floor-lamp bases, armchair) are the main reason apartment runs stop short.

## M25 local (this machine, tools/m25_chain.sh): v2 acc2a5a on vs off, same protocol as M23 local (v1)

| label | v2 on: reached 90 % | off | contact s on / off | v1 on (M23) | off (M23) |
|---|---|---|---|---|---|
| lr_reactive (10) | 6/10 | 10/10 | 22.0 / 25.5 | 2/10 | 8/10 |
| lr_nav2 (6) | 6/6 | 5/6 | 19.4 / 30.9 | 2/6 | 4/6 |
| tr_nav2 (3) | 3/3 | 3/3 | 1.7 / 1.4 | 3/3 | 3/3 |

- On this (fast) machine the layer costs living_room some coverage with the reactive executor (runs end at
  0.87-0.90: skipped waypoints near contacts), v1 much more than v2; with nav2 v2 is ahead of off. On GitHub
  (slower runners) neither version lost anything in living_room. The 90 % line in living_room sits inside the run
  spread (off: 0.900-0.931), so a 1-2 % loss decides it.
